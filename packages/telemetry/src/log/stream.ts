import {
  CONTRACT_HASH,
  CONTRACT_MESSAGE_TABLE,
  FRAME_CRC_SIZE,
  FRAME_HEADER_SIZE,
  FrameParser,
  LOG_FORMAT_VERSION,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_LOG_START,
  MESSAGE_TYPE_SCHEMA,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SIM_TRUTH,
  checkMessage,
  encodeMessage,
  fnv1a32,
  readLogStart,
  readSchemaChunk,
  type Frame,
  type LogStart,
} from '@dronelab/protocol';

import { SequenceTracker, TimestampTracker, type SequenceStart } from './trackers';

export const HEADER_INTERVAL_US = 10_000_000;

const HALF = 2 ** 31;
const U32 = 2 ** 32;

const modU32 = (n: number) => ((n % U32) + U32) % U32;

export interface SequenceGap {
  // The first frame after the gap.
  sequence: number;
  lost: number;
}

export interface LogReport {
  // That the frame layer found.
  frames: number;
  skippedBytes: number;
  badVersion: number;
  badLength: number;
  badCrc: number;
  truncatedBytes: number;
  // The bytes after the last intact frame, whatever the parser made of them: frames lost there have
  // no later frame to show a gap. Counted at the stream's end.
  damagedTailBytes: number;
  wrongLength: number;
  unknownType: number;
  // By message name.
  reserved: Record<string, number>;
  duplicates: number;
  repeats: number;
  gaps: SequenceGap[];
  lostFrames: number;
  // LOG_STARTs read: the header and its copies.
  headers: number;
  // Copies that differ from the header.
  headerMismatches: number;
  // A LOG_START of another session. readLog reads the first segment and counts the ones after it.
  restarts: number;
  timestampStepsBack: number;
  // Ticks whose SENSOR_FRAME never came, between two that did.
  lostTicks: number;
  // Tick frames whose tick repeats or steps back, skipped.
  tickRepeats: number;
  orphanOutputs: number;
  // Frames a link without a header held longer than one interval.
  heldDropped: number;
  refusal?: string;
}

export function emptyReport(): LogReport {
  return {
    frames: 0,
    skippedBytes: 0,
    badVersion: 0,
    badLength: 0,
    badCrc: 0,
    truncatedBytes: 0,
    damagedTailBytes: 0,
    wrongLength: 0,
    unknownType: 0,
    reserved: {},
    duplicates: 0,
    repeats: 0,
    gaps: [],
    lostFrames: 0,
    headers: 0,
    headerMismatches: 0,
    restarts: 0,
    timestampStepsBack: 0,
    lostTicks: 0,
    tickRepeats: 0,
    orphanOutputs: 0,
    heldDropped: 0,
  };
}

const hex = (n: number) => `0x${n.toString(16).padStart(8, '0')}`;

// Why this reader cannot read a log with this header, or undefined when it can.
export function headerRefusal(start: LogStart): string | undefined {
  if (start.formatVersion > LOG_FORMAT_VERSION) return `log format version ${start.formatVersion} is newer than this reader's ${LOG_FORMAT_VERSION}`;
  if (start.formatVersion !== LOG_FORMAT_VERSION) return `log format version ${start.formatVersion} is unknown`;
  if (start.contractHash !== CONTRACT_HASH) return `the log's contract ${hex(start.contractHash)} is not this reader's ${hex(CONTRACT_HASH)}`;
  return undefined;
}

const view = (bytes: Uint8Array) => new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);

export function decodeLogStart(payload: Uint8Array): LogStart {
  return readLogStart(view(payload), 0);
}

// The frozen LOG_START entry checks before any description has come.
export function isLogStart(frame: Pick<Frame, 'type' | 'payload'>): boolean {
  return frame.type === MESSAGE_TYPE_LOG_START && checkMessage(CONTRACT_MESSAGE_TABLE, frame.type, frame.payload.length) === 'ok';
}

export type FrameStatus = 'accepted' | 'reserved' | 'duplicate' | 'repeat' | 'wrongLength' | 'unknown' | 'tickSkipped';

export interface StreamFrame {
  // Bytes into the stream since its start or its last reset.
  offset: number;
  size: number;
  type: number;
  sequence: number;
  timestampUs: number;
  // Valid only during the call.
  payload: Uint8Array;
  status: FrameStatus;
  // Accepted and reserved frames: the unwrapped time, and the frames lost just before.
  timeUs?: number;
  lostBefore: number;
  tick?: number;
}

const SCHEMA_HEAD = CONTRACT_MESSAGE_TABLE.get(MESSAGE_TYPE_SCHEMA)!.size;

const TICK_BIT = { [MESSAGE_TYPE_SENSOR_FRAME]: 1, [MESSAGE_TYPE_FLIGHT_OUTPUT]: 2, [MESSAGE_TYPE_SIM_TRUTH]: 4 } as Record<number, number | undefined>;
const INPUT = 1;
const OUTPUT = 2;

// What a straight play carries from one chunk to the next, besides its report.
export interface StreamState {
  // The highest sequence, or undefined until a baseline comes.
  sequence: number | undefined;
  // Unwrapped, where the clock stands.
  timeUs: number | undefined;
  lastInput: number | undefined;
  // The last tick a frame was accepted for, and which of its frames came.
  entry: number | undefined;
  filled: number;
  // Bytes after the last intact frame.
  tail: number;
  // Bytes into the stream the frame layer has made frames or faults of; it holds those after.
  position: number;
}

type TickState = Pick<StreamState, 'lastInput' | 'entry' | 'filled'>;

// Ticks go up by one through a log and never repeat; a tick's input, output and truth come together.
class Ticks implements TickState {
  lastInput: number | undefined;
  entry: number | undefined;
  filled = 0;

  constructor(state?: TickState) {
    if (state) ({ lastInput: this.lastInput, entry: this.entry, filled: this.filled } = state);
  }

  // Whether the frame belongs to the tick it names, counting what it shows on the way. The last
  // input is never past the entry, so an input at or before it is caught here or as the entry's
  // second input.
  accept(bit: number, tick: number, report: LogReport): boolean {
    if (this.entry !== undefined && tick < this.entry) {
      report.tickRepeats++;
      return false;
    }
    if (tick === this.entry) {
      if (this.filled & bit) {
        report.tickRepeats++;
        return false;
      }
      this.filled |= bit;
    } else {
      this.entry = tick;
      this.filled = bit;
    }
    if (bit === INPUT) {
      if (this.lastInput !== undefined) report.lostTicks += tick - this.lastInput - 1;
      this.lastInput = tick;
    } else if (bit === OUTPUT && !(this.filled & INPUT)) report.orphanOutputs++;
    return true;
  }
}

interface Held {
  frame: Frame;
  offset: number;
}

export interface StreamOptions {
  // The log's header, when the reader has it. Without one, frames wait for a LOG_START.
  header?: LogStart;
  start: SequenceStart;
  holdUs?: number;
  onFrame?(frame: StreamFrame): void;
  onRestart?(header: LogStart): void;
}

// The frame layer, the message layer under this reader's own contract, and the sequence, timestamp
// and tick checks, over one byte stream. readLog and Link both read through it, so a Link given
// readLog's header reports what readLog reports for the same bytes.
export class LogStream {
  report = emptyReport();
  private header: LogStart | undefined;
  private headerBytes: Uint8Array | undefined;
  private parser = new FrameParser();
  private position = 0;
  private tail = 0;
  private readonly sequence: SequenceTracker;
  private readonly timestamps = new TimestampTracker();
  private ticks = new Ticks();
  private held: Held[] = [];
  // The description's chunks by offset, from any header copy.
  private chunks = new Map<number, Uint8Array>();
  private totalLength: number | undefined;
  private readonly holdUs: number;

  constructor(private readonly options: StreamOptions) {
    this.sequence = new SequenceTracker(options.start);
    this.holdUs = options.holdUs ?? HEADER_INTERVAL_US;
    if (options.header) {
      const refusal = headerRefusal(options.header);
      if (refusal) throw new Error(refusal);
      this.adopt(options.header);
    }
  }

  get start(): LogStart | undefined {
    return this.header;
  }

  get state(): StreamState {
    const { lastInput, entry, filled } = this.ticks;
    return { sequence: this.sequence.highest, timeUs: this.timestamps.timeUs, lastInput, entry, filled, tail: this.tail, position: this.position };
  }

  // The header's description, once every chunk of it has come and it hashes to the header's
  // contract.
  get description(): string | undefined {
    const total = this.totalLength;
    if (total === undefined || this.header === undefined) return undefined;
    const bytes = new Uint8Array(total);
    for (let at = 0; at < total; ) {
      const chunk = this.chunks.get(at);
      if (!chunk) return undefined;
      bytes.set(chunk, at);
      at += chunk.length;
    }
    return fnv1a32(bytes) === this.header.contractHash ? new TextDecoder().decode(bytes) : undefined;
  }

  push(bytes: Uint8Array): void {
    this.parser.push(bytes);
    this.drain();
  }

  finish(): void {
    this.parser.finish();
    this.drain();
    this.report.heldDropped += this.held.length;
    this.held = [];
    this.report.damagedTailBytes = this.tail;
  }

  // A discontinuity: the bytes that follow may start mid-frame, and the report starts again. The
  // header stays.
  reset(nearUs?: number): void {
    this.clear();
    this.sequence.reset('baseline');
    this.timestamps.reset(nearUs);
    this.ticks = new Ticks();
  }

  // A discontinuity in the playback of a log, after which the stream reads on as a straight play
  // does from the state it had before a chunk: `pending` is what its frame layer still held there,
  // the bytes from the state's position to the chunk. The report starts again, but for the damaged
  // tail, which runs on from the straight play's.
  resume(state: StreamState, pending: Uint8Array): void {
    this.clear();
    this.sequence.highest = state.sequence;
    this.timestamps.reset(state.timeUs);
    this.ticks = new Ticks(state);
    this.tail = state.tail;
    this.position = state.position;
    this.parser.push(pending);
  }

  private clear() {
    this.report = emptyReport();
    this.parser = new FrameParser();
    this.position = 0;
    this.tail = 0;
    this.held = [];
  }

  private adopt(header: LogStart) {
    this.header = header;
    this.headerBytes = encodeMessage({ type: MESSAGE_TYPE_LOG_START, payload: header });
    this.chunks = new Map();
    this.totalLength = undefined;
  }

  private drain() {
    for (let result = this.parser.next(); result; result = this.parser.next()) {
      if (result.kind === 'frame') {
        this.frame(result.frame);
        continue;
      }
      const bytes = result.kind === 'fault' ? result.skipped : result.bytes;
      if (result.kind === 'truncated') this.report.truncatedBytes += bytes;
      else {
        this.report.skippedBytes += bytes;
        if (result.fault === 'badVersion' || result.fault === 'badLength' || result.fault === 'badCrc') this.report[result.fault]++;
      }
      this.position += bytes;
      this.tail += bytes;
    }
  }

  private frame(frame: Frame) {
    const offset = this.position;
    const size = FRAME_HEADER_SIZE + frame.payload.length + FRAME_CRC_SIZE;
    this.position += size;
    this.report.frames++;
    if (this.report.refusal !== undefined) return;
    if (this.header) {
      this.process(frame, offset);
      return;
    }
    this.tail += size;
    if (!isLogStart(frame)) {
      this.hold({ frame: { ...frame, payload: frame.payload.slice() }, offset });
      return;
    }
    const start = decodeLogStart(frame.payload);
    const refusal = headerRefusal(start);
    if (refusal) {
      this.report.refusal = refusal;
      this.report.heldDropped += this.held.length;
      this.held = [];
      return;
    }
    this.adopt(start);
    this.dropHeld(frame.timestampUs);
    const held = this.held;
    this.held = [];
    for (const h of held) {
      // A header copy comes after the frames it heads: those it does not are another session's.
      const step = modU32(frame.sequence - h.frame.sequence);
      if (step > 0 && step < HALF) this.process(h.frame, h.offset);
      else this.report.heldDropped++;
    }
    this.process(frame, offset);
  }

  private hold(held: Held) {
    this.held.push(held);
    this.dropHeld(held.frame.timestampUs);
  }

  // A held frame waits at most one interval for a header copy.
  private dropHeld(nowUs: number) {
    while (this.held.length > 0) {
      const age = modU32(nowUs - this.held[0]!.frame.timestampUs);
      if (age <= this.holdUs || age >= HALF) break;
      this.held.shift();
      this.report.heldDropped++;
    }
  }

  private process(frame: Frame, offset: number) {
    const report = this.report;
    const size = FRAME_HEADER_SIZE + frame.payload.length + FRAME_CRC_SIZE;
    const emit = (status: FrameStatus, extra: Partial<StreamFrame> = {}) =>
      this.options.onFrame?.({ offset, size, type: frame.type, sequence: frame.sequence, timestampUs: frame.timestampUs, payload: frame.payload, status, lostBefore: 0, ...extra });

    const verdict = checkMessage(CONTRACT_MESSAGE_TABLE, frame.type, frame.payload.length);
    if (verdict === 'wrongLength' || verdict === 'unknown') {
      if (verdict === 'wrongLength') report.wrongLength++;
      else report.unknownType++;
      this.tail += size;
      emit(verdict);
      return;
    }
    this.tail = 0;
    if (frame.type === MESSAGE_TYPE_LOG_START) {
      const start = decodeLogStart(frame.payload);
      if (start.sessionId !== this.header!.sessionId && !this.restart(start)) return;
    }

    const step = this.sequence.see(frame.sequence);
    if (step.kind === 'duplicate' || step.kind === 'repeat') {
      if (step.kind === 'duplicate') report.duplicates++;
      else report.repeats++;
      emit(step.kind);
      return;
    }
    const lostBefore = step.kind === 'gap' ? step.lost : 0;
    if (lostBefore > 0) {
      report.gaps.push({ sequence: frame.sequence, lost: lostBefore });
      report.lostFrames += lostBefore;
    }
    const { timeUs, stepBack } = this.timestamps.see(frame.timestampUs);
    if (stepBack) report.timestampStepsBack++;

    if (verdict === 'reserved') {
      const name = CONTRACT_MESSAGE_TABLE.get(frame.type)!.name;
      report.reserved[name] = (report.reserved[name] ?? 0) + 1;
      emit('reserved', { timeUs, lostBefore });
      return;
    }
    let tick: number | undefined;
    if (frame.type === MESSAGE_TYPE_LOG_START) {
      report.headers++;
      if (!sameBytes(frame.payload, this.headerBytes!)) report.headerMismatches++;
    } else if (frame.type === MESSAGE_TYPE_SCHEMA) this.chunk(frame.payload);
    const bit = TICK_BIT[frame.type];
    if (bit !== undefined) {
      tick = view(frame.payload).getUint32(0, true);
      if (!this.ticks.accept(bit, tick, report)) {
        emit('tickSkipped', { timeUs, lostBefore, tick });
        return;
      }
    }
    emit('accepted', { timeUs, lostBefore, tick });
  }

  // A LOG_START of another session: a new segment. Returns false when this reader cannot read it.
  private restart(start: LogStart): boolean {
    this.report.restarts++;
    const refusal = headerRefusal(start);
    if (refusal) {
      this.report.refusal = refusal;
      return false;
    }
    this.adopt(start);
    this.sequence.reset('baseline');
    this.timestamps.reset();
    this.ticks = new Ticks();
    this.options.onRestart?.(start);
    return true;
  }

  private chunk(payload: Uint8Array) {
    const head = readSchemaChunk(view(payload), 0);
    const bytes = payload.subarray(SCHEMA_HEAD);
    if (this.totalLength === undefined) this.totalLength = head.totalLength;
    if (bytes.length === 0 || head.totalLength !== this.totalLength || head.offset + bytes.length > head.totalLength || this.chunks.has(head.offset)) return;
    this.chunks.set(head.offset, bytes.slice());
  }
}

function sameBytes(a: Uint8Array, b: Uint8Array) {
  return a.length === b.length && a.every((byte, i) => byte === b[i]);
}
