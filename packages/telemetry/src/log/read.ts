import { fromBinaryAngle } from '@dronelab/physics';
import {
  FRAME_CRC_SIZE,
  FRAME_HEADER_SIZE,
  FrameParser,
  LOG_FLAG_ORIGIN,
  MESSAGE_TYPE_ARM,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_DISARM,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_MARKER,
  MESSAGE_TYPE_MISSION_LOAD,
  MESSAGE_TYPE_PARAMS,
  MESSAGE_TYPE_RESET,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SIM_TRUTH,
  type ControlTarget,
  type FlightOutput,
  type FlightParams,
  type LogStart,
  type MarkerKind,
  type SensorFrame,
  type SimTruth,
  type Vec3,
  type Waypoint,
} from '@dronelab/protocol';

import type { Column, RunColumns } from '../compare';
import type { TimedChunk } from '../transport';
import { LogContract, type Fields, type LogMessage } from './contract';
import { readLeaf, type Leaf } from './description';
import {
  DescriptionChunks,
  LogStream,
  contractOf,
  decodeLogStart,
  headerRefusal,
  hex,
  isLogStart,
  isSchemaChunk,
  type FrameStatus,
  type LogReport,
  type StreamFrame,
  type StreamState,
} from './stream';
import type { SequenceStart } from './trackers';

// What a log holds for one tick. Every field but the tick and its time may be missing, at any depth
// under another contract, and the views treat a missing field as they treat missing truth.
export interface TickView {
  tick: number;
  // Unwrapped, of the tick's first frame.
  timeUs: number;
  // The dt the core was given.
  dtS?: number;
  sensors?: Fields<SensorFrame>;
  // The one in effect for the tick's update.
  target?: Fields<ControlTarget>;
  output?: Fields<FlightOutput>;
  truth?: Fields<SimTruth>;
}

export interface FrameEntry {
  // Bytes into the log.
  offset: number;
  size: number;
  // As the log numbers it.
  type: number;
  // This reader's type for the frame's message, matched by name, when it knows the message.
  ownType?: number;
  sequence: number;
  timestampUs: number;
  status: FrameStatus;
  // Accepted, reserved and unread frames only.
  timeUs?: number;
  lostBefore: number;
  tick?: number;
}

// A call the core got between updates; `tick` is the update it comes before.
export interface Change<T> {
  tick: number;
  frame: number;
  timeUs: number;
  value: T;
}

export interface Mission {
  current?: number;
  waypoints: Fields<Waypoint>[];
}

export interface LogMarker {
  // A logged MARKER's; ARM and DISARM carry none.
  tick?: number;
  timeUs: number;
  // Absent for a kind this reader does not know.
  kind?: MarkerKind | 'arm' | 'disarm';
  // Body FRD; a kick's.
  deltaBodyRateRadS?: Fields<Vec3>;
}

const NONE = -1;

const view = (bytes: Uint8Array) => new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);

type Of<T extends LogMessage['type']> = Extract<LogMessage, { type: T }>;

interface Pending {
  list: Change<unknown>[];
  change: Change<unknown>;
}

// The frame index and the ticks, struct of arrays: a 300 s log has 450 000 frames.
class Builder {
  readonly frames = {
    offset: [] as number[],
    size: [] as number[],
    type: [] as number[],
    sequence: [] as number[],
    timestampUs: [] as number[],
    status: [] as FrameStatus[],
    timeUs: [] as number[],
    lostBefore: [] as number[],
    tick: [] as number[],
    ownType: [] as number[],
  };
  readonly ticks = { tick: [] as number[], timeUs: [] as number[], input: [] as number[], output: [] as number[], truth: [] as number[], target: [] as number[] };
  readonly params: Change<Fields<FlightParams>>[] = [];
  readonly targets: Change<Fields<ControlTarget>>[] = [];
  readonly missions: Change<Mission>[] = [];
  readonly resets: Change<undefined>[] = [];
  readonly markers: LogMarker[] = [];
  firstTimeUs: number | undefined;
  private pending: Pending[] = [];
  private target = NONE;
  private lastInputTick: number | undefined;

  add(f: StreamFrame, contract: LogContract): void {
    const frames = this.frames;
    const index = frames.offset.length;
    if (f.timeUs !== undefined) this.firstTimeUs ??= f.timeUs;
    frames.offset.push(f.offset);
    frames.size.push(f.size);
    frames.type.push(f.type);
    frames.sequence.push(f.sequence);
    frames.timestampUs.push(f.timestampUs);
    frames.status.push(f.status);
    frames.timeUs.push(f.timeUs ?? NONE);
    frames.lostBefore.push(f.lostBefore);
    frames.tick.push(f.tick ?? NONE);
    frames.ownType.push(f.ownType ?? NONE);
    const timeUs = f.timeUs ?? NONE;
    // An M5-contract log reserved ARM and DISARM; they are markers whether it decodes them or not.
    if ((f.status === 'accepted' || f.status === 'reserved') && (f.ownType === MESSAGE_TYPE_ARM || f.ownType === MESSAGE_TYPE_DISARM)) this.markers.push({ timeUs, kind: f.ownType === MESSAGE_TYPE_ARM ? 'arm' : 'disarm' });
    if (f.status !== 'accepted') return;
    switch (f.ownType) {
      case MESSAGE_TYPE_SENSOR_FRAME:
        this.entry(f.tick!, 'input', index, timeUs);
        this.lastInputTick = f.tick!;
        for (const { list, change } of this.pending) list.push({ ...change, tick: f.tick! });
        this.pending = [];
        return;
      case MESSAGE_TYPE_FLIGHT_OUTPUT:
        return this.entry(f.tick!, 'output', index, timeUs);
      case MESSAGE_TYPE_SIM_TRUTH:
        return this.entry(f.tick!, 'truth', index, timeUs);
    }
    const message = contract.decode(f.type, f.payload);
    switch (message.type) {
      case MESSAGE_TYPE_PARAMS:
        return this.change(this.params, index, timeUs, message.payload);
      case MESSAGE_TYPE_RESET:
        return this.change(this.resets, index, timeUs, undefined);
      case MESSAGE_TYPE_MISSION_LOAD:
        return this.change(this.missions, index, timeUs, { current: message.payload.current, waypoints: message.items });
      case MESSAGE_TYPE_CONTROL_TARGET:
        this.target = index;
        return this.change(this.targets, index, timeUs, message.payload);
      case MESSAGE_TYPE_MARKER:
        this.markers.push({ ...message.payload, timeUs });
        return;
    }
  }

  // Changes after the last update come before the one that would follow it.
  finish(): void {
    const tick = this.lastInputTick === undefined ? 0 : this.lastInputTick + 1;
    for (const { list, change } of this.pending) list.push({ ...change, tick });
  }

  private change<T>(list: Change<T>[], frame: number, timeUs: number, value: T) {
    this.pending.push({ list: list as Change<unknown>[], change: { tick: NONE, frame, timeUs, value } });
  }

  // The stream checked the ticks: a tick frame names the last tick or a later one.
  private entry(tick: number, slot: 'input' | 'output' | 'truth', frame: number, timeUs: number) {
    const ticks = this.ticks;
    const last = ticks.tick.length - 1;
    if (ticks.tick[last] === tick) {
      ticks[slot][last] = frame;
      return;
    }
    ticks.tick.push(tick);
    ticks.timeUs.push(timeUs);
    ticks.input.push(slot === 'input' ? frame : NONE);
    ticks.output.push(slot === 'output' ? frame : NONE);
    ticks.truth.push(slot === 'truth' ? frame : NONE);
    ticks.target.push(this.target);
  }
}

// Where playback resumes after a seek: each chunk time, the state a straight play has before the
// first chunk at it, and where that chunk starts.
interface ResumePoints {
  timeUs: number[];
  state: StreamState[];
  at: number[];
  // After the last chunk.
  end: StreamState;
}

// The frame layer of a straight play reads each chunk as it comes, so a damaged length that claims
// more bytes than have come holds them until later chunks show its CRC bad.
function resumePoints(header: LogStart, contract: LogContract, start: SequenceStart, chunks: readonly TimedChunk[]): ResumePoints {
  const stream = new LogStream({ header, contract, start });
  const points: ResumePoints = { timeUs: [], state: [], at: [], end: stream.state };
  let at = 0;
  chunks.forEach((chunk, i) => {
    const before = chunks[i - 1];
    if (!before || chunk.timeUs > before.timeUs) {
      points.timeUs.push(chunk.timeUs);
      points.state.push(stream.state);
      points.at.push(at);
    }
    stream.push(chunk.bytes);
    at += chunk.bytes.length;
  });
  points.end = stream.state;
  return points;
}

export class LogModel {
  readonly params: readonly Change<Fields<FlightParams>>[];
  readonly targets: readonly Change<Fields<ControlTarget>>[];
  readonly missions: readonly Change<Mission>[];
  readonly resets: readonly Change<undefined>[];
  readonly markers: readonly LogMarker[];
  private readonly frames: Builder['frames'];
  private readonly ticks: Builder['ticks'];
  private readonly firstTimeUs: number;
  private readonly data: DataView;
  private columnCache: RunColumns | undefined;
  // Taken at the first seek.
  private resumeCache: ResumePoints | undefined;

  constructor(
    // The first segment's bytes.
    readonly bytes: Uint8Array,
    // The first intact LOG_START.
    readonly start: LogStart,
    // The contract description the header carries, when a complete one came: always, under another
    // contract than this reader's.
    readonly description: string | undefined,
    readonly contract: LogContract,
    built: Builder,
    // The sequence of its first frame, a header copy, when the log starts mid-session.
    readonly midSessionAt?: number,
  ) {
    ({ frames: this.frames, ticks: this.ticks, params: this.params, targets: this.targets, missions: this.missions, resets: this.resets, markers: this.markers } = built);
    this.firstTimeUs = built.firstTimeUs ?? 0;
    this.data = view(bytes);
  }

  get frameCount(): number {
    return this.frames.offset.length;
  }

  frame(index: number): FrameEntry {
    const f = this.frames;
    if (!(index >= 0 && index < this.frameCount)) throw new RangeError(`frame ${index} is not in [0, ${this.frameCount})`);
    const entry: FrameEntry = {
      offset: f.offset[index]!,
      size: f.size[index]!,
      type: f.type[index]!,
      sequence: f.sequence[index]!,
      timestampUs: f.timestampUs[index]!,
      status: f.status[index]!,
      lostBefore: f.lostBefore[index]!,
    };
    if (f.ownType[index] !== NONE) entry.ownType = f.ownType[index];
    if (f.timeUs[index] !== NONE) entry.timeUs = f.timeUs[index];
    if (f.tick[index] !== NONE) entry.tick = f.tick[index];
    return entry;
  }

  get tickCount(): number {
    return this.ticks.tick.length;
  }

  // The index of a tick's view, or -1 when the log has none for it.
  indexOfTick(tick: number): number {
    const ticks = this.ticks.tick;
    let lo = 0;
    let hi = ticks.length;
    while (lo < hi) {
      const mid = (lo + hi) >>> 1;
      if (ticks[mid]! < tick) lo = mid + 1;
      else hi = mid;
    }
    return ticks[lo] === tick ? lo : -1;
  }

  // A tick view's tick and time without decoding it, for a lookup over a whole log. `lastUs` is its
  // last frame's: a play has delivered the tick whole by then, which on hardware can be after its first.
  tickTime(index: number): { tick: number; timeUs: number; lastUs: number } {
    const t = this.ticks;
    if (!(index >= 0 && index < this.tickCount)) throw new RangeError(`tick view ${index} is not in [0, ${this.tickCount})`);
    const times = this.frames.timeUs;
    let lastUs = t.timeUs[index]!;
    for (const frame of [t.input[index]!, t.output[index]!, t.truth[index]!]) if (frame !== NONE) lastUs = Math.max(lastUs, times[frame]!);
    return { tick: t.tick[index]!, timeUs: t.timeUs[index]!, lastUs };
  }

  // Decoded on each call.
  tick(index: number): TickView {
    const t = this.ticks;
    if (!(index >= 0 && index < this.tickCount)) throw new RangeError(`tick view ${index} is not in [0, ${this.tickCount})`);
    const tick: TickView = { tick: t.tick[index]!, timeUs: t.timeUs[index]! };
    const input = this.message<typeof MESSAGE_TYPE_SENSOR_FRAME>(t.input[index]!);
    if (input) Object.assign(tick, { dtS: input.payload.dtS, sensors: input.payload.sensors });
    const target = this.message<typeof MESSAGE_TYPE_CONTROL_TARGET>(t.target[index]!);
    if (target) tick.target = target.payload;
    const output = this.message<typeof MESSAGE_TYPE_FLIGHT_OUTPUT>(t.output[index]!);
    if (output) tick.output = output.payload.output;
    const truth = this.message<typeof MESSAGE_TYPE_SIM_TRUTH>(t.truth[index]!);
    if (truth) tick.truth = truth.payload;
    return tick;
  }

  // The columns a comparison reads, by schema field path: `dt_s`, `sensors.*`, `target.*`,
  // `output.*` and `truth.*`.
  get columns(): RunColumns {
    if (!this.columnCache) {
      const t = this.ticks;
      const columns = new Map<string, Column>();
      const c = this.contract;
      for (const [slot, list] of [
        [t.input, c.leaves('TickInput').filter((leaf) => leaf.path !== 'tick')],
        [t.target, c.leaves('ControlTarget', 'target.')],
        [t.output, c.leaves('TickOutput').filter((leaf) => leaf.path !== 'tick')],
        [t.truth, c.leaves('SimTruth', 'truth.').filter((leaf) => leaf.path !== 'truth.tick')],
      ] as const) {
        if (slot.every((frame) => frame === NONE)) continue;
        for (const leaf of list) columns.set(leaf.path, this.column(slot, leaf));
      }
      const s = this.start;
      this.columnCache = {
        controlDtS: s.controlDtS,
        ticks: Float64Array.from(t.tick),
        timeS: Float64Array.from(t.timeUs, (us) => us / 1e6),
        columns,
        ...(s.flags & LOG_FLAG_ORIGIN
          ? { origin: { latitudeRad: fromBinaryAngle(s.originLatitudeBam), longitudeRad: fromBinaryAngle(s.originLongitudeBam), altitudeM: s.originAltitudeM } }
          : {}),
      };
    }
    return this.columnCache;
  }

  // One chunk a frame, the bytes before it included, at the frame's time; a last one holds the bytes
  // after the last frame. A frame without an accepted time of its own takes the one before, and the
  // frames before the first with one take its time, so times never decrease: the unwrapped times
  // never do.
  chunks(): TimedChunk[] {
    const f = this.frames;
    const chunks: TimedChunk[] = [];
    let from = 0;
    let timeUs = this.firstTimeUs;
    for (let i = 0; i < this.frameCount; i++) {
      if (f.timeUs[i] !== NONE) timeUs = f.timeUs[i]!;
      const end = f.offset[i]! + f.size[i]!;
      chunks.push({ timeUs, bytes: this.bytes.subarray(from, end) });
      from = end;
    }
    if (from < this.bytes.length) chunks.push({ timeUs, bytes: this.bytes.subarray(from) });
    return chunks;
  }

  // The state a straight play of the chunks has before the first one later than timeUs, where
  // playback resumes after a discontinuity at it, and the bytes before that chunk its frame layer
  // still holds.
  resumeAt(timeUs: number): { state: StreamState; pending: Uint8Array } {
    const points = (this.resumeCache ??= resumePoints(this.start, this.contract, this.sequenceStart, this.chunks()));
    const times = points.timeUs;
    let lo = 0;
    let hi = times.length;
    while (lo < hi) {
      const mid = (lo + hi) >>> 1;
      if (times[mid]! <= timeUs) lo = mid + 1;
      else hi = mid;
    }
    if (lo === times.length) return { state: points.end, pending: this.bytes.subarray(points.end.position) };
    const state = points.state[lo]!;
    return { state, pending: this.bytes.subarray(state.position, points.at[lo]) };
  }

  // A log that starts mid-session numbers its first frame from where the session was.
  get sequenceStart(): SequenceStart {
    return this.midSessionAt === undefined ? 'file' : 'baseline';
  }

  private payloadAt(frame: number): number | undefined {
    return frame === NONE ? undefined : this.frames.offset[frame]! + FRAME_HEADER_SIZE;
  }

  private message<T extends LogMessage['type']>(frame: number): Of<T> | undefined {
    const at = this.payloadAt(frame);
    if (at === undefined) return undefined;
    const f = this.frames;
    return this.contract.decode(f.type[frame]!, this.bytes.subarray(at, f.offset[frame]! + f.size[frame]! - FRAME_CRC_SIZE)) as Of<T>;
  }

  // Typed when every row has the value, so a 300 s log's f32 columns take 4 bytes a value. A value
  // mapped by name may be one this reader does not know, so its column is never typed.
  private column(slot: readonly number[], leaf: Leaf): Column {
    const typed = leaf.map === undefined && slot.every((frame) => frame !== NONE);
    const values: Float32Array | Float64Array | (number | undefined)[] = typed ? (leaf.kind === 'f32' ? new Float32Array(slot.length) : new Float64Array(slot.length)) : new Array<number | undefined>(slot.length);
    for (let row = 0; row < slot.length; row++) {
      const at = this.payloadAt(slot[row]!);
      if (at === undefined) continue;
      const raw = readLeaf(this.data, at, leaf);
      values[row] = leaf.map ? leaf.map(raw) : raw;
    }
    return leaf.flags ? { values, flags: leaf.flags } : { values };
  }
}

export type ReadLogResult = { ok: true; model: LogModel; report: LogReport } | { ok: false; reason: string };

interface Scan {
  start: LogStart;
  // Where the second segment starts, or the end.
  segmentEnd: number;
  segments: number;
  // The first complete one in the first segment that hashes to the header's contract.
  description?: Uint8Array;
  // The sequence of the first intact frame, when that is a header copy: a log saved from a session
  // already running starts there.
  midSessionAt?: number;
}

// The first intact LOG_START wherever it is, the first complete description of its contract, and
// where each other session's LOG_START starts a segment.
function scan(bytes: Uint8Array): Scan | undefined {
  const parser = new FrameParser();
  parser.push(bytes);
  parser.finish();
  let position = 0;
  let found: Scan | undefined;
  let session = 0;
  const chunks = new DescriptionChunks();
  let firstFrame = true;
  for (let result = parser.next(); result; result = parser.next()) {
    if (result.kind !== 'frame') {
      position += result.kind === 'fault' ? result.skipped : result.bytes;
      continue;
    }
    const { frame } = result;
    const at = position;
    position += FRAME_HEADER_SIZE + frame.payload.length + FRAME_CRC_SIZE;
    const midSession = firstFrame && frame.sequence > 0;
    firstFrame = false;
    if (isLogStart(frame)) {
      const start = decodeLogStart(frame.payload);
      if (!found) found = { start, segmentEnd: bytes.length, segments: 1, ...(midSession && { midSessionAt: frame.sequence }) };
      else if (start.sessionId !== session) {
        if (found.segments === 1) found.segmentEnd = at;
        found.segments++;
      }
      session = start.sessionId;
    } else if (isSchemaChunk(frame)) chunks.add(frame.payload);
    else continue;
    if (found?.segments === 1) found.description ??= chunks.find(found.start.contractHash);
  }
  return found;
}

// Reads one session's log as its bytes come, from the first, under a header known before them: a
// log being written, which has no other session in it and needs no search for an intact LOG_START.
export class LogReader {
  private readonly builder = new Builder();
  private readonly stream: LogStream;

  // Throws for a header this reader refuses, and for one under another contract without it.
  constructor(
    private readonly start: LogStart,
    private readonly contract = LogContract.OWN,
    // The sequence of the first frame, a header copy, of a log that starts mid-session.
    private readonly midSessionAt?: number,
  ) {
    if (contract.hash !== start.contractHash) throw new Error(`the log's contract ${hex(start.contractHash)} needs its description`);
    const sequence = midSessionAt === undefined ? 'file' : 'baseline';
    this.stream = new LogStream({ header: start, contract, start: sequence, onFrame: (frame) => this.builder.add(frame, contract) });
  }

  push(bytes: Uint8Array): void {
    this.stream.push(bytes);
  }

  // `bytes` are everything pushed, in order.
  finish(bytes: Uint8Array): { model: LogModel; report: LogReport } {
    this.stream.finish();
    this.builder.finish();
    const report = this.stream.report;
    if (this.midSessionAt !== undefined) report.midSessionAt = this.midSessionAt;
    return { model: new LogModel(bytes, this.start, this.stream.description, this.contract, this.builder, this.midSessionAt), report };
  }
}

// Reads the first segment of a log. The report counts the segments after it as restarts.
export function readLog(bytes: Uint8Array): ReadLogResult {
  const found = scan(bytes);
  if (!found) return { ok: false, reason: 'not a log: no intact LOG_START in any header copy' };
  const refusal = headerRefusal(found.start);
  if (refusal) return { ok: false, reason: refusal };
  const contract = contractOf(found.start.contractHash, found.description);
  if (typeof contract === 'string') return { ok: false, reason: contract };
  const segment = bytes.subarray(0, found.segmentEnd);
  const reader = new LogReader(found.start, contract, found.midSessionAt);
  reader.push(segment);
  const { model, report } = reader.finish(segment);
  report.restarts = found.segments - 1;
  return { ok: true, model, report };
}
