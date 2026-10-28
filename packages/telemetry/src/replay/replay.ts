import {
  CONTRACT_HASH,
  FRAME_CRC_SIZE,
  FRAME_HEADER_SIZE,
  LOG_FLAG_REAL_TIME,
  LOG_FLAG_ZERO_SIGNS_LOST,
  LOG_FORMAT_VERSION,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_LOG_START,
  MESSAGE_TYPE_MISSION_LOAD,
  MESSAGE_TYPE_PARAMS,
  MESSAGE_TYPE_RESET,
  MESSAGE_TYPE_SENSOR_FRAME,
  decodeMessage,
  encodeMessage,
  fnv1a32,
  readControlTarget,
  readFlightParams,
  readTickInput,
  type ControlTarget,
  type CorePlatform,
  type FlightOutput,
  type FlightParams,
  type LogStart,
  type SensorFrame,
  type Waypoint,
} from '@dronelab/protocol';

import { OWN_DESCRIPTION, leaves, readLeaf } from '../log/description';
import { LogReader, type LogModel } from '../log/read';
import type { LogReport } from '../log/stream';
import { HEADER_INTERVAL_US } from '../log/stream';
import { LogWriter } from '../log/writer';
import { comparableEnd } from './gaps';
import { replayLayoutDifference } from './layout';

// What replay needs of a FlightCore. The page gives it a second instance of the live sim's WASM
// build, never the live sim's own.
export interface ReplayCore {
  setParams(params: FlightParams): void;
  reset(): void;
  loadMission(waypoints: readonly Waypoint[], current: number): boolean;
  update(sensors: SensorFrame, target: ControlTarget, dt: number): FlightOutput;
  readonly coreId: number;
  readonly sourceId: number;
  readonly platform: number;
}

export type Pinned<T> = { [K in keyof T]?: T[K] extends object ? Pinned<T[K]> : T[K] };

export interface ReplayOptions {
  // Fields that replace the log's in every PARAMS frame, so its mid-run changes still happen.
  pinned?: Pinned<FlightParams>;
}

export type Expectation = 'same core' | 'same sources, other build' | 'different core' | 'unknown core';

// Only the same core is expected to match: anything else diverging is information, not a bug.
export function expectationOf(log: Pick<LogStart, 'coreId' | 'sourceId'>, core: Pick<ReplayCore, 'coreId' | 'sourceId'>): Expectation {
  if (log.coreId === 0 || core.coreId === 0) return 'unknown core';
  if (log.coreId === core.coreId) return 'same core';
  if (log.sourceId !== 0 && log.sourceId === core.sourceId) return 'same sources, other build';
  return 'different core';
}

export interface ReplayDivergence {
  tick: number;
  timeUs: number;
  // A column path: `output.motor_front_left`.
  path: string;
  recorded: number;
  replayed: number;
}

export type ReplayVerdict =
  | { kind: 'match'; ticks: number }
  | { kind: 'divergence'; ticks: number; divergence: ReplayDivergence }
  // A gap may have lost an input: nothing after the last tick before it is judged.
  | { kind: 'incomplete'; ticks: number; lastTick: number | undefined; divergence?: ReplayDivergence }
  | { kind: 'refused'; reason: string };

export interface ReplayResult {
  verdict: ReplayVerdict;
  expectation: Expectation;
  // The replayed run, for the comparison: the log's calls and the core's outputs, and no truth,
  // which comes only from the run replayed.
  log?: LogModel;
  report?: LogReport;
}

const OUTPUT_LEAVES = leaves(OWN_DESCRIPTION, 'TickOutput').filter((leaf) => leaf.path !== 'tick');

function pin<T>(value: T, pinned: Pinned<T> | undefined): T {
  if (pinned === undefined) return value;
  const out = { ...value } as Record<string, unknown>;
  for (const [key, part] of Object.entries(pinned)) {
    if (part === undefined) continue;
    out[key] = typeof part === 'object' ? pin(out[key], part as Pinned<unknown>) : part;
  }
  return out as T;
}

// The pinned fields as sorted `path=value` lines.
function pinLines(pinned: object, prefix = ''): string[] {
  return Object.entries(pinned)
    .flatMap(([key, part]): string[] => {
      if (part === undefined) return [];
      return typeof part === 'object' ? pinLines(part as object, `${prefix}${key}.`) : [`${prefix}${key}=${String(part)}`];
    })
    .sort();
}

function u32(value: number): Uint8Array {
  const bytes = new Uint8Array(4);
  new DataView(bytes.buffer).setUint32(0, value, true);
  return bytes;
}

function concat(...parts: Uint8Array[]): Uint8Array {
  const out = new Uint8Array(parts.reduce((n, part) => n + part.length, 0));
  let at = 0;
  for (const part of parts) {
    out.set(part, at);
    at += part.length;
  }
  return out;
}

// Why the log cannot be checked, or undefined. Past the layout check, the generated readers read
// what replay feeds and reads, and only the log's ids may differ.
function refusal(model: LogModel): string | undefined {
  if (model.start.flags & LOG_FLAG_REAL_TIME) return 'the log is a real-time run, whose inputs are not one per update';
  const difference = model.contract.own ? undefined : replayLayoutDifference(model.contract.description);
  if (difference) return `the log lays out what replay feeds otherwise: ${difference}`;
  const seen = new Set<number | undefined>();
  for (let i = 0; i < model.frameCount; i++) {
    const frame = model.frame(i);
    if (frame.status !== 'accepted') continue;
    if (frame.ownType !== MESSAGE_TYPE_SENSOR_FRAME) {
      seen.add(frame.ownType);
      continue;
    }
    if (!seen.has(MESSAGE_TYPE_PARAMS)) return 'the log has no PARAMS before its first input';
    if (!seen.has(MESSAGE_TYPE_RESET)) return 'the log has no RESET before its first input';
    if (!seen.has(MESSAGE_TYPE_CONTROL_TARGET)) return 'the log has no target before its first input';
    return undefined;
  }
  return 'the log has no input to replay';
}

function inputCount(model: LogModel): number {
  let count = 0;
  for (let i = 0; i < model.frameCount; i++) {
    const frame = model.frame(i);
    if (frame.ownType === MESSAGE_TYPE_SENSOR_FRAME && frame.status === 'accepted') count++;
  }
  return count;
}

// Runs a log's calls through a fresh core, in their order, and checks each recorded output against
// the replayed one of its tick, with Object.is: as strict as comparing bits. A stepper over ticks,
// so the page can run it in chunks.
export class OpenLoopReplay {
  readonly expectation: Expectation;
  private readonly refused: string | undefined;
  private readonly data: DataView;
  private readonly zeroSignsLost: boolean;
  // Outputs from this frame on are replayed but never judged.
  private readonly end: number;
  // The updates a whole run makes.
  private readonly inputs: number;
  // The replayed run is read as it is written, so that finishing it reads nothing more.
  private readonly reader: LogReader;
  private readonly writer: LogWriter;
  private frame = 0;
  private target: ControlTarget | undefined;
  private replayed: { tick: number; bytes: DataView } | undefined;
  private compared = 0;
  private lastTick: number | undefined;
  private divergence: ReplayDivergence | undefined;
  private updates = 0;
  private finished: ReplayResult | undefined;

  constructor(
    private readonly model: LogModel,
    private readonly core: ReplayCore,
    private readonly options: ReplayOptions = {},
  ) {
    this.expectation = expectationOf(model.start, core);
    this.refused = refusal(model);
    this.data = new DataView(model.bytes.buffer, model.bytes.byteOffset, model.bytes.byteLength);
    this.zeroSignsLost = (model.start.flags & LOG_FLAG_ZERO_SIGNS_LOST) !== 0;
    this.end = comparableEnd(model);
    this.inputs = this.refused === undefined ? inputCount(model) : 0;
    const start = this.replayStart();
    this.reader = new LogReader(start);
    this.writer = new LogWriter(start, HEADER_INTERVAL_US, (frame) => this.reader.push(frame));
  }

  get done(): boolean {
    return this.refused !== undefined || this.frame >= this.model.frameCount;
  }

  // The updates made, of those a whole run makes.
  get progress(): { ticks: number; of: number } {
    return { ticks: this.updates, of: this.inputs };
  }

  // Makes up to `ticks` more updates, with the calls and the output check that go with each.
  step(ticks = Infinity): boolean {
    let budget = ticks;
    while (!this.done) {
      const entry = this.model.frame(this.frame);
      if (entry.ownType === MESSAGE_TYPE_SENSOR_FRAME && entry.status === 'accepted') {
        if (budget <= 0) break;
        budget--;
      }
      this.frame++;
      if (entry.status === 'accepted') this.call(entry.ownType!, entry.offset + FRAME_HEADER_SIZE, entry.size - FRAME_HEADER_SIZE - FRAME_CRC_SIZE, entry.timeUs!, this.frame - 1);
    }
    return this.done;
  }

  run(): ReplayResult {
    this.step();
    return this.result;
  }

  get result(): ReplayResult {
    if (this.refused !== undefined) return { verdict: { kind: 'refused', reason: this.refused }, expectation: this.expectation };
    if (!this.done) throw new Error('the replay has ticks left to run');
    if (!this.finished) {
      const { model, report } = this.reader.finish(this.writer.close());
      this.finished = { verdict: this.verdict(), expectation: this.expectation, log: model, report };
    }
    return this.finished;
  }

  private verdict(): ReplayVerdict {
    const ticks = this.compared;
    const divergence = this.divergence;
    if (this.end < this.model.frameCount) return { kind: 'incomplete', ticks, lastTick: this.lastTick, ...(divergence && { divergence }) };
    return divergence ? { kind: 'divergence', ticks, divergence } : { kind: 'match', ticks };
  }

  // This reader's type: the payload sizes are the message layer's, already checked.
  private call(type: number, at: number, length: number, timeUs: number, frame: number) {
    const data = this.data;
    const writer = this.writer;
    switch (type) {
      case MESSAGE_TYPE_PARAMS: {
        const params = pin(readFlightParams(data, at), this.options.pinned);
        this.core.setParams(params);
        return writer.append({ type, payload: params }, timeUs);
      }
      case MESSAGE_TYPE_RESET:
        this.core.reset();
        return writer.append({ type }, timeUs);
      case MESSAGE_TYPE_MISSION_LOAD: {
        const message = decodeMessage(type, this.model.bytes.subarray(at, at + length)) as { type: typeof MESSAGE_TYPE_MISSION_LOAD; payload: { current: number }; items: Waypoint[] };
        this.core.loadMission(message.items, message.payload.current);
        return writer.append(message, timeUs);
      }
      case MESSAGE_TYPE_CONTROL_TARGET:
        this.target = readControlTarget(data, at);
        return writer.append({ type, payload: this.target }, timeUs);
      case MESSAGE_TYPE_SENSOR_FRAME: {
        const input = readTickInput(data, at);
        const output = this.core.update(input.sensors, this.target!, input.dtS);
        this.updates++;
        const payload = { tick: input.tick, output };
        const bytes = encodeMessage({ type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload });
        this.replayed = { tick: input.tick, bytes: new DataView(bytes.buffer) };
        writer.append({ type, payload: input }, timeUs);
        return writer.append({ type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload }, timeUs);
      }
      case MESSAGE_TYPE_FLIGHT_OUTPUT:
        return this.check(at, timeUs, frame);
    }
  }

  private check(at: number, timeUs: number, frame: number) {
    const tick = this.data.getUint32(at, true);
    const replayed = this.replayed;
    // An output whose input never came has nothing to be checked against.
    if (replayed === undefined || replayed.tick !== tick || frame >= this.end) return;
    this.compared++;
    this.lastTick = tick;
    if (this.divergence) return;
    for (const leaf of OUTPUT_LEAVES) {
      const recorded = readLeaf(this.data, at, leaf);
      const value = readLeaf(replayed.bytes, 0, leaf);
      if (Object.is(recorded, value) || (this.zeroSignsLost && recorded === 0 && value === 0)) continue;
      this.divergence = { tick, timeUs, path: leaf.path, recorded, replayed: value };
      return;
    }
  }

  // The replayed run's header: the log's, under this reader's contract, with this core's identity,
  // exact zero signs, and its own session, so it never reads as a copy of the log's or of another
  // replay's with other pins.
  private replayStart(): LogStart {
    const start = this.model.start;
    const params = this.firstParams();
    const sessionId = fnv1a32(
      concat(
        encodeMessage({ type: MESSAGE_TYPE_LOG_START, payload: start }),
        u32(this.core.coreId),
        params ? encodeMessage({ type: MESSAGE_TYPE_PARAMS, payload: params }) : new Uint8Array(),
        new TextEncoder().encode(pinLines(this.options.pinned ?? {}).join('\n')),
      ),
    );
    return {
      ...start,
      formatVersion: LOG_FORMAT_VERSION,
      contractHash: CONTRACT_HASH,
      coreId: this.core.coreId,
      sourceId: this.core.sourceId,
      platform: this.core.platform as CorePlatform,
      sessionId,
      flags: start.flags & ~LOG_FLAG_ZERO_SIGNS_LOST,
    };
  }

  // As the core is given them; nothing reads a refused log's.
  private firstParams(): FlightParams | undefined {
    const first = this.model.params[0];
    if (first === undefined || this.refused !== undefined) return undefined;
    return pin(readFlightParams(this.data, this.model.frame(first.frame).offset + FRAME_HEADER_SIZE), this.options.pinned);
  }
}

export function replayOpenLoop(log: LogModel, core: ReplayCore, options?: ReplayOptions): OpenLoopReplay {
  return new OpenLoopReplay(log, core, options);
}
