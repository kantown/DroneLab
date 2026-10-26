import {
  CONTRACT_HASH,
  CORE_PLATFORM_WASM,
  FRAME_CRC_SIZE,
  FRAME_HEADER_SIZE,
  FRAME_SYNC_FIRST,
  FRAME_SYNC_SECOND,
  FRAME_VERSION,
  FrameParser,
  LOG_FLAG_ORIGIN,
  LOG_FORMAT_VERSION,
  LOG_SOURCE_SIM,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_MISSION_LOAD,
  MESSAGE_TYPE_PARAMS,
  MESSAGE_TYPE_RESET,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SIM_TRUTH,
  crc32,
  type ControlTarget,
  type FlightOutput,
  type LogStart,
  type Message,
  type SensorFrame,
  type SimTruth,
} from '@dronelab/protocol';

import { LogWriter, OWN_DESCRIPTION } from '../src';

const camelCase = (snake: string) => snake.replace(/_([a-z0-9])/g, (_, c: string) => c.toUpperCase());

// A value of every field of `struct`, exact in its kind and its enum or flag set, so it reads back
// equal by name too.
export function sample<T>(struct: string, seed: number): T {
  const value: Record<string, unknown> = {};
  (OWN_DESCRIPTION.structs[struct]?.fields ?? []).forEach(([name, kind, , holds], i) => {
    const key = camelCase(name);
    const values = Object.values(OWN_DESCRIPTION.enums[holds ?? ''] ?? {});
    const bits = Object.values(OWN_DESCRIPTION.flagSets[holds ?? ''] ?? {}).reduce((mask, bit) => mask + 2 ** bit, 0);
    if (kind === 'f32') value[key] = Math.fround(Math.sin(seed * 0.37 + i * 1.3) * (i + 1));
    else if (kind === 'i32') value[key] = -((seed * 1000 + i * 7919) % 2 ** 30) - 1;
    else if (kind === 'u32') value[key] = values.length > 0 ? values[(seed + i) % values.length] : ((seed * 7 + i) % 64) & (bits || 63);
    else value[key] = sample(kind, seed * 3 + i);
  });
  return value as T;
}

export const SESSION = 0x5e551011;

export function logStart(overrides: Partial<LogStart> = {}): LogStart {
  return {
    formatVersion: LOG_FORMAT_VERSION,
    contractHash: CONTRACT_HASH,
    coreId: 0x0c0e1d00,
    sourceId: 0x50e1d000,
    sessionId: SESSION,
    platform: CORE_PLATFORM_WASM,
    source: LOG_SOURCE_SIM,
    scenarioHash: 0x5ce4a810,
    controlDtS: Math.fround(0.002),
    originLatitudeBam: 553_000_000,
    originLongitudeBam: 196_000_000,
    originAltitudeM: Math.fround(110.5),
    flags: LOG_FLAG_ORIGIN,
    ...overrides,
  };
}

export const DT_US = 2000;

export interface Timed {
  message: Message;
  timeUs: number;
}

export interface SimLogOptions {
  ticks: number;
  start?: LogStart;
  truth?: boolean;
  // Ticks before which the target changes; tick 0's always comes.
  targetChanges?: readonly number[];
  startUs?: number;
  // Shifts the outputs, so two logs differ.
  outputSeed?: number;
}

export function tickInput(tick: number): { tick: number; dtS: number; sensors: SensorFrame } {
  return { tick, dtS: Math.fround(0.002), sensors: sample<SensorFrame>('SensorFrame', tick) };
}

export function tickOutput(tick: number, seed = 0): { tick: number; output: FlightOutput } {
  return { tick, output: sample<FlightOutput>('FlightOutput', tick + seed) };
}

export function simTruth(tick: number): SimTruth {
  return { ...sample<SimTruth>('SimTruth', tick), tick };
}

// The calls a sim run makes, and its ticks, as a log holds them.
export function simMessages(options: SimLogOptions): Timed[] {
  const startUs = options.startUs ?? 0;
  const out: Timed[] = [
    { message: { type: MESSAGE_TYPE_PARAMS, payload: sample('FlightParams', 1) }, timeUs: startUs },
    { message: { type: MESSAGE_TYPE_RESET }, timeUs: startUs },
    { message: { type: MESSAGE_TYPE_MISSION_LOAD, payload: { current: 0 }, items: [sample('Waypoint', 1), sample('Waypoint', 2)] }, timeUs: startUs },
  ];
  const changes = new Set([0, ...(options.targetChanges ?? [])]);
  for (let tick = 0; tick < options.ticks; tick++) {
    const timeUs = startUs + tick * DT_US;
    if (changes.has(tick)) out.push({ message: { type: MESSAGE_TYPE_CONTROL_TARGET, payload: sample<ControlTarget>('ControlTarget', tick + 5) }, timeUs });
    out.push({ message: { type: MESSAGE_TYPE_SENSOR_FRAME, payload: tickInput(tick) }, timeUs });
    out.push({ message: { type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload: tickOutput(tick, options.outputSeed) }, timeUs });
    if (options.truth !== false) out.push({ message: { type: MESSAGE_TYPE_SIM_TRUTH, payload: simTruth(tick) }, timeUs });
  }
  return out;
}

export function writeLog(messages: readonly Timed[], start = logStart(), intervalUs?: number): Uint8Array {
  const writer = new LogWriter(start, intervalUs);
  for (const { message, timeUs } of messages) writer.append(message, timeUs);
  return writer.close();
}

export function simLog(options: SimLogOptions): Uint8Array {
  return writeLog(simMessages(options), options.start);
}

export interface ParsedFrame {
  offset: number;
  size: number;
  type: number;
  sequence: number;
  timestampUs: number;
}

// The frames as written, for cutting and corrupting a log.
export function framesOf(bytes: Uint8Array): ParsedFrame[] {
  const parser = new FrameParser();
  parser.push(bytes);
  parser.finish();
  const out: ParsedFrame[] = [];
  let offset = 0;
  for (let r = parser.next(); r; r = parser.next()) {
    if (r.kind !== 'frame') throw new Error('a clean log parses to frames only');
    const size = FRAME_HEADER_SIZE + r.frame.payload.length + FRAME_CRC_SIZE;
    out.push({ offset, size, type: r.frame.type, sequence: r.frame.sequence, timestampUs: r.frame.timestampUs });
    offset += size;
  }
  return out;
}

export function bytesOf(bytes: Uint8Array, frame: ParsedFrame): Uint8Array {
  return bytes.subarray(frame.offset, frame.offset + frame.size);
}

export function concat(...parts: Uint8Array[]): Uint8Array {
  const out = new Uint8Array(parts.reduce((n, part) => n + part.length, 0));
  let at = 0;
  for (const part of parts) {
    out.set(part, at);
    at += part.length;
  }
  return out;
}

// A log with its frames rearranged: `pick` lists which written frames come, in order.
export function rearranged(bytes: Uint8Array, pick: (frames: ParsedFrame[]) => ParsedFrame[]): Uint8Array {
  return concat(...pick(framesOf(bytes)).map((frame) => bytesOf(bytes, frame)));
}

// Any frame, reserved and wrong-length ones too, which the encoders refuse to build.
export function rawFrame(type: number, sequence: number, timestampUs: number, payload: Uint8Array): Uint8Array {
  const frame = new Uint8Array(FRAME_HEADER_SIZE + payload.length + FRAME_CRC_SIZE);
  const view = new DataView(frame.buffer);
  frame.set([FRAME_SYNC_FIRST, FRAME_SYNC_SECOND, FRAME_VERSION, type]);
  view.setUint16(4, payload.length, true);
  view.setUint32(6, sequence, true);
  view.setUint32(10, timestampUs, true);
  frame.set(payload, FRAME_HEADER_SIZE);
  view.setUint32(FRAME_HEADER_SIZE + payload.length, crc32(frame.subarray(2, FRAME_HEADER_SIZE + payload.length)), true);
  return frame;
}

export function flipped(bytes: Uint8Array, at: number, mask = 0x10): Uint8Array {
  const out = bytes.slice();
  out[at]! ^= mask;
  return out;
}
