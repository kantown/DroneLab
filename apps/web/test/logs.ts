import {
  CONTRACT_HASH,
  CORE_PLATFORM_WASM,
  crc32,
  encodeFrame,
  encodeMessage,
  FLIGHT_MODE_POSITION,
  FRAME_CRC_SIZE,
  FRAME_HEADER_SIZE,
  FRAME_SYNC_FIRST,
  FRAME_SYNC_SECOND,
  FRAME_VERSION,
  LOG_FLAG_ORIGIN,
  LOG_FORMAT_VERSION,
  LOG_SOURCE_SIM,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SIM_TRUTH,
  SENSOR_FRESH_GPS,
  type ControlTarget,
  type LogStart,
  type Message,
} from '@dronelab/flight-wasm';
import { geodeticFromNed, toBinaryAngle, type Geodetic } from '@dronelab/physics';
import type { QuadSample } from '@dronelab/scenarios';
import { headerMessages } from '@dronelab/telemetry';

import { sampleTickView, type SimTickView } from './sampleTickView';
import { about, quadSample } from './quad-samples';

export const DT_S = 0.002;
const RAD = Math.PI / 180;

export const ORIGIN: Geodetic = { latitudeRad: 52.2 * RAD, longitudeRad: 21 * RAD, altitudeM: 100 };

export function logStart(overrides: Partial<LogStart> = {}): LogStart {
  return {
    formatVersion: LOG_FORMAT_VERSION,
    contractHash: CONTRACT_HASH,
    coreId: 0x0c0e1d00,
    sourceId: 0x50e1d000,
    sessionId: 0x5e551011,
    platform: CORE_PLATFORM_WASM,
    source: LOG_SOURCE_SIM,
    scenarioHash: 0x5ce4a810,
    controlDtS: Math.fround(DT_S),
    originLatitudeBam: toBinaryAngle(ORIGIN.latitudeRad),
    originLongitudeBam: toBinaryAngle(ORIGIN.longitudeRad),
    originAltitudeM: ORIGIN.altitudeM,
    flags: LOG_FLAG_ORIGIN,
    ...overrides,
  };
}

// A flight east of the origin, every value changing each tick: held until tick 20, home from tick 10,
// a GPS fix every 25 ticks, the estimate a little off the truth, and the setpoint moved at tick 60.
export function flightSamples(ticks: number): QuadSample[] {
  const home = { latitudeRad: ORIGIN.latitudeRad, longitudeRad: ORIGIN.longitudeRad, altitudeM: 0 };
  return Array.from({ length: ticks }, (_, tick) => {
    const base = quadSample(tick * DT_S);
    const east = tick * 0.05;
    const fix = geodeticFromNed(ORIGIN, { x: 0, y: east, z: 0 });
    return {
      ...base,
      held: tick < 20,
      positionM: { x: 0.01 * tick, y: east, z: -1 - 0.001 * tick },
      velocityMS: { x: 0.5, y: 25, z: -0.5 },
      attitude: about('x', tick * 0.1),
      bodyRateRadS: { x: 0.1 * RAD, y: 0, z: 0.003 * tick },
      thrustN: { motorFrontLeft: 4.1, motorFrontRight: 4.2, motorRearRight: 4.3, motorRearLeft: 4.4 + tick * 1e-3 },
      target: { ...base.target, mode: FLIGHT_MODE_POSITION, ...geodeticFromNed(ORIGIN, { x: 0, y: tick < 60 ? 5 : 9, z: 0 }), altitudeM: 1, pitchRad: 0.1 },
      imu: { gyroRadS: { x: 0.1 * RAD, y: 0.2, z: 0.3 }, accelMS2: { x: 0.1, y: 0, z: -9.81 } },
      sensors: {
        magUt: { x: 20, y: 0.1, z: 44 },
        pressurePa: 100_000 - tick,
        gps: tick >= 10 ? { latitudeRad: fix.latitudeRad, longitudeRad: fix.longitudeRad, velocityMS: { x: 0, y: 25, z: 0 } } : base.sensors.gps,
        fresh: tick % 25 === 0 && tick >= 10 ? SENSOR_FRESH_GPS : 0,
      },
      output: {
        ...base.output,
        attitude: about('x', tick * 0.1 + 0.5),
        positionM: { x: 0.01 * tick + 0.2, y: east + 0.3, z: -0.001 * tick },
        velocityMS: { x: 0.4, y: 24, z: -0.4 },
        motorFrontLeft: 0.4 + tick * 1e-4,
        missionIndex: tick < 40 ? 0 : 1,
        ...(tick >= 10 ? { homeLatitudeRad: home.latitudeRad, homeLongitudeRad: home.longitudeRad } : {}),
      },
    };
  });
}

export const tickViews = (samples: readonly QuadSample[]) => samples.map((sample, tick) => sampleTickView(sample, tick, DT_S));

// A message as the encoders write it, or a frame of the type with no payload, as they never would.
export type LogEntry = { message: Message; timeUs: number } | { raw: number; timeUs: number };

// The calls a run of these ticks makes: the target when it changes, then each tick's input, output
// and, unless left out, truth.
export function tickMessages(views: readonly SimTickView[], { truth = true } = {}): LogEntry[] {
  const out: LogEntry[] = [];
  let target: ControlTarget | undefined;
  for (const { tick, timeUs, dtS, sensors, target: next, output, truth: state } of views) {
    if (next && JSON.stringify(next) !== JSON.stringify(target)) out.push({ message: { type: MESSAGE_TYPE_CONTROL_TARGET, payload: next }, timeUs });
    target = next;
    if (sensors && dtS !== undefined) out.push({ message: { type: MESSAGE_TYPE_SENSOR_FRAME, payload: { tick, dtS, sensors } }, timeUs });
    if (output) out.push({ message: { type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload: { tick, output } }, timeUs });
    if (truth && state) out.push({ message: { type: MESSAGE_TYPE_SIM_TRUTH, payload: state }, timeUs });
  }
  return out;
}

// A frame of any type, a reserved one too, which the encoders refuse to build.
export function rawFrame(type: number, sequence: number, timestampUs: number, payload = new Uint8Array()): Uint8Array {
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

export function concat(parts: readonly Uint8Array[]): Uint8Array<ArrayBuffer> {
  const out = new Uint8Array(parts.reduce((n, part) => n + part.length, 0));
  let at = 0;
  for (const part of parts) {
    out.set(part, at);
    at += part.length;
  }
  return out;
}

// The header, the entries in order and the header again, numbered from 0, as a log under ten seconds
// is written.
export function writeLog(entries: readonly LogEntry[], start = logStart()): Uint8Array<ArrayBuffer> {
  const header = (timeUs: number): LogEntry[] => headerMessages(start).map((message) => ({ message, timeUs }));
  const all = [...header(entries[0]?.timeUs ?? 0), ...entries, ...header(entries.at(-1)?.timeUs ?? 0)];
  return concat(
    all.map((entry, sequence) =>
      'raw' in entry ? rawFrame(entry.raw, sequence, entry.timeUs) : encodeFrame(entry.message.type, sequence, entry.timeUs, encodeMessage(entry.message)),
    ),
  );
}

// Where each frame of a log starts, as written.
export function frameOffsets(bytes: Uint8Array): number[] {
  const offsets: number[] = [];
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  for (let at = 0; at < bytes.length; at += FRAME_HEADER_SIZE + view.getUint16(at + 4, true) + FRAME_CRC_SIZE) offsets.push(at);
  return offsets;
}

export const logFile = (bytes: Uint8Array<ArrayBuffer>, name = 'flight.dlog') => new File([bytes], name);

export function withoutTruth(view: SimTickView): SimTickView {
  const copy = { ...view };
  delete copy.truth;
  return copy;
}

// The log from its first frame at or after timeUs, as a recording that started late is read.
export function cutBefore(bytes: Uint8Array<ArrayBuffer>, timeUs: number): Uint8Array<ArrayBuffer> {
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const at = frameOffsets(bytes).find((offset) => view.getUint32(offset + 10, true) >= timeUs);
  if (at === undefined) throw new Error(`no frame at or after ${timeUs} µs`);
  return bytes.slice(at);
}
