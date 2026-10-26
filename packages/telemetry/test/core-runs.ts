import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore, type FlightCore } from '@dronelab/flight-wasm';
import {
  FLIGHT_MODE_ANGLE,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_MISSION_LOAD,
  MESSAGE_TYPE_PARAMS,
  MESSAGE_TYPE_RESET,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SIM_TRUTH,
  SENSOR_FRESH_BARO,
  SENSOR_FRESH_MAG,
  type ControlTarget,
  type CorePlatform,
  type FlightParams,
  type LogStart,
  type Message,
  type PidParams,
  type SensorFrame,
  type Waypoint,
} from '@dronelab/protocol';

import { readLog, type LogModel } from '../src';
import { DT_US, logStart, simTruth, writeLog, type Timed } from './logs';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));

export const flightCore = (): Promise<FlightCore> => createFlightCore(wasm);

const IDENTITY = await flightCore();

// The header of a log this build recorded.
export const coreStart = (overrides: Partial<LogStart> = {}): LogStart =>
  logStart({ coreId: IDENTITY.coreId, sourceId: IDENTITY.sourceId, platform: IDENTITY.platform as CorePlatform, ...overrides });

const pid = (kp: number, ki: number, kd: number, iLimit: number, outLimit: number): PidParams => ({ kp, ki, kd, iLimit, outLimit });
const ZERO = { x: 0, y: 0, z: 0 };

// The M3 angle-mode tuning, with the magnetometer, the position estimate and navigation off.
export const PARAMS: FlightParams = {
  angleKp: 6,
  tiltRateLimitRadS: 4,
  rollRate: pid(0.06, 0.4, 0.0006, 0.05, 0.3),
  pitchRate: pid(0.06, 0.4, 0.0006, 0.05, 0.3),
  yawRate: pid(0.3, 0.3, 0, 0.02, 0.2),
  dCutoffHz: 40,
  attitude: {
    kp: 0.12,
    ki: 0.003,
    biasLimitRadS: 0.17,
    alignSamples: 250,
    alignAccelSpreadMS2: 0.6,
    alignGyroSpreadRadS: 0.05,
    alignTimeoutS: 0.9,
    magKp: 0,
    magMinHorizontalUt: 0,
    declinationRad: 0,
    magOffsetUt: ZERO,
    magTimeoutS: 0,
    compensatedKp: 0,
  },
  position: { horizontalTauS: 0, verticalTauS: 0, gpsTimeoutS: 0, baroTimeoutS: 0, accelerationCutoffHz: 0 },
  navigation: {
    positionKp: 0,
    velocity: pid(0, 0, 0, 0, 0),
    altitudeKp: 0,
    climb: pid(0, 0, 0, 0, 0),
    hoverThrottle: 0,
    minCollective: 0,
    maxSpeedMS: 0,
    maxClimbMS: 0,
    maxDescentMS: 0,
    maxDescentAccelerationMS2: 0,
    maxTiltRad: 0,
    headingKp: 0,
    maxYawRateRadS: 0,
    acceptanceRadiusM: 0,
  },
};

// The first update after a still alignment window of PARAMS.attitude.alignSamples.
export const ALIGNED = 249;

// Level and still but for a wobble well inside the alignment spreads, so the core aligns at ALIGNED
// and every rate loop term moves after it.
export function sensors(tick: number): SensorFrame {
  const wobble = (k: number, amplitude: number) => Math.fround(amplitude * Math.sin(tick * (0.31 + 0.07 * k) + k));
  return {
    gyroRadS: { x: wobble(0, 0.004), y: wobble(1, 0.004), z: wobble(2, 0.002) },
    accelMS2: { x: wobble(3, 0.05), y: wobble(4, 0.05), z: Math.fround(-9.80665 + wobble(5, 0.05)) },
    magUt: { x: 20, y: 1, z: 45 },
    pressurePa: Math.fround(101325 + wobble(6, 2)),
    gps: { latitudeBam: 0, longitudeBam: 0, velocityMS: ZERO },
    fresh: SENSOR_FRESH_BARO | (tick % 5 === 0 ? SENSOR_FRESH_MAG : 0),
  };
}

export function target(overrides: Partial<ControlTarget> = {}): ControlTarget {
  return {
    rollRad: 0,
    pitchRad: 0,
    yawRateRadS: 0,
    throttle: 0.5,
    mode: FLIGHT_MODE_ANGLE,
    climbRateMS: 0,
    latitudeBam: 0,
    longitudeBam: 0,
    altitudeM: 0,
    headingRad: 0,
    ...overrides,
  };
}

export const MISSION: Waypoint[] = [
  { latitudeBam: 553_000_000, longitudeBam: 196_000_000, altitudeM: 10 },
  { latitudeBam: 553_100_000, longitudeBam: 196_100_000, altitudeM: 20 },
];

export interface CallsOptions {
  ticks: number;
  // Calls before a tick's update, after the ones every run makes before tick 0.
  before?: Readonly<Record<number, readonly Message[]>>;
  dtS?: (tick: number) => number;
  timeUs?: (tick: number) => number;
}

// A run's calls as the core gets them: params, reset, mission and target, then each tick's input.
export function calls(options: CallsOptions): Timed[] {
  const time = options.timeUs ?? ((tick: number) => tick * DT_US);
  const out: Timed[] = [
    { message: { type: MESSAGE_TYPE_PARAMS, payload: PARAMS }, timeUs: time(0) },
    { message: { type: MESSAGE_TYPE_RESET }, timeUs: time(0) },
    { message: { type: MESSAGE_TYPE_MISSION_LOAD, payload: { current: 0 }, items: MISSION }, timeUs: time(0) },
    { message: { type: MESSAGE_TYPE_CONTROL_TARGET, payload: target() }, timeUs: time(0) },
  ];
  for (let tick = 0; tick < options.ticks; tick++) {
    const timeUs = time(tick);
    for (const message of options.before?.[tick] ?? []) out.push({ message, timeUs });
    const dtS = options.dtS?.(tick) ?? Math.fround(0.002);
    out.push({ message: { type: MESSAGE_TYPE_SENSOR_FRAME, payload: { tick, dtS, sensors: sensors(tick) } }, timeUs });
  }
  return out;
}

// Runs the calls through a fresh core as a sim run does, with each tick's output and truth after its
// input.
export async function record(inputs: readonly Timed[]): Promise<Timed[]> {
  const core = await flightCore();
  let held: ControlTarget | undefined;
  const out: Timed[] = [];
  for (const timed of inputs) {
    out.push(timed);
    const { message, timeUs } = timed;
    if (message.type === MESSAGE_TYPE_PARAMS) core.setParams(message.payload);
    else if (message.type === MESSAGE_TYPE_RESET) core.reset();
    else if (message.type === MESSAGE_TYPE_MISSION_LOAD) core.loadMission(message.items, message.payload.current);
    else if (message.type === MESSAGE_TYPE_CONTROL_TARGET) held = message.payload;
    else if (message.type === MESSAGE_TYPE_SENSOR_FRAME) {
      const { tick, dtS, sensors } = message.payload;
      out.push({ message: { type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload: { tick, output: core.update(sensors, held!, dtS) } }, timeUs });
      out.push({ message: { type: MESSAGE_TYPE_SIM_TRUTH, payload: simTruth(tick) }, timeUs });
    }
  }
  return out;
}

export function read(bytes: Uint8Array): LogModel {
  const result = readLog(bytes);
  if (!result.ok) throw new Error(result.reason);
  return result.model;
}

export const modelOf = (run: readonly Timed[], start = coreStart(), intervalUs?: number): LogModel => read(writeLog(run, start, intervalUs));

const TICK_TYPES = new Set<number>([MESSAGE_TYPE_SENSOR_FRAME, MESSAGE_TYPE_FLIGHT_OUTPUT, MESSAGE_TYPE_SIM_TRUTH]);

// Where a recorded run holds a tick's SENSOR_FRAME, FLIGHT_OUTPUT or SIM_TRUTH.
export function tickIndex(run: readonly Timed[], type: number, tick: number): number {
  const index = run.findIndex(({ message }) => message.type === type && (message as { payload: { tick: number } }).payload.tick === tick);
  if (index < 0) throw new Error(`the run has no message ${type} for tick ${tick}`);
  return index;
}

// Where a recorded run holds a call of a type among those just before a tick's input.
export function callIndex(run: readonly Timed[], type: number, tick: number): number {
  for (let i = tickIndex(run, MESSAGE_TYPE_SENSOR_FRAME, tick) - 1; i >= 0 && !TICK_TYPES.has(run[i]!.message.type); i--) {
    if (run[i]!.message.type === type) return i;
  }
  throw new Error(`the run has no call ${type} before tick ${tick}`);
}

export const without = (run: readonly Timed[], index: number): Timed[] => run.filter((_, i) => i !== index);

// The run with one message moved to just after a tick's output and truth, keeping its time.
export function movedAfter(run: readonly Timed[], index: number, tick: number): Timed[] {
  const rest = without(run, index);
  const at = tickIndex(rest, MESSAGE_TYPE_SIM_TRUTH, tick) + 1;
  return [...rest.slice(0, at), { ...run[index]!, timeUs: rest[at - 1]!.timeUs }, ...rest.slice(at)];
}

// The run with one message replaced.
export function replaced(run: readonly Timed[], index: number, message: Message): Timed[] {
  return run.map((timed, i) => (i === index ? { ...timed, message } : timed));
}
