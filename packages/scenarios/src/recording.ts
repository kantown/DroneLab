import type { EstimatorParams, AxisFlightCore, AxisFlightParams } from '@dronelab/flight-wasm';
import { createImu, idealImuParams, type Imu, type ImuParams, type ImuReading } from '@dronelab/sim-sensors';

import {
  createAxisSim,
  type AxisEvent,
  type AxisEventAt,
  type AxisImu,
  type AxisSample,
  type AxisSampleBase,
  type AxisScenario,
} from './axis';
import { rollRecovery } from './roll-recovery';

export const AXIS_RECORDING_FORMAT = 'dronelab.axis-run';
export const AXIS_RECORDING_VERSION = 3;

// What a run was given (scenario, events) and what it produced (samples), so a replay can be checked.
export interface AxisRecording {
  format: typeof AXIS_RECORDING_FORMAT;
  version: typeof AXIS_RECORDING_VERSION;
  scenario: AxisScenario;
  events: AxisEventAt[];
  samples: AxisSample[];
}

// Versions 1 (M0.1) and 2 (M1) were recorded by a controller that read the true roll: they import
// for viewing, but this core cannot replay them. They hold nothing of the estimator, and a kick
// could also step the roll.
export interface LegacyAxisRecording {
  format: typeof AXIS_RECORDING_FORMAT;
  version: 1 | 2;
  scenario: LegacyAxisScenario;
  events: LegacyAxisEventAt[];
  samples: AxisSampleBase[];
}

export type LegacyAxisFlightParams = Omit<AxisFlightParams, 'attitude'>;

export interface LegacyAxisScenario extends Omit<AxisScenario, 'flight'> {
  flight: LegacyAxisFlightParams;
}

export type LegacyAxisEvent =
  | { kind: 'params'; flight: LegacyAxisFlightParams }
  | { kind: 'imu'; params: ImuParams }
  | { kind: 'disturb'; deltaRollRad: number; deltaRollRateRadS: number };

export interface LegacyAxisEventAt {
  tick: number;
  event: LegacyAxisEvent;
}

export type ImportedAxisRecording = AxisRecording | LegacyAxisRecording;

export function isReplayable(recording: ImportedAxisRecording): recording is AxisRecording {
  return recording.version === AXIS_RECORDING_VERSION;
}

export interface AxisRun {
  readonly events: readonly AxisEventAt[];
  readonly samples: readonly AxisSample[];
}

// `tick` is the first tick whose sample differs, or the length of the shorter run.
export type AxisReplayCheck = { matches: true } | { matches: false; tick: number; reason: string };

// Built through the parser so that what is exported always imports: it is a deep copy, and a NaN or
// infinity (which JSON.stringify would write as null) throws here rather than when the file is read.
export function createAxisRecording(scenario: AxisScenario, run: AxisRun): AxisRecording {
  return parseCurrent({
    format: AXIS_RECORDING_FORMAT,
    version: AXIS_RECORDING_VERSION,
    scenario,
    events: run.events,
    samples: run.samples,
  });
}

// For untrusted input, e.g. JSON.parse of an imported file. Returns fresh objects holding only the
// known fields, or throws naming the first offending path.
export function parseAxisRecording(json: unknown): ImportedAxisRecording {
  const recording = object(json, 'recording');
  if (recording.format !== AXIS_RECORDING_FORMAT) {
    throw new Error(`format must be "${AXIS_RECORDING_FORMAT}", got ${describe(recording.format)}`);
  }
  if (recording.version === 1 || recording.version === 2) return parseLegacy(recording, recording.version);
  return parseCurrent(recording);
}

function parseCurrent(recording: Record<string, unknown>): AxisRecording {
  if (recording.version !== AXIS_RECORDING_VERSION) {
    throw new Error(`version must be 1, 2 or ${AXIS_RECORDING_VERSION}, got ${describe(recording.version)}`);
  }
  const scenario = parseScenario(recording.scenario, 'scenario', parseFlight, parseImu);
  checkScenario(scenario);
  const events = parseEvents(recording.events, 'events', parseEvent);
  checkReplays(scenario, events);
  return {
    format: AXIS_RECORDING_FORMAT,
    version: AXIS_RECORDING_VERSION,
    scenario,
    events,
    samples: array(recording.samples, 'samples').map((sample, i) => parseSample(sample, `samples[${i}]`)),
  };
}

// Held to the sim's own checks as a version 3 file is, with an estimator added that is never run,
// so that a file which parses shows a run the sim could have run. Without a replay to check its
// samples, they must also be one per controller tick, each at its tick's time.
function parseLegacy(recording: Record<string, unknown>, version: 1 | 2): LegacyAxisRecording {
  // An ideal IMU reads the same whatever its seed, so version 1 samples, which predate the IMU, get
  // theirs from their state.
  const v1 = version === 1 ? createImu(0) : null;
  const scenario = parseScenario(recording.scenario, 'scenario', parseLegacyFlight, v1 ? () => ({ seed: 0, params: idealImuParams }) : parseImu);
  const checkable = { ...scenario, flight: withEstimator(scenario.flight) };
  checkScenario(checkable);
  const events = parseEvents(recording.events, 'events', (event, path) => parseLegacyEvent(event, path, v1 !== null));
  checkReplays(
    checkable,
    events.map(({ tick, event }) => ({ tick, event: event.kind === 'params' ? { kind: 'params', flight: withEstimator(event.flight) } : event })),
  );
  const samples = array(recording.samples, 'samples').map((sample, i) => parseSampleBase(sample, `samples[${i}]`, v1));
  const ticks = Math.round(scenario.durationS / scenario.controlDtS) + 1;
  if (samples.length !== ticks) throw new Error(`samples must hold one sample per controller tick, ${ticks}, got ${samples.length}`);
  for (const [tick, sample] of samples.entries()) {
    // Computed as the sim computes it, so a file it wrote matches exactly.
    const tS = tick * scenario.controlDtS;
    if (sample.tS !== tS) throw new Error(`samples[${tick}].tS must be ${tS}, got ${sample.tS}`);
  }
  return { format: AXIS_RECORDING_FORMAT, version, scenario, events, samples };
}

const withEstimator = (flight: LegacyAxisFlightParams): AxisFlightParams => ({ ...flight, attitude: rollRecovery.flight.attitude });

export function compareAxisSamples(recorded: readonly AxisSample[], replayed: readonly AxisSample[]): AxisReplayCheck {
  for (const [tick, a] of recorded.entries()) {
    const b = replayed[tick];
    if (!b) break;
    // !== rather than Object.is: JSON writes -0 as 0, and a recording cannot hold NaN.
    const differs = SAMPLE_FIELDS.find(([, get]) => get(a) !== get(b));
    if (differs) {
      const [path, get] = differs;
      return { matches: false, tick, reason: `${path} differs at tick ${tick}: ${get(a)} recorded, ${get(b)} replayed` };
    }
  }
  if (recorded.length !== replayed.length) {
    return {
      matches: false,
      tick: Math.min(recorded.length, replayed.length),
      reason: `the recording has ${recorded.length} samples, the replay ${replayed.length}`,
    };
  }
  return { matches: true };
}

const SAMPLE_FIELDS: readonly (readonly [string, (s: AxisSample) => number])[] = [
  ['tS', (s) => s.tS],
  ['rollRad', (s) => s.rollRad],
  ['rollRateRadS', (s) => s.rollRateRadS],
  ['targetRollRad', (s) => s.targetRollRad],
  ['imu.gyroRadS.x', (s) => s.imu.gyroRadS.x],
  ['imu.gyroRadS.y', (s) => s.imu.gyroRadS.y],
  ['imu.gyroRadS.z', (s) => s.imu.gyroRadS.z],
  ['imu.accelMS2.x', (s) => s.imu.accelMS2.x],
  ['imu.accelMS2.y', (s) => s.imu.accelMS2.y],
  ['imu.accelMS2.z', (s) => s.imu.accelMS2.z],
  ['output.motorLeft', (s) => s.output.motorLeft],
  ['output.motorRight', (s) => s.output.motorRight],
  ['output.rollPid.p', (s) => s.output.rollPid.p],
  ['output.rollPid.i', (s) => s.output.rollPid.i],
  ['output.rollPid.d', (s) => s.output.rollPid.d],
  ['output.rollPid.out', (s) => s.output.rollPid.out],
  ['output.flags', (s) => s.output.flags],
  ['output.attitude.w', (s) => s.output.attitude.w],
  ['output.attitude.x', (s) => s.output.attitude.x],
  ['output.attitude.y', (s) => s.output.attitude.y],
  ['output.attitude.z', (s) => s.output.attitude.z],
  ['output.gyroBiasRadS.x', (s) => s.output.gyroBiasRadS.x],
  ['output.gyroBiasRadS.y', (s) => s.output.gyroBiasRadS.y],
  ['output.gyroBiasRadS.z', (s) => s.output.gyroBiasRadS.z],
];

// Never stepped: it only lets the parser run the sim's own checks without a real core.
const INERT_CORE: AxisFlightCore = {
  setParams() {},
  reset() {},
  update() {
    throw new Error('the inert core is never stepped');
  },
  layout: () => [],
};

// A file of a few hundred bytes can ask for any amount of work, and the app steps a run
// synchronously and keeps every sample. 300000 controller steps is 10 min at the built-in 500 Hz
// (about 140 MB of JSON with a noisy IMU); 100 physics steps per tick is 25 times the built-in 4
// and keeps the worst case, 3e7 physics steps, around a second.
const MAX_TICKS = 300_000;
const MAX_PHYSICS_STEPS_PER_TICK = 100;

// A scenario the sim would reject (step ratios that are not whole) fails the parse, so a recording
// that parses also starts.
function checkScenario(scenario: AxisScenario) {
  try {
    createAxisSim(scenario, INERT_CORE);
  } catch (e) {
    throw new Error(`scenario: ${e instanceof Error ? e.message : String(e)}`, { cause: e });
  }
  const physicsSteps = Math.round(scenario.controlDtS / scenario.physicsDtS);
  if (physicsSteps > MAX_PHYSICS_STEPS_PER_TICK) {
    throw new Error(`scenario.controlDtS / scenario.physicsDtS must be at most ${MAX_PHYSICS_STEPS_PER_TICK}, got ${physicsSteps}`);
  }
  const lastTick = Math.round(scenario.durationS / scenario.controlDtS);
  if (lastTick > MAX_TICKS) {
    throw new Error(`scenario.durationS / scenario.controlDtS must be at most ${MAX_TICKS}, got ${lastTick}`);
  }
}

// The sim's own checks on the events as well (gains that overflow its float32 core, say), so the
// replay of a recording that parses cannot throw. The sim calls the events its schedule.
function checkReplays(scenario: AxisScenario, events: readonly AxisEventAt[]) {
  try {
    createAxisSim(scenario, INERT_CORE, events);
  } catch (e) {
    throw new Error((e instanceof Error ? e.message : String(e)).replace(/^schedule/, 'events'), { cause: e });
  }
}

type Parse<T> = (value: unknown, path: string) => T;

function parseScenario<F>(value: unknown, path: string, flight: Parse<F>, imu: Parse<AxisImu>) {
  const scenario = object(value, path);
  if (typeof scenario.name !== 'string') throw new Error(`${path}.name must be a string, got ${describe(scenario.name)}`);
  return {
    name: scenario.name,
    ...numbers(scenario, path, ['durationS', 'physicsDtS', 'controlDtS', 'targetRollRad']),
    initial: numbers(scenario.initial, `${path}.initial`, ['rollRad', 'rollRateRadS']),
    axis: numbers(scenario.axis, `${path}.axis`, ['maxThrustN', 'armM', 'inertiaKgM2']),
    flight: flight(scenario.flight, `${path}.flight`),
    imu: imu(scenario.imu, `${path}.imu`),
    criteria: numbers(scenario.criteria, `${path}.criteria`, ['settledFromS', 'maxSettledErrorRad']),
  };
}

function parseLegacyFlight(value: unknown, path: string): LegacyAxisFlightParams {
  const flight = object(value, path);
  return {
    roll: numbers(flight.roll, `${path}.roll`, ['kp', 'ki', 'kd', 'iLimit', 'outLimit']),
    baseThrottle: finite(flight.baseThrottle, `${path}.baseThrottle`),
  };
}

function parseFlight(value: unknown, path: string): AxisFlightParams {
  const legacy = parseLegacyFlight(value, path);
  return { ...legacy, attitude: numbers(object(value, path).attitude, `${path}.attitude`, ESTIMATOR_KEYS) };
}

// Ranges, and a whole window, are left to the sim's own checks.
const ESTIMATOR_KEYS = [
  'kp',
  'ki',
  'biasLimitRadS',
  'alignSamples',
  'alignAccelSpreadMS2',
  'alignGyroSpreadRadS',
  'alignTimeoutS',
] as const satisfies readonly (keyof EstimatorParams)[];

function parseImu(value: unknown, path: string): AxisImu {
  const imu = object(value, path);
  return { seed: finite(imu.seed, `${path}.seed`), params: parseImuParams(imu.params, `${path}.params`) };
}

const XYZ = ['x', 'y', 'z'] as const;

function parseImuParams(value: unknown, path: string): ImuParams {
  const params = object(value, path);
  return {
    ...numbers(params, path, ['gyroSigmaRadS', 'accelSigmaMS2']),
    gyroBiasRadS: numbers(params.gyroBiasRadS, `${path}.gyroBiasRadS`, XYZ),
    accelBiasMS2: numbers(params.accelBiasMS2, `${path}.accelBiasMS2`, XYZ),
  };
}

// Whole, ordered and in range is left to checkReplays, which runs the sim's own tick checks.
function parseEvents<E>(value: unknown, path: string, parse: Parse<E>): { tick: number; event: E }[] {
  return array(value, path).map((item, i) => {
    const at = `${path}[${i}]`;
    const { tick, event } = object(item, at);
    return { tick: finite(tick, `${at}.tick`), event: parse(event, `${at}.event`) };
  });
}

function parseEvent(value: unknown, path: string): AxisEvent {
  const event = object(value, path);
  switch (event.kind) {
    case 'params':
      return { kind: 'params', flight: parseFlight(event.flight, `${path}.flight`) };
    case 'imu':
      return { kind: 'imu', params: parseImuParams(event.params, `${path}.params`) };
    case 'disturb':
      return { kind: 'disturb', ...numbers(event, path, ['deltaRollRateRadS']) };
    default:
      throw unknownKind(event.kind, path);
  }
}

function parseLegacyEvent(value: unknown, path: string, v1: boolean): LegacyAxisEvent {
  const event = object(value, path);
  switch (event.kind) {
    case 'params':
      return { kind: 'params', flight: parseLegacyFlight(event.flight, `${path}.flight`) };
    case 'imu':
      // Its samples are rebuilt from an ideal IMU, which such an event would contradict.
      if (v1) throw new Error(`${path}.kind cannot be "imu" in version 1, which had no IMU`);
      return { kind: 'imu', params: parseImuParams(event.params, `${path}.params`) };
    case 'disturb':
      return { kind: 'disturb', ...numbers(event, path, ['deltaRollRad', 'deltaRollRateRadS']) };
    default:
      throw unknownKind(event.kind, path);
  }
}

const unknownKind = (kind: unknown, path: string) => new Error(`${path}.kind must be "params", "imu" or "disturb", got ${describe(kind)}`);

// v1: the ideal IMU that rebuilds the reading of a version 1 sample, which has none.
function parseSampleBase(value: unknown, path: string, v1: Imu | null): AxisSampleBase {
  const sample = object(value, path);
  const state = numbers(sample, path, ['tS', 'rollRad', 'rollRateRadS', 'targetRollRad']);
  const imu = v1 ? v1.read(state, idealImuParams) : parseReading(sample.imu, `${path}.imu`);
  const output = object(sample.output, `${path}.output`);
  const flags = output.flags;
  if (typeof flags !== 'number' || !Number.isInteger(flags) || flags < 0 || flags > 0xffffffff) {
    throw new Error(`${path}.output.flags must be a whole number in [0, ${0xffffffff}], got ${describe(flags)}`);
  }
  return {
    ...state,
    imu,
    output: {
      ...numbers(output, `${path}.output`, ['motorLeft', 'motorRight']),
      rollPid: numbers(output.rollPid, `${path}.output.rollPid`, ['p', 'i', 'd', 'out']),
      flags,
    },
  };
}

function parseSample(value: unknown, path: string): AxisSample {
  const base = parseSampleBase(value, path, null);
  const output = object(object(value, path).output, `${path}.output`);
  return {
    ...base,
    output: {
      ...base.output,
      attitude: numbers(output.attitude, `${path}.output.attitude`, ['w', 'x', 'y', 'z']),
      gyroBiasRadS: numbers(output.gyroBiasRadS, `${path}.output.gyroBiasRadS`, XYZ),
    },
  };
}

function parseReading(value: unknown, path: string): ImuReading {
  const reading = object(value, path);
  return {
    gyroRadS: numbers(reading.gyroRadS, `${path}.gyroRadS`, XYZ),
    accelMS2: numbers(reading.accelMS2, `${path}.accelMS2`, XYZ),
  };
}

function object(value: unknown, path: string): Record<string, unknown> {
  if (typeof value !== 'object' || value === null || Array.isArray(value)) {
    throw new Error(`${path} must be an object, got ${describe(value)}`);
  }
  return value as Record<string, unknown>;
}

function array(value: unknown, path: string): unknown[] {
  if (!Array.isArray(value)) throw new Error(`${path} must be an array, got ${describe(value)}`);
  return value;
}

function finite(value: unknown, path: string): number {
  if (typeof value !== 'number' || !Number.isFinite(value)) {
    throw new Error(`${path} must be a finite number, got ${describe(value)}`);
  }
  return value;
}

function numbers<K extends string>(value: unknown, path: string, keys: readonly K[]): Record<K, number> {
  const fields = object(value, path);
  return Object.fromEntries(keys.map((key) => [key, finite(fields[key], `${path}.${key}`)])) as Record<K, number>;
}

function describe(value: unknown): string {
  if (value === undefined) return 'nothing';
  if (Array.isArray(value)) return 'an array';
  if (typeof value === 'object' && value !== null) return 'an object';
  if (typeof value === 'string') return JSON.stringify(value.length > 40 ? `${value.slice(0, 40)}…` : value);
  return String(value);
}
