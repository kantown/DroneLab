import { checkImuParams, createImu, idealImuParams, STANDARD_GRAVITY_MS2, type Imu, type ImuInput, type ImuParams } from '@dronelab/sim-sensors';

import type { AxisEvent, AxisEventAt, AxisFlightParams, AxisImu, AxisSample, AxisSampleBase, AxisScenario, AxisState } from './axis';
import { checkEstimatorParams, seededImu, wholeRatio } from './common';
import {
  array,
  describe,
  ESTIMATOR_KEYS,
  finite,
  numbers,
  object,
  parseEvents,
  parseImu,
  parseImuParams,
  parseReading,
  parseUint32,
  XYZ,
  type Parse,
} from './parse';

export const AXIS_RECORDING_FORMAT = 'dronelab.axis-run';
export const AXIS_RECORDING_VERSION = 3;

// What a run was given (scenario, events) and what it produced (samples).
export interface AxisRecording {
  format: typeof AXIS_RECORDING_FORMAT;
  version: typeof AXIS_RECORDING_VERSION;
  scenario: AxisScenario;
  events: AxisEventAt[];
  samples: AxisSample[];
}

// Versions 1 (M0.1) and 2 (M1) were recorded by a controller that read the true roll: they hold
// nothing of the estimator, and a kick could also step the roll.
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
  checkScenario(scenario, checkFlight);
  const events = parseEvents(recording.events, 'events', parseEvent);
  checkEvents(events, scenario, checkFlight);
  const samples = array(recording.samples, 'samples').map((sample, i) => parseSample(sample, `samples[${i}]`));
  checkSampleTimes(samples, scenario);
  return { format: AXIS_RECORDING_FORMAT, version: AXIS_RECORDING_VERSION, scenario, events, samples };
}

// Held to the checks of a version 3 file, bar the estimator it did not have.
function parseLegacy(recording: Record<string, unknown>, version: 1 | 2): LegacyAxisRecording {
  // An ideal IMU reads the same whatever its seed, so version 1 samples, which predate the IMU, get
  // theirs from their state.
  const v1 = version === 1 ? createImu(0) : null;
  const scenario = parseScenario(recording.scenario, 'scenario', parseLegacyFlight, v1 ? () => ({ seed: 0, params: idealImuParams }) : parseImu);
  checkScenario(scenario, checkLegacyFlight);
  const events = parseEvents(recording.events, 'events', (event, path) => parseLegacyEvent(event, path, v1 !== null));
  checkEvents(events, scenario, checkLegacyFlight);
  const samples = array(recording.samples, 'samples').map((sample, i) => parseSampleBase(sample, `samples[${i}]`, v1));
  checkSampleTimes(samples, scenario);
  return { format: AXIS_RECORDING_FORMAT, version, scenario, events, samples };
}

// The app shows axis files of every version without replaying them, so nothing else checks that the
// samples are one per controller tick, each at its tick's time.
function checkSampleTimes(samples: readonly AxisSampleBase[], scenario: Pick<AxisScenario, 'durationS' | 'controlDtS'>) {
  const ticks = Math.round(scenario.durationS / scenario.controlDtS) + 1;
  if (samples.length !== ticks) throw new Error(`samples must hold one sample per controller tick, ${ticks}, got ${samples.length}`);
  for (const [tick, sample] of samples.entries()) {
    // Computed as the sim computed it, so a file it wrote matches exactly.
    const tS = tick * scenario.controlDtS;
    if (sample.tS !== tS) throw new Error(`samples[${tick}].tS must be ${tS}, got ${sample.tS}`);
  }
}

// A file of a few hundred bytes could ask for any amount of work, and the app stepped a run
// synchronously and kept every sample. 300000 controller steps is 10 min at the built-in 500 Hz
// (about 140 MB of JSON with a noisy IMU); 100 physics steps per tick is 25 times the built-in 4
// and kept the worst case, 3e7 physics steps, around a second.
const MAX_TICKS = 300_000;
const MAX_PHYSICS_STEPS_PER_TICK = 100;

type Scenario<F> = Omit<AxisScenario, 'flight'> & { flight: F };

// The checks the sim ran on a scenario when the page still replayed these files: kept, so that a
// file refused then is still refused, with the same message.
function checkScenario<F>(scenario: Scenario<F>, checkFlight: (flight: F, what: string) => void) {
  try {
    wholeRatio(scenario.controlDtS, scenario.physicsDtS, 'controlDtS / physicsDtS');
    wholeRatio(scenario.durationS, scenario.controlDtS, 'durationS / controlDtS');
    checkFlight(scenario.flight, 'scenario.flight');
    checkImuParams(scenario.imu.params, 'scenario.imu.params');
    seededImu(scenario.imu.seed);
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

type Event<F> = { kind: 'params'; flight: F } | { kind: 'imu'; params: ImuParams } | { kind: 'disturb' };

// As the sim checked its schedule, whose paths named an event by its place alone.
function checkEvents<F>(
  events: readonly { tick: number; event: Event<F> }[],
  scenario: Pick<AxisScenario, 'durationS' | 'controlDtS'>,
  checkFlight: (flight: F, what: string) => void,
) {
  const lastTick = Math.round(scenario.durationS / scenario.controlDtS);
  events.forEach(({ tick, event }, i) => {
    const previous = events[i - 1]?.tick ?? 0;
    if (!Number.isInteger(tick) || tick < previous || tick > lastTick) {
      throw new Error(`events[${i}].tick must be a whole tick in [${previous}, ${lastTick}], got ${tick}`);
    }
    if (event.kind === 'params') checkFlight(event.flight, `events[${i}].flight`);
    else if (event.kind === 'imu') checkImuParams(event.params, `events[${i}].params`);
  });
}

// The core held params as float32, where a double past ~3.4e38 is already Infinity.
function checkLegacyFlight(flight: LegacyAxisFlightParams, what: string) {
  const { kp, ki, kd, iLimit, outLimit } = flight.roll;
  if (![kp, ki, kd, iLimit, outLimit, flight.baseThrottle].every((v) => Number.isFinite(Math.fround(v)))) {
    throw new Error(`${what} must be finite as float32`);
  }
}

function checkFlight(flight: AxisFlightParams, what: string) {
  checkLegacyFlight(flight, what);
  checkEstimatorParams(flight.attitude, `${what}.attitude`);
}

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
  const imu = v1 ? v1.sense(onThePivot(state), idealImuParams) : parseReading(sample.imu, `${path}.imu`);
  const output = object(sample.output, `${path}.output`);
  return {
    ...state,
    imu,
    output: {
      ...numbers(output, `${path}.output`, ['motorLeft', 'motorRight']),
      rollPid: numbers(output.rollPid, `${path}.output.rollPid`, ['p', 'i', 'd', 'out']),
      flags: parseUint32(output.flags, `${path}.output.flags`),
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

// The IMU sat at the centre of mass on the fixed pivot (M1 Decisions), which never accelerates, so
// the specific force was (0, 0, -g) in NED rotated into the body by the roll.
function onThePivot(state: AxisState): ImuInput {
  const g = STANDARD_GRAVITY_MS2;
  return {
    bodyRateRadS: { x: state.rollRateRadS, y: 0, z: 0 },
    specificForceMS2: { x: 0, y: -g * Math.sin(state.rollRad), z: -g * Math.cos(state.rollRad) },
  };
}
