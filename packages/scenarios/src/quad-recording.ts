import type { FlightCore, PidOutput, PidParams } from '@dronelab/flight-wasm';
import type { QuadMotors, QuadParams } from '@dronelab/physics';

import { array, describe, ESTIMATOR_KEYS, finite, numbers, object, parseEvents, parseFlags, parseImu, parseImuParams, parseReading, XYZ } from './parse';
import {
  createQuadSim,
  QUAD_SAMPLE_FIELDS,
  type QuadEvent,
  type QuadEventAt,
  type QuadFlightParams,
  type QuadOutput,
  type QuadSample,
  type QuadScenario,
  type QuadTarget,
} from './quad';

export const QUAD_RECORDING_FORMAT = 'dronelab.quad-run';
export const QUAD_RECORDING_VERSION = 1;

// What a run was given (scenario, events) and what it produced (samples), so a replay can be checked.
export interface QuadRecording {
  format: typeof QUAD_RECORDING_FORMAT;
  version: typeof QUAD_RECORDING_VERSION;
  scenario: QuadScenario;
  events: QuadEventAt[];
  samples: QuadSample[];
}

export interface QuadRun {
  readonly events: readonly QuadEventAt[];
  readonly samples: readonly QuadSample[];
}

// `tick` is the first tick whose sample differs, or the length of the shorter run.
export type QuadReplayCheck = { matches: true } | { matches: false; tick: number; reason: string };

// Built through the parser so that what is exported always imports: it is a deep copy, and a NaN or
// infinity (which JSON.stringify would write as null) throws here rather than when the file is read.
export function createQuadRecording(scenario: QuadScenario, run: QuadRun): QuadRecording {
  return parseQuadRecording({
    format: QUAD_RECORDING_FORMAT,
    version: QUAD_RECORDING_VERSION,
    scenario,
    events: run.events,
    samples: run.samples,
  });
}

// For untrusted input, e.g. JSON.parse of an imported file. Returns fresh objects holding only the
// known fields, or throws naming the first offending path.
export function parseQuadRecording(json: unknown): QuadRecording {
  const recording = object(json, 'recording');
  if (recording.format !== QUAD_RECORDING_FORMAT) {
    throw new Error(`format must be "${QUAD_RECORDING_FORMAT}", got ${describe(recording.format)}`);
  }
  if (recording.version !== QUAD_RECORDING_VERSION) {
    throw new Error(`version must be ${QUAD_RECORDING_VERSION}, got ${describe(recording.version)}`);
  }
  const scenario = parseScenario(recording.scenario, 'scenario');
  checkScenario(scenario);
  const events = parseEvents(recording.events, 'events', parseEvent);
  checkReplays(scenario, events);
  return {
    format: QUAD_RECORDING_FORMAT,
    version: QUAD_RECORDING_VERSION,
    scenario,
    events,
    samples: array(recording.samples, 'samples').map((sample, i) => parseSample(sample, `samples[${i}]`)),
  };
}

export function compareQuadSamples(recorded: readonly QuadSample[], replayed: readonly QuadSample[]): QuadReplayCheck {
  for (const [tick, a] of recorded.entries()) {
    const b = replayed[tick];
    if (!b) break;
    if (a.held !== b.held) {
      return { matches: false, tick, reason: `held differs at tick ${tick}: ${a.held} recorded, ${b.held} replayed` };
    }
    // !== rather than Object.is: JSON writes -0 as 0, and a recording cannot hold NaN.
    const differs = QUAD_SAMPLE_FIELDS.find(([, get]) => get(a) !== get(b));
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

// Never stepped: it only lets the parser run the sim's own checks without a real core.
const INERT_CORE: FlightCore = {
  setParams() {},
  reset() {},
  update() {
    throw new Error('the inert core is never stepped');
  },
  loadMission: () => false,
  mission: () => [],
  nedFromHome: () => null,
  layout: () => [],
  values: () => [],
};

// A file of a few hundred bytes can ask for any amount of work, and the app steps a run
// synchronously and keeps every sample. 150000 controller steps is 5 min at the built-in 500 Hz
// (about 240 MB of JSON); 100 physics steps per tick is 25 times the built-in 4 and keeps the worst
// case, 1.5e7 physics steps, around 2 s.
const MAX_TICKS = 150_000;
const MAX_PHYSICS_STEPS_PER_TICK = 100;

function checkScenario(scenario: QuadScenario) {
  const physicsSteps = Math.round(scenario.controlDtS / scenario.physicsDtS);
  if (physicsSteps > MAX_PHYSICS_STEPS_PER_TICK) {
    throw new Error(`scenario.controlDtS / scenario.physicsDtS must be at most ${MAX_PHYSICS_STEPS_PER_TICK}, got ${physicsSteps}`);
  }
  const lastTick = Math.round(scenario.durationS / scenario.controlDtS);
  if (lastTick > MAX_TICKS) {
    throw new Error(`scenario.durationS / scenario.controlDtS must be at most ${MAX_TICKS}, got ${lastTick}`);
  }
}

// The sim's own checks on the scenario and the events (gains that overflow its float32 core, say),
// so a recording that parses also starts, and its replay cannot throw. The sim calls the events its
// schedule.
function checkReplays(scenario: QuadScenario, events: readonly QuadEventAt[]) {
  try {
    createQuadSim(scenario, INERT_CORE, events);
  } catch (e) {
    throw new Error((e instanceof Error ? e.message : String(e)).replace(/^schedule/, 'events'), { cause: e });
  }
}

const WXYZ = ['w', 'x', 'y', 'z'] as const;
const MOTORS = ['motorFrontLeft', 'motorFrontRight', 'motorRearRight', 'motorRearLeft'] as const satisfies readonly (keyof QuadMotors)[];
const PID_KEYS = ['kp', 'ki', 'kd', 'iLimit', 'outLimit'] as const satisfies readonly (keyof PidParams)[];
const PID_TERMS = ['p', 'i', 'd', 'out'] as const satisfies readonly (keyof PidOutput)[];
const TARGET_KEYS = ['rollRad', 'pitchRad', 'yawRateRadS', 'throttle'] as const satisfies readonly (keyof QuadTarget)[];

// Ranges are left to the sim's own checks.
function parseScenario(value: unknown, path: string): QuadScenario {
  const scenario = object(value, path);
  if (typeof scenario.name !== 'string') throw new Error(`${path}.name must be a string, got ${describe(scenario.name)}`);
  const initial = object(scenario.initial, `${path}.initial`);
  return {
    name: scenario.name,
    ...numbers(scenario, path, ['durationS', 'physicsDtS', 'controlDtS', 'releaseS']),
    initial: {
      positionM: numbers(initial.positionM, `${path}.initial.positionM`, XYZ),
      attitude: numbers(initial.attitude, `${path}.initial.attitude`, WXYZ),
    },
    target: numbers(scenario.target, `${path}.target`, TARGET_KEYS),
    vehicle: parseVehicle(scenario.vehicle, `${path}.vehicle`),
    flight: parseFlight(scenario.flight, `${path}.flight`),
    imu: parseImu(scenario.imu, `${path}.imu`),
    criteria: numbers(scenario.criteria, `${path}.criteria`, ['settledFromS', 'maxTiltErrorRad', 'maxYawRateErrorRadS']),
  };
}

function parseVehicle(value: unknown, path: string): QuadParams {
  const vehicle = object(value, path);
  return {
    ...numbers(vehicle, path, ['massKg', 'armM', 'maxThrustN', 'motorTimeConstantS', 'yawTorquePerThrustM', 'dragKgS']),
    inertiaKgM2: numbers(vehicle.inertiaKgM2, `${path}.inertiaKgM2`, XYZ),
  };
}

function parseFlight(value: unknown, path: string): QuadFlightParams {
  const flight = object(value, path);
  return {
    ...numbers(flight, path, ['angleKp', 'tiltRateLimitRadS', 'dCutoffHz']),
    rollRate: numbers(flight.rollRate, `${path}.rollRate`, PID_KEYS),
    pitchRate: numbers(flight.pitchRate, `${path}.pitchRate`, PID_KEYS),
    yawRate: numbers(flight.yawRate, `${path}.yawRate`, PID_KEYS),
    attitude: numbers(flight.attitude, `${path}.attitude`, ESTIMATOR_KEYS),
  };
}

function parseEvent(value: unknown, path: string): QuadEvent {
  const event = object(value, path);
  switch (event.kind) {
    case 'params':
      return { kind: 'params', flight: parseFlight(event.flight, `${path}.flight`) };
    case 'imu':
      return { kind: 'imu', params: parseImuParams(event.params, `${path}.params`) };
    case 'setpoint':
      return { kind: 'setpoint', target: numbers(event.target, `${path}.target`, TARGET_KEYS) };
    case 'kick':
      return { kind: 'kick', deltaBodyRateRadS: numbers(event.deltaBodyRateRadS, `${path}.deltaBodyRateRadS`, XYZ) };
    default:
      throw new Error(`${path}.kind must be "params", "imu", "setpoint" or "kick", got ${describe(event.kind)}`);
  }
}

function parseSample(value: unknown, path: string): QuadSample {
  const sample = object(value, path);
  if (typeof sample.held !== 'boolean') throw new Error(`${path}.held must be true or false, got ${describe(sample.held)}`);
  return {
    tS: finite(sample.tS, `${path}.tS`),
    held: sample.held,
    positionM: numbers(sample.positionM, `${path}.positionM`, XYZ),
    velocityMS: numbers(sample.velocityMS, `${path}.velocityMS`, XYZ),
    attitude: numbers(sample.attitude, `${path}.attitude`, WXYZ),
    bodyRateRadS: numbers(sample.bodyRateRadS, `${path}.bodyRateRadS`, XYZ),
    thrustN: numbers(sample.thrustN, `${path}.thrustN`, MOTORS),
    target: numbers(sample.target, `${path}.target`, TARGET_KEYS),
    imu: parseReading(sample.imu, `${path}.imu`),
    output: parseOutput(sample.output, `${path}.output`),
  };
}

function parseOutput(value: unknown, path: string): QuadOutput {
  const output = object(value, path);
  return {
    ...numbers(output, path, MOTORS),
    rateSetpointRadS: numbers(output.rateSetpointRadS, `${path}.rateSetpointRadS`, XYZ),
    rollRatePid: numbers(output.rollRatePid, `${path}.rollRatePid`, PID_TERMS),
    pitchRatePid: numbers(output.pitchRatePid, `${path}.pitchRatePid`, PID_TERMS),
    yawRatePid: numbers(output.yawRatePid, `${path}.yawRatePid`, PID_TERMS),
    flags: parseFlags(output.flags, `${path}.flags`),
    attitude: numbers(output.attitude, `${path}.attitude`, WXYZ),
    gyroBiasRadS: numbers(output.gyroBiasRadS, `${path}.gyroBiasRadS`, XYZ),
  };
}
