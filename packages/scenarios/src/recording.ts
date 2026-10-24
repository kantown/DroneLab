import type { FlightCore, FlightParams } from '@dronelab/flight-wasm';

import { createAxisSim, type AxisEvent, type AxisEventAt, type AxisSample, type AxisScenario } from './axis';

export const AXIS_RECORDING_FORMAT = 'dronelab.axis-run';
export const AXIS_RECORDING_VERSION = 1;

// What a run was given (scenario, events) and what it produced (samples), so a replay can be checked.
export interface AxisRecording {
  format: typeof AXIS_RECORDING_FORMAT;
  version: typeof AXIS_RECORDING_VERSION;
  scenario: AxisScenario;
  events: AxisEventAt[];
  samples: AxisSample[];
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
  return parseAxisRecording({
    format: AXIS_RECORDING_FORMAT,
    version: AXIS_RECORDING_VERSION,
    scenario,
    events: run.events,
    samples: run.samples,
  });
}

// For untrusted input, e.g. JSON.parse of an imported file. Returns fresh objects holding only the
// known fields, or throws naming the first offending path.
export function parseAxisRecording(json: unknown): AxisRecording {
  const recording = object(json, 'recording');
  if (recording.format !== AXIS_RECORDING_FORMAT) {
    throw new Error(`format must be "${AXIS_RECORDING_FORMAT}", got ${describe(recording.format)}`);
  }
  if (recording.version !== AXIS_RECORDING_VERSION) {
    throw new Error(`version must be ${AXIS_RECORDING_VERSION}, got ${describe(recording.version)}`);
  }
  const scenario = parseScenario(recording.scenario, 'scenario');
  const events = parseEvents(recording.events, 'events', lastTickOf(scenario));
  checkReplays(scenario, events);
  return {
    format: AXIS_RECORDING_FORMAT,
    version: AXIS_RECORDING_VERSION,
    scenario,
    events,
    samples: array(recording.samples, 'samples').map((sample, i) => parseSample(sample, `samples[${i}]`)),
  };
}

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
  ['output.motorLeft', (s) => s.output.motorLeft],
  ['output.motorRight', (s) => s.output.motorRight],
  ['output.rollPid.p', (s) => s.output.rollPid.p],
  ['output.rollPid.i', (s) => s.output.rollPid.i],
  ['output.rollPid.d', (s) => s.output.rollPid.d],
  ['output.rollPid.out', (s) => s.output.rollPid.out],
  ['output.flags', (s) => s.output.flags],
];

// Never stepped: it only lets the parser run the sim's own checks without a real core.
const INERT_CORE: FlightCore = {
  setParams() {},
  reset() {},
  update() {
    throw new Error('the inert core is never stepped');
  },
  layout: () => [],
};

// A file of a few hundred bytes can ask for any amount of work, and the app steps a run
// synchronously and keeps every sample. 300000 controller steps is 10 min at the built-in 500 Hz
// (77 MB of JSON); 100 physics steps per tick is 25 times the built-in 4 and keeps the worst case,
// 3e7 physics steps, around a second.
const MAX_TICKS = 300_000;
const MAX_PHYSICS_STEPS_PER_TICK = 100;

// A scenario the sim would reject (step ratios that are not whole) fails the parse, so a recording
// that parses also starts.
function lastTickOf(scenario: AxisScenario): number {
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
  return lastTick;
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

function parseScenario(value: unknown, path: string): AxisScenario {
  const scenario = object(value, path);
  if (typeof scenario.name !== 'string') throw new Error(`${path}.name must be a string, got ${describe(scenario.name)}`);
  return {
    name: scenario.name,
    ...numbers(scenario, path, ['durationS', 'physicsDtS', 'controlDtS', 'targetRollRad']),
    initial: numbers(scenario.initial, `${path}.initial`, ['rollRad', 'rollRateRadS']),
    axis: numbers(scenario.axis, `${path}.axis`, ['maxThrustN', 'armM', 'inertiaKgM2']),
    flight: parseFlight(scenario.flight, `${path}.flight`),
    criteria: numbers(scenario.criteria, `${path}.criteria`, ['settledFromS', 'maxSettledErrorRad']),
  };
}

function parseFlight(value: unknown, path: string): FlightParams {
  const flight = object(value, path);
  return {
    roll: numbers(flight.roll, `${path}.roll`, ['kp', 'ki', 'kd', 'iLimit', 'outLimit']),
    baseThrottle: finite(flight.baseThrottle, `${path}.baseThrottle`),
  };
}

function parseEvents(value: unknown, path: string, lastTick: number): AxisEventAt[] {
  let previous = 0;
  return array(value, path).map((item, i) => {
    const at = `${path}[${i}]`;
    const { tick, event } = object(item, at);
    if (typeof tick !== 'number' || !Number.isInteger(tick) || tick < previous || tick > lastTick) {
      throw new Error(`${at}.tick must be a whole tick in [${previous}, ${lastTick}], got ${describe(tick)}`);
    }
    previous = tick;
    return { tick, event: parseEvent(event, `${at}.event`) };
  });
}

function parseEvent(value: unknown, path: string): AxisEvent {
  const event = object(value, path);
  switch (event.kind) {
    case 'params':
      return { kind: 'params', flight: parseFlight(event.flight, `${path}.flight`) };
    case 'disturb':
      return { kind: 'disturb', ...numbers(event, path, ['deltaRollRad', 'deltaRollRateRadS']) };
    default:
      throw new Error(`${path}.kind must be "params" or "disturb", got ${describe(event.kind)}`);
  }
}

function parseSample(value: unknown, path: string): AxisSample {
  const sample = object(value, path);
  const state = numbers(sample, path, ['tS', 'rollRad', 'rollRateRadS', 'targetRollRad']);
  const output = object(sample.output, `${path}.output`);
  const flags = output.flags;
  if (typeof flags !== 'number' || !Number.isInteger(flags) || flags < 0 || flags > 0xffffffff) {
    throw new Error(`${path}.output.flags must be a whole number in [0, ${0xffffffff}], got ${describe(flags)}`);
  }
  return {
    ...state,
    output: {
      ...numbers(output, `${path}.output`, ['motorLeft', 'motorRight']),
      rollPid: numbers(output.rollPid, `${path}.output.rollPid`, ['p', 'i', 'd', 'out']),
      flags,
    },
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
