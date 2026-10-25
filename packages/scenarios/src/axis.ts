import {
  FLIGHT_FLAG_FAILSAFE,
  FLIGHT_FLAG_UNALIGNED,
  type EstimatorParams,
  type AxisFlightCore,
  type AxisFlightOutput,
  type AxisFlightParams,
  type Quat,
} from '@dronelab/flight-wasm';
import { stepAxis, type AxisParams, type AxisState } from '@dronelab/physics';
import { checkImuParams, createImu, type Imu, type ImuParams, type ImuReading } from '@dronelab/sim-sensors';

export interface AxisCriteria {
  settledFromS: number;
  maxSettledErrorRad: number;
}

export interface AxisImu {
  seed: number;
  params: ImuParams;
}

export interface AxisScenario {
  name: string;
  durationS: number;
  physicsDtS: number;
  controlDtS: number;
  initial: AxisState;
  targetRollRad: number;
  axis: AxisParams;
  flight: AxisFlightParams;
  imu: AxisImu;
  criteria: AxisCriteria;
}

// A sample as every recording version holds it: the true state at tS, what the IMU read there and
// what the controller commanded. Versions 1 and 2 predate the estimator and its output.
export interface AxisSampleBase extends AxisState {
  tS: number;
  targetRollRad: number;
  imu: ImuReading;
  output: Omit<AxisFlightOutput, 'attitude' | 'gyroBiasRadS'>;
}

// From this core, whose controller is given the IMU reading and nothing else.
export interface AxisSample extends AxisSampleBase {
  output: AxisFlightOutput;
}

export interface AxisVerdict {
  passed: boolean;
  failures: string[];
}

// Applied at the start of controller tick `tick`, before the IMU reads the state. A disturbance is a
// kick: it changes the roll rate, as a push would, and the gyro sees it.
export type AxisEvent =
  | { kind: 'params'; flight: AxisFlightParams }
  | { kind: 'imu'; params: ImuParams }
  | { kind: 'disturb'; deltaRollRateRadS: number };

export interface AxisEventAt {
  tick: number;
  event: AxisEvent;
}

export interface AxisSim {
  // Index of the next controller tick, at t = tick * controlDtS.
  readonly tick: number;
  readonly done: boolean;
  readonly params: AxisFlightParams;
  readonly imuParams: ImuParams;
  readonly samples: readonly AxisSample[];
  // Everything applied so far, scheduled or live, in the order it was applied; replaying it as a
  // schedule reproduces the samples.
  readonly events: readonly AxisEventAt[];
  step(): AxisSample;
  apply(event: AxisEvent): void;
}

// The core's state belongs to the sim from here on: one live sim per core.
export function createAxisSim(scenario: AxisScenario, core: AxisFlightCore, schedule: readonly AxisEventAt[] = []): AxisSim {
  const physicsPerControl = wholeRatio(scenario.controlDtS, scenario.physicsDtS, 'controlDtS / physicsDtS');
  const lastTick = wholeRatio(scenario.durationS, scenario.controlDtS, 'durationS / controlDtS');
  checkParams(scenario.flight, 'scenario.flight');
  checkImuParams(scenario.imu.params, 'scenario.imu.params');
  const imu = seededImu(scenario.imu.seed);
  // Copied (and frozen) once checked, so the caller cannot slip an unchecked event in later.
  const plan = schedule.map(({ tick, event }, i) => {
    const previous = schedule[i - 1]?.tick ?? 0;
    if (!Number.isInteger(tick) || tick < previous || tick > lastTick) {
      throw new Error(`schedule[${i}].tick must be a whole tick in [${previous}, ${lastTick}], got ${tick}`);
    }
    checkEvent(event, `schedule[${i}]`);
    return { tick, event: frozenCopy(event) };
  });

  let params = frozenParams(scenario.flight);
  let imuParams = frozenImuParams(scenario.imu.params);
  core.setParams(params);
  core.reset();

  const target = { rollRad: scenario.targetRollRad };
  let state = scenario.initial;
  let tick = 0;
  let next = 0;
  const samples: AxisSample[] = [];
  const events: AxisEventAt[] = [];

  // Takes a frozen copy: params and the log are handed out as-is, and editing them in place would
  // rewrite history the core never ran.
  const apply = (event: AxisEvent) => {
    if (event.kind === 'params') {
      params = event.flight;
      core.setParams(params);
    } else if (event.kind === 'imu') {
      imuParams = event.params;
    } else {
      state = { rollRad: state.rollRad, rollRateRadS: state.rollRateRadS + event.deltaRollRateRadS };
    }
    events.push(Object.freeze({ tick, event }));
  };
  const applyScheduled = () => {
    for (let due = plan[next]; due?.tick === tick; due = plan[++next]) apply(due.event);
  };
  applyScheduled();

  return {
    get tick() {
      return tick;
    },
    get done() {
      return tick > lastTick;
    },
    get params() {
      return params;
    },
    get imuParams() {
      return imuParams;
    },
    samples,
    events,

    step() {
      if (tick > lastTick) throw new Error(`the run ended at tick ${lastTick}`);
      const reading = imu.read(state, imuParams);
      const output = core.update(reading, target, scenario.controlDtS);
      const sample = { ...state, tS: tick * scenario.controlDtS, targetRollRad: target.rollRad, imu: reading, output };
      samples.push(sample);

      if (tick < lastTick) {
        // Zero-order hold: the motors keep this command until the next controller tick.
        for (let i = 0; i < physicsPerControl; i++) {
          state = stepAxis(state, output, scenario.axis, scenario.physicsDtS);
        }
      }
      tick++;
      applyScheduled();
      return sample;
    },

    apply(event) {
      if (tick > lastTick) throw new Error(`the run ended at tick ${lastTick}`);
      checkEvent(event, 'event');
      apply(frozenCopy(event));
    },
  };
}

export function runAxisScenario(scenario: AxisScenario, core: AxisFlightCore, schedule: readonly AxisEventAt[] = []): AxisSample[] {
  const sim = createAxisSim(scenario, core, schedule);
  while (!sim.done) sim.step();
  return [...sim.samples];
}

export function evaluateAxisRun(samples: readonly AxisSampleBase[], criteria: AxisCriteria): AxisVerdict {
  const inUnit = (x: number) => x >= 0 && x <= 1;
  const checks: [string, (s: AxisSampleBase) => boolean][] = [
    ['finite values', (s) => [s.rollRad, s.rollRateRadS, s.output.motorLeft, s.output.motorRight].every(Number.isFinite)],
    ['motors in [0, 1]', (s) => inUnit(s.output.motorLeft) && inUnit(s.output.motorRight)],
    ['no failsafe', (s) => (s.output.flags & FLIGHT_FLAG_FAILSAFE) === 0],
    ['aligned when settled', (s) => s.tS < criteria.settledFromS || (s.output.flags & FLIGHT_FLAG_UNALIGNED) === 0],
    // Wrapped, as the core wraps its error: a flip settles level at 360 degrees.
    [
      'settled |roll - target|',
      (s) => s.tS < criteria.settledFromS || Math.abs(wrapRad(s.rollRad - s.targetRollRad)) < criteria.maxSettledErrorRad,
    ],
  ];

  const failures = checks.flatMap(([name, ok]) => {
    const bad = samples.find((s) => !ok(s));
    return bad ? [`${name} violated at t=${bad.tS.toFixed(3)} s`] : [];
  });
  if (!samples.some((s) => s.tS >= criteria.settledFromS)) {
    failures.push(`no samples at or after t=${criteria.settledFromS} s`);
  }

  return { passed: failures.length === 0, failures };
}

// The roll the core derives from its attitude estimate, within pi of zero.
export function attitudeRollRad(q: Quat): number {
  return Math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
}

// The same angle, within pi of zero.
export function wrapRad(rad: number): number {
  return rad - 2 * Math.PI * Math.round(rad / (2 * Math.PI));
}

function wholeRatio(a: number, b: number, what: string): number {
  const n = Math.round(a / b);
  // Negated so that NaN anywhere (0 * Infinity, Infinity - Infinity) fails; a ratio below 1/2 rounds
  // to 0 and misses the tolerance.
  if (!(a > 0 && b > 0 && Math.abs(n * b - a) <= 1e-9 * a)) {
    throw new Error(`${what} must be a whole number, got ${a / b}`);
  }
  return n;
}

function frozenCopy(event: AxisEvent): AxisEvent {
  switch (event.kind) {
    case 'params':
      return Object.freeze({ kind: 'params', flight: frozenParams(event.flight) });
    case 'imu':
      return Object.freeze({ kind: 'imu', params: frozenImuParams(event.params) });
    case 'disturb':
      return Object.freeze({ kind: 'disturb', deltaRollRateRadS: event.deltaRollRateRadS });
  }
}

function frozenImuParams(params: ImuParams): ImuParams {
  return Object.freeze({
    gyroSigmaRadS: params.gyroSigmaRadS,
    accelSigmaMS2: params.accelSigmaMS2,
    gyroBiasRadS: Object.freeze({ ...params.gyroBiasRadS }),
    accelBiasMS2: Object.freeze({ ...params.accelBiasMS2 }),
  });
}

function seededImu(seed: number): Imu {
  try {
    return createImu(seed);
  } catch (e) {
    throw new Error(`scenario.imu.${e instanceof Error ? e.message : String(e)}`, { cause: e });
  }
}

function frozenParams(flight: AxisFlightParams): AxisFlightParams {
  return Object.freeze({
    roll: Object.freeze({ ...flight.roll }),
    baseThrottle: flight.baseThrottle,
    attitude: Object.freeze({ ...flight.attitude }),
  });
}

function checkEvent(event: AxisEvent, what: string) {
  if (event.kind === 'params') return checkParams(event.flight, `${what}.flight`);
  if (event.kind === 'imu') return checkImuParams(event.params, `${what}.params`);
  if (event.kind !== 'disturb') throw new Error(`${what}: unknown kind ${String((event as { kind: unknown }).kind)}`);
  if (!Number.isFinite(event.deltaRollRateRadS)) {
    throw new Error(`${what}: disturbance must be finite`);
  }
}

// The core holds params as float32, where a double past ~3.4e38 is already Infinity.
function checkParams(flight: AxisFlightParams, what: string) {
  const { kp, ki, kd, iLimit, outLimit } = flight.roll;
  if (![kp, ki, kd, iLimit, outLimit, flight.baseThrottle].every((v) => Number.isFinite(Math.fround(v)))) {
    throw new Error(`${what} must be finite as float32`);
  }
  checkEstimatorParams(flight.attitude, `${what}.attitude`);
}

const ESTIMATOR_BOUNDS = ['kp', 'ki', 'biasLimitRadS', 'alignAccelSpreadMS2', 'alignGyroSpreadRadS', 'alignTimeoutS'] as const;

// Stricter than the core, which reads a window of 0 as 1 and a negative tolerance as never still:
// a scenario asking for either is a mistake.
function checkEstimatorParams(params: EstimatorParams, what: string) {
  const samples = params.alignSamples;
  if (!(Number.isInteger(samples) && samples >= 1 && samples <= 0xffffffff)) {
    throw new Error(`${what}.alignSamples must be a whole number in [1, ${0xffffffff}], got ${samples}`);
  }
  for (const key of ESTIMATOR_BOUNDS) {
    if (!(params[key] >= 0 && Number.isFinite(Math.fround(params[key])))) {
      throw new Error(`${what}.${key} must be >= 0 and finite as float32, got ${params[key]}`);
    }
  }
}
