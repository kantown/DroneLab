import type { FlightCore, FlightOutput, FlightParams } from '@dronelab/flight-wasm';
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
  flight: FlightParams;
  imu: AxisImu;
  criteria: AxisCriteria;
}

// The true state at tS, what the IMU read there and what the controller commanded. Until the M2
// estimator the controller gets the true angle but the gyro's rate.
export interface AxisSample extends AxisState {
  tS: number;
  targetRollRad: number;
  imu: ImuReading;
  output: FlightOutput;
}

export interface AxisVerdict {
  passed: boolean;
  failures: string[];
}

// Applied at the start of controller tick `tick`, before the controller reads the state.
export type AxisEvent =
  | { kind: 'params'; flight: FlightParams }
  | { kind: 'imu'; params: ImuParams }
  | { kind: 'disturb'; deltaRollRad: number; deltaRollRateRadS: number };

export interface AxisEventAt {
  tick: number;
  event: AxisEvent;
}

export interface AxisSim {
  // Index of the next controller tick, at t = tick * controlDtS.
  readonly tick: number;
  readonly done: boolean;
  readonly params: FlightParams;
  readonly imuParams: ImuParams;
  readonly samples: readonly AxisSample[];
  // Everything applied so far, scheduled or live, in the order it was applied; replaying it as a
  // schedule reproduces the samples.
  readonly events: readonly AxisEventAt[];
  step(): AxisSample;
  apply(event: AxisEvent): void;
}

// The core's state belongs to the sim from here on: one live sim per core.
export function createAxisSim(scenario: AxisScenario, core: FlightCore, schedule: readonly AxisEventAt[] = []): AxisSim {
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
      state = { rollRad: state.rollRad + event.deltaRollRad, rollRateRadS: state.rollRateRadS + event.deltaRollRateRadS };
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
      const sensors = { rollRad: state.rollRad, rollRateRadS: reading.gyroRadS.x };
      const output = core.update(sensors, target, scenario.controlDtS);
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

export function runAxisScenario(scenario: AxisScenario, core: FlightCore, schedule: readonly AxisEventAt[] = []): AxisSample[] {
  const sim = createAxisSim(scenario, core, schedule);
  while (!sim.done) sim.step();
  return [...sim.samples];
}

export function evaluateAxisRun(samples: readonly AxisSample[], criteria: AxisCriteria): AxisVerdict {
  const inUnit = (x: number) => x >= 0 && x <= 1;
  const checks: [string, (s: AxisSample) => boolean][] = [
    ['finite values', (s) => [s.rollRad, s.rollRateRadS, s.output.motorLeft, s.output.motorRight].every(Number.isFinite)],
    ['motors in [0, 1]', (s) => inUnit(s.output.motorLeft) && inUnit(s.output.motorRight)],
    ['no failsafe', (s) => s.output.flags === 0],
    [
      'settled |roll - target|',
      (s) => s.tS < criteria.settledFromS || Math.abs(s.rollRad - s.targetRollRad) < criteria.maxSettledErrorRad,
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
      return Object.freeze({ kind: 'disturb', deltaRollRad: event.deltaRollRad, deltaRollRateRadS: event.deltaRollRateRadS });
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

function frozenParams(flight: FlightParams): FlightParams {
  return Object.freeze({ roll: Object.freeze({ ...flight.roll }), baseThrottle: flight.baseThrottle });
}

function checkEvent(event: AxisEvent, what: string) {
  if (event.kind === 'params') return checkParams(event.flight, `${what}.flight`);
  if (event.kind === 'imu') return checkImuParams(event.params, `${what}.params`);
  if (event.kind !== 'disturb') throw new Error(`${what}: unknown kind ${String((event as { kind: unknown }).kind)}`);
  if (!Number.isFinite(event.deltaRollRad) || !Number.isFinite(event.deltaRollRateRadS)) {
    throw new Error(`${what}: disturbance must be finite`);
  }
}

// The core holds params as float32, where a double past ~3.4e38 is already Infinity.
function checkParams(flight: FlightParams, what: string) {
  const { kp, ki, kd, iLimit, outLimit } = flight.roll;
  if (![kp, ki, kd, iLimit, outLimit, flight.baseThrottle].every((v) => Number.isFinite(Math.fround(v)))) {
    throw new Error(`${what} must be finite as float32`);
  }
}
