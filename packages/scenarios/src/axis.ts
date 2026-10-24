import type { FlightCore, FlightOutput, FlightParams } from '@dronelab/flight-wasm';
import { stepAxis, type AxisParams, type AxisState } from '@dronelab/physics';

export interface AxisCriteria {
  settledFromS: number;
  maxSettledErrorRad: number;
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
  criteria: AxisCriteria;
}

// State the controller saw at tS and what it commanded.
export interface AxisSample extends AxisState {
  tS: number;
  targetRollRad: number;
  output: FlightOutput;
}

export interface AxisVerdict {
  passed: boolean;
  failures: string[];
}

// Applied at the start of controller tick `tick`, before the controller reads the state.
export type AxisEvent =
  | { kind: 'params'; flight: FlightParams }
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
  schedule.forEach(({ tick, event }, i) => {
    const previous = schedule[i - 1]?.tick ?? 0;
    if (!Number.isInteger(tick) || tick < previous || tick > lastTick) {
      throw new Error(`schedule[${i}].tick must be a whole tick in [${previous}, ${lastTick}], got ${tick}`);
    }
    checkEvent(event, `schedule[${i}]`);
  });

  core.setParams(scenario.flight);
  core.reset();

  const target = { rollRad: scenario.targetRollRad };
  let state = scenario.initial;
  let params = scenario.flight;
  let tick = 0;
  let next = 0;
  const samples: AxisSample[] = [];
  const events: AxisEventAt[] = [];

  const apply = (event: AxisEvent) => {
    if (event.kind === 'params') {
      params = { roll: { ...event.flight.roll }, baseThrottle: event.flight.baseThrottle };
      core.setParams(params);
      events.push({ tick, event: { kind: 'params', flight: params } });
    } else {
      state = { rollRad: state.rollRad + event.deltaRollRad, rollRateRadS: state.rollRateRadS + event.deltaRollRateRadS };
      events.push({ tick, event: { ...event } });
    }
  };
  const applyScheduled = () => {
    for (let due = schedule[next]; due?.tick === tick; due = schedule[++next]) apply(due.event);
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
    samples,
    events,

    step() {
      if (tick > lastTick) throw new Error(`the run ended at tick ${lastTick}`);
      const output = core.update(state, target, scenario.controlDtS);
      const sample = { ...state, tS: tick * scenario.controlDtS, targetRollRad: target.rollRad, output };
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
      apply(event);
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

function checkEvent(event: AxisEvent, what: string) {
  if (event.kind === 'params') return checkParams(event.flight, `${what}.flight`);
  if (event.kind !== 'disturb') throw new Error(`${what}: unknown kind ${String((event as { kind: unknown }).kind)}`);
  if (!Number.isFinite(event.deltaRollRad) || !Number.isFinite(event.deltaRollRateRadS)) {
    throw new Error(`${what}: disturbance must be finite`);
  }
}

function checkParams(flight: FlightParams, what: string) {
  const { kp, ki, kd, iLimit, outLimit } = flight.roll;
  if (![kp, ki, kd, iLimit, outLimit, flight.baseThrottle].every(Number.isFinite)) {
    throw new Error(`${what} must be finite`);
  }
}
