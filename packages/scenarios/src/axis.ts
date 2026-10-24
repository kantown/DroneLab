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

export function runAxisScenario(scenario: AxisScenario, core: FlightCore): AxisSample[] {
  const physicsPerControl = wholeRatio(scenario.controlDtS, scenario.physicsDtS, 'controlDtS / physicsDtS');
  const controlSteps = wholeRatio(scenario.durationS, scenario.controlDtS, 'durationS / controlDtS');

  core.setParams(scenario.flight);
  core.reset();

  const target = { rollRad: scenario.targetRollRad };
  let state = scenario.initial;
  const samples: AxisSample[] = [];

  for (let k = 0; k <= controlSteps; k++) {
    const output = core.update(state, target, scenario.controlDtS);
    samples.push({ ...state, tS: k * scenario.controlDtS, targetRollRad: target.rollRad, output });
    if (k === controlSteps) break;

    // Zero-order hold: the motors keep this command until the next controller tick.
    for (let i = 0; i < physicsPerControl; i++) {
      state = stepAxis(state, output, scenario.axis, scenario.physicsDtS);
    }
  }

  return samples;
}

export function evaluateAxisRun(samples: AxisSample[], criteria: AxisCriteria): AxisVerdict {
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
