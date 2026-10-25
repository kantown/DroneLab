import { FLIGHT_FLAG_FAILSAFE, FLIGHT_FLAG_UNALIGNED, type PidOutput, type PidParams, type Quat, type Vec3 } from '@dronelab/flight-wasm';
import type { ImuParams, ImuReading } from '@dronelab/sim-sensors';

import type { ImuEstimatorParams } from './parse';

// The single-axis runs the page recorded before the quad, on the spec §4 v0 pivot: one roll axis on
// a frictionless pivot through the centre of mass. Nothing runs them any more; they are only shown.

export interface AxisState {
  rollRad: number;
  rollRateRadS: number;
}

export interface AxisParams {
  maxThrustN: number;
  armM: number;
  inertiaKgM2: number;
}

// What the single-axis core was given and what it returned, as its recordings hold them.
export interface AxisFlightParams {
  roll: PidParams;
  baseThrottle: number;
  attitude: ImuEstimatorParams;
}

export interface AxisFlightOutput {
  motorLeft: number;
  motorRight: number;
  rollPid: PidOutput;
  flags: number;
  // Identity until aligned.
  attitude: Quat;
  gyroBiasRadS: Vec3;
}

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

// From the core that was given the IMU reading and nothing else.
export interface AxisSample extends AxisSampleBase {
  output: AxisFlightOutput;
}

export interface AxisVerdict {
  passed: boolean;
  failures: string[];
}

// Applied at the start of controller tick `tick`, before the IMU read the state. A disturbance was a
// kick: it changed the roll rate, as a push would, and the gyro saw it.
export type AxisEvent =
  | { kind: 'params'; flight: AxisFlightParams }
  | { kind: 'imu'; params: ImuParams }
  | { kind: 'disturb'; deltaRollRateRadS: number };

export interface AxisEventAt {
  tick: number;
  event: AxisEvent;
}

export function evaluateAxisRun(samples: readonly AxisSampleBase[], criteria: AxisCriteria): AxisVerdict {
  const inUnit = (x: number) => x >= 0 && x <= 1;
  const checks: [string, (s: AxisSampleBase) => boolean][] = [
    ['finite values', (s) => [s.rollRad, s.rollRateRadS, s.output.motorLeft, s.output.motorRight].every(Number.isFinite)],
    ['motors in [0, 1]', (s) => inUnit(s.output.motorLeft) && inUnit(s.output.motorRight)],
    ['no failsafe', (s) => (s.output.flags & FLIGHT_FLAG_FAILSAFE) === 0],
    ['aligned when settled', (s) => s.tS < criteria.settledFromS || (s.output.flags & FLIGHT_FLAG_UNALIGNED) === 0],
    // Wrapped, as the core wrapped its error: a flip settles level at 360 degrees.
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

// The roll the core derived from its attitude estimate, within pi of zero.
export function attitudeRollRad(q: Quat): number {
  return Math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y));
}

// The same angle, within pi of zero.
export function wrapRad(rad: number): number {
  return rad - 2 * Math.PI * Math.round(rad / (2 * Math.PI));
}
