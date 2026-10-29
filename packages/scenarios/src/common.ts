import { createImu, type Imu, type ImuParams } from '@dronelab/sim-sensors';

import type { ImuEstimatorParams } from './parse';

export function wholeRatio(a: number, b: number, what: string): number {
  const n = Math.round(a / b);
  // Negated so that NaN anywhere (0 * Infinity, Infinity - Infinity) fails; a ratio below 1/2 rounds
  // to 0 and misses the tolerance.
  if (!(a > 0 && b > 0 && Math.abs(n * b - a) <= 1e-9 * a)) {
    throw new Error(`${what} must be a whole number, got ${a / b}`);
  }
  return n;
}

export function frozenImuParams(params: ImuParams): ImuParams {
  return Object.freeze({
    gyroSigmaRadS: params.gyroSigmaRadS,
    accelSigmaMS2: params.accelSigmaMS2,
    gyroBiasRadS: Object.freeze({ ...params.gyroBiasRadS }),
    accelBiasMS2: Object.freeze({ ...params.accelBiasMS2 }),
    frozen: params.frozen,
  });
}

export const seededImu = (seed: number): Imu => seeded('scenario.imu', () => createImu(seed));

// A seed the generator refuses, named by the sensor's path.
export function seeded<T>(what: string, create: () => T): T {
  try {
    return create();
  } catch (e) {
    throw new Error(`${what}.${e instanceof Error ? e.message : String(e)}`, { cause: e });
  }
}

// The core holds params as float32, where a double past ~3.4e38 is already Infinity.
export function checkFinite32(value: number, what: string) {
  if (!Number.isFinite(Math.fround(value))) throw new Error(`${what} must be finite as float32, got ${value}`);
}

export function checkAtLeastZero(value: number, what: string) {
  if (!(value >= 0 && Number.isFinite(Math.fround(value)))) throw new Error(`${what} must be >= 0 and finite as float32, got ${value}`);
}

const ESTIMATOR_BOUNDS = ['kp', 'ki', 'biasLimitRadS', 'alignAccelSpreadMS2', 'alignGyroSpreadRadS', 'alignTimeoutS'] as const;

// Stricter than the core, which reads a window of 0 as 1 and a negative tolerance as never still:
// a scenario asking for either is a mistake.
export function checkEstimatorParams(params: ImuEstimatorParams, what: string) {
  const samples = params.alignSamples;
  if (!(Number.isInteger(samples) && samples >= 1 && samples <= 0xffffffff)) {
    throw new Error(`${what}.alignSamples must be a whole number in [1, ${0xffffffff}], got ${samples}`);
  }
  for (const key of ESTIMATOR_BOUNDS) checkAtLeastZero(params[key], `${what}.${key}`);
}
