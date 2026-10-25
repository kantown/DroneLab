import type { EstimatorParams } from '@dronelab/flight-wasm';
import { createImu, type Imu, type ImuParams } from '@dronelab/sim-sensors';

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
  });
}

export function seededImu(seed: number): Imu {
  try {
    return createImu(seed);
  } catch (e) {
    throw new Error(`scenario.imu.${e instanceof Error ? e.message : String(e)}`, { cause: e });
  }
}

const ESTIMATOR_BOUNDS = ['kp', 'ki', 'biasLimitRadS', 'alignAccelSpreadMS2', 'alignGyroSpreadRadS', 'alignTimeoutS'] as const;

// Stricter than the core, which reads a window of 0 as 1 and a negative tolerance as never still:
// a scenario asking for either is a mistake.
export function checkEstimatorParams(params: EstimatorParams, what: string) {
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
