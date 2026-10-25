import type { EstimatorParams } from '@dronelab/flight-wasm';
import type { ImuParams, ImuReading } from '@dronelab/sim-sensors';

// For untrusted input, e.g. JSON.parse of an imported file: each parser returns fresh objects
// holding only the known fields, or throws naming the first offending path.

export type Parse<T> = (value: unknown, path: string) => T;

// Ranges, and a whole window, are left to the checks run once a recording is parsed.
export const ESTIMATOR_KEYS = [
  'kp',
  'ki',
  'biasLimitRadS',
  'alignSamples',
  'alignAccelSpreadMS2',
  'alignGyroSpreadRadS',
  'alignTimeoutS',
] as const satisfies readonly (keyof EstimatorParams)[];

// What the estimator took before M4 gave it the magnetometer and GPS: the IMU's params alone.
export type ImuEstimatorParams = Pick<EstimatorParams, (typeof ESTIMATOR_KEYS)[number]>;

export function parseImu(value: unknown, path: string): { seed: number; params: ImuParams } {
  const imu = object(value, path);
  return { seed: finite(imu.seed, `${path}.seed`), params: parseImuParams(imu.params, `${path}.params`) };
}

export const XYZ = ['x', 'y', 'z'] as const;

export function parseImuParams(value: unknown, path: string): ImuParams {
  const params = object(value, path);
  return {
    ...numbers(params, path, ['gyroSigmaRadS', 'accelSigmaMS2']),
    gyroBiasRadS: numbers(params.gyroBiasRadS, `${path}.gyroBiasRadS`, XYZ),
    accelBiasMS2: numbers(params.accelBiasMS2, `${path}.accelBiasMS2`, XYZ),
  };
}

// Whole, ordered and in range is left to the checks run once a recording is parsed.
export function parseEvents<E>(value: unknown, path: string, parse: Parse<E>): { tick: number; event: E }[] {
  return array(value, path).map((item, i) => {
    const at = `${path}[${i}]`;
    const { tick, event } = object(item, at);
    return { tick: finite(tick, `${at}.tick`), event: parse(event, `${at}.event`) };
  });
}

export function parseReading(value: unknown, path: string): ImuReading {
  const reading = object(value, path);
  return {
    gyroRadS: numbers(reading.gyroRadS, `${path}.gyroRadS`, XYZ),
    accelMS2: numbers(reading.accelMS2, `${path}.accelMS2`, XYZ),
  };
}

export function parseFlags(value: unknown, path: string): number {
  if (typeof value !== 'number' || !Number.isInteger(value) || value < 0 || value > 0xffffffff) {
    throw new Error(`${path} must be a whole number in [0, ${0xffffffff}], got ${describe(value)}`);
  }
  return value;
}

export function object(value: unknown, path: string): Record<string, unknown> {
  if (typeof value !== 'object' || value === null || Array.isArray(value)) {
    throw new Error(`${path} must be an object, got ${describe(value)}`);
  }
  return value as Record<string, unknown>;
}

export function array(value: unknown, path: string): unknown[] {
  if (!Array.isArray(value)) throw new Error(`${path} must be an array, got ${describe(value)}`);
  return value;
}

export function finite(value: unknown, path: string): number {
  if (typeof value !== 'number' || !Number.isFinite(value)) {
    throw new Error(`${path} must be a finite number, got ${describe(value)}`);
  }
  return value;
}

export function numbers<K extends string>(value: unknown, path: string, keys: readonly K[]): Record<K, number> {
  const fields = object(value, path);
  return Object.fromEntries(keys.map((key) => [key, finite(fields[key], `${path}.${key}`)])) as Record<K, number>;
}

export function describe(value: unknown): string {
  if (value === undefined) return 'nothing';
  if (Array.isArray(value)) return 'an array';
  if (typeof value === 'object' && value !== null) return 'an object';
  if (typeof value === 'string') return JSON.stringify(value.length > 40 ? `${value.slice(0, 40)}…` : value);
  return String(value);
}
