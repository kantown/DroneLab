import {
  FLIGHT_MODE_ALTITUDE,
  FLIGHT_MODE_ANGLE,
  FLIGHT_MODE_MISSION,
  FLIGHT_MODE_POSITION,
  type EstimatorParams,
  type FlightMode,
} from '@dronelab/flight-wasm';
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

export function parseSensor<P>(value: unknown, path: string, parseParams: Parse<P>): { seed: number; params: P } {
  const sensor = object(value, path);
  return { seed: finite(sensor.seed, `${path}.seed`), params: parseParams(sensor.params, `${path}.params`) };
}

// `frozen` came with M8. The quad format requires it from version 3; the axis format and older quad
// files read without it as false.
export type FrozenField = 'required' | 'optional';

export const parseImu = (value: unknown, path: string, frozen: FrozenField = 'optional') =>
  parseSensor(value, path, (params, at) => parseImuParams(params, at, frozen));

export const XYZ = ['x', 'y', 'z'] as const;

export function parseImuParams(value: unknown, path: string, frozen: FrozenField = 'optional'): ImuParams {
  const params = object(value, path);
  return {
    ...numbers(params, path, ['gyroSigmaRadS', 'accelSigmaMS2']),
    gyroBiasRadS: numbers(params.gyroBiasRadS, `${path}.gyroBiasRadS`, XYZ),
    accelBiasMS2: numbers(params.accelBiasMS2, `${path}.accelBiasMS2`, XYZ),
    frozen: frozen === 'optional' && params.frozen === undefined ? false : parseBoolean(params.frozen, `${path}.frozen`),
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

const MODES: readonly unknown[] = [FLIGHT_MODE_ANGLE, FLIGHT_MODE_ALTITUDE, FLIGHT_MODE_POSITION, FLIGHT_MODE_MISSION];

export function parseMode(value: unknown, path: string): FlightMode {
  if (!MODES.includes(value)) {
    throw new Error(
      `${path} must be ${FLIGHT_MODE_ANGLE} (ANGLE), ${FLIGHT_MODE_ALTITUDE} (ALTITUDE), ${FLIGHT_MODE_POSITION} (POSITION) or ${FLIGHT_MODE_MISSION} (MISSION), got ${describe(value)}`,
    );
  }
  return value as FlightMode;
}

export function parseBoolean(value: unknown, path: string): boolean {
  if (typeof value !== 'boolean') throw new Error(`${path} must be true or false, got ${describe(value)}`);
  return value;
}

export function parseUint32(value: unknown, path: string): number {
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
