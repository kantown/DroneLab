import type { AxisState } from '@dronelab/physics';

import { createRng } from './rng';

export interface Vec3 {
  x: number;
  y: number;
  z: number;
}

// White Gaussian noise with one sigma per sensor, the same on its three axes, and a constant bias
// per axis in body FRD.
export interface ImuParams {
  gyroSigmaRadS: number;
  accelSigmaMS2: number;
  gyroBiasRadS: Vec3;
  accelBiasMS2: Vec3;
}

// Body FRD. The accelerometer reads specific force: -g on z when level and at rest.
export interface ImuReading {
  gyroRadS: Vec3;
  accelMS2: Vec3;
}

export interface Imu {
  // Params come with each reading so that they can change mid-run without reseeding.
  read(state: AxisState, params: ImuParams): ImuReading;
}

export const STANDARD_GRAVITY_MS2 = 9.80665;

const ZERO: Vec3 = Object.freeze({ x: 0, y: 0, z: 0 });

export const idealImuParams: ImuParams = Object.freeze({
  gyroSigmaRadS: 0,
  accelSigmaMS2: 0,
  gyroBiasRadS: ZERO,
  accelBiasMS2: ZERO,
});

// The IMU sits at the centre of mass on the v0 fixed pivot (M1 Decisions), which never accelerates,
// so the specific force is (0, 0, -g) in NED rotated into the body by the roll.
export function createImu(seed: number): Imu {
  const rng = createRng(seed);
  // Draws three normals even at sigma 0, so a change of sigma does not shift later readings.
  const sensed = (ideal: Vec3, bias: Vec3, sigma: number): Vec3 => ({
    x: ideal.x + bias.x + sigma * rng.normal(),
    y: ideal.y + bias.y + sigma * rng.normal(),
    z: ideal.z + bias.z + sigma * rng.normal(),
  });

  return {
    read(state, params) {
      // Before any draw, so a rejected reading leaves the stream where it was.
      checkImuParams(params);
      const g = STANDARD_GRAVITY_MS2;
      const gyroRadS = sensed({ x: state.rollRateRadS, y: 0, z: 0 }, params.gyroBiasRadS, params.gyroSigmaRadS);
      const accelMS2 = sensed(
        { x: 0, y: -g * Math.sin(state.rollRad), z: -g * Math.cos(state.rollRad) },
        params.accelBiasMS2,
        params.accelSigmaMS2,
      );
      return { gyroRadS, accelMS2 };
    },
  };
}

// Throws naming the first offending field, prefixed with `what`.
export function checkImuParams(params: ImuParams, what = 'params') {
  const sigmas = [
    ['gyroSigmaRadS', params.gyroSigmaRadS],
    ['accelSigmaMS2', params.accelSigmaMS2],
  ] as const;
  for (const [key, sigma] of sigmas) {
    if (!(Number.isFinite(sigma) && sigma >= 0)) {
      throw new Error(`${what}.${key} must be a finite number >= 0, got ${sigma}`);
    }
  }
  const biases = [
    ['gyroBiasRadS', params.gyroBiasRadS],
    ['accelBiasMS2', params.accelBiasMS2],
  ] as const;
  for (const [key, bias] of biases) {
    for (const axis of ['x', 'y', 'z'] as const) {
      if (!Number.isFinite(bias[axis])) {
        throw new Error(`${what}.${key}.${axis} must be a finite number, got ${bias[axis]}`);
      }
    }
  }
}
