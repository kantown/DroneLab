import { STANDARD_GRAVITY_MS2, type AxisState, type Vec3 } from '@dronelab/physics';

import { createRng } from './rng';

export { STANDARD_GRAVITY_MS2, type Vec3 };

// White Gaussian noise with one sigma per sensor, the same on its three axes, and a constant bias
// per axis in body FRD.
export interface ImuParams {
  gyroSigmaRadS: number;
  accelSigmaMS2: number;
  gyroBiasRadS: Vec3;
  accelBiasMS2: Vec3;
}

// Body FRD: what the body does where the IMU sits.
export interface ImuInput {
  bodyRateRadS: Vec3;
  specificForceMS2: Vec3;
}

// Body FRD. The accelerometer reads specific force: -g on z when level and at rest.
export interface ImuReading {
  gyroRadS: Vec3;
  accelMS2: Vec3;
}

export interface Imu {
  // Params come with each reading so that they can change mid-run without reseeding.
  sense(input: ImuInput, params: ImuParams): ImuReading;
  // The single-axis pivot through `sense`, on the same stream.
  read(state: AxisState, params: ImuParams): ImuReading;
}

const ZERO: Vec3 = Object.freeze({ x: 0, y: 0, z: 0 });

export const idealImuParams: ImuParams = Object.freeze({
  gyroSigmaRadS: 0,
  accelSigmaMS2: 0,
  gyroBiasRadS: ZERO,
  accelBiasMS2: ZERO,
});

export function createImu(seed: number): Imu {
  const rng = createRng(seed);
  // Draws three normals even at sigma 0, so a change of sigma does not shift later readings.
  const sensed = (ideal: Vec3, bias: Vec3, sigma: number): Vec3 => ({
    x: ideal.x + bias.x + sigma * rng.normal(),
    y: ideal.y + bias.y + sigma * rng.normal(),
    z: ideal.z + bias.z + sigma * rng.normal(),
  });

  const sense = (input: ImuInput, params: ImuParams): ImuReading => {
    // Before any draw, so a rejected reading leaves the stream where it was.
    checkImuParams(params);
    const gyroRadS = sensed(input.bodyRateRadS, params.gyroBiasRadS, params.gyroSigmaRadS);
    const accelMS2 = sensed(input.specificForceMS2, params.accelBiasMS2, params.accelSigmaMS2);
    return { gyroRadS, accelMS2 };
  };

  return {
    sense,
    // The IMU sits at the centre of mass on the v0 fixed pivot (M1 Decisions), which never
    // accelerates, so the specific force is (0, 0, -g) in NED rotated into the body by the roll.
    read(state, params) {
      const g = STANDARD_GRAVITY_MS2;
      return sense(
        {
          bodyRateRadS: { x: state.rollRateRadS, y: 0, z: 0 },
          specificForceMS2: { x: 0, y: -g * Math.sin(state.rollRad), z: -g * Math.cos(state.rollRad) },
        },
        params,
      );
    },
  };
}

// MPU-6000/6050 Product Specification rev 3.4: gyro rate noise 0.005 deg/s/sqrt(Hz), accel noise
// 400 ug/sqrt(Hz), over the 250 Hz bandwidth a 500 Hz controller samples. No bias: that is a fault
// to inject, not part of the part.
export const mpu6050ImuParams: ImuParams = Object.freeze({
  gyroSigmaRadS: 0.005 * Math.sqrt(250) * (Math.PI / 180),
  accelSigmaMS2: 400e-6 * Math.sqrt(250) * STANDARD_GRAVITY_MS2,
  gyroBiasRadS: ZERO,
  accelBiasMS2: ZERO,
});

// Throws naming the first offending field, prefixed with `what`. Bounded to float32 like the gains,
// which also keeps every reading finite, so a run can always be exported.
export function checkImuParams(params: ImuParams, what = 'params') {
  const sigmas = [
    ['gyroSigmaRadS', params.gyroSigmaRadS],
    ['accelSigmaMS2', params.accelSigmaMS2],
  ] as const;
  for (const [key, sigma] of sigmas) {
    if (!(Number.isFinite(Math.fround(sigma)) && sigma >= 0)) {
      throw new Error(`${what}.${key} must be >= 0 and finite as float32, got ${sigma}`);
    }
  }
  const biases = [
    ['gyroBiasRadS', params.gyroBiasRadS],
    ['accelBiasMS2', params.accelBiasMS2],
  ] as const;
  for (const [key, bias] of biases) {
    for (const axis of ['x', 'y', 'z'] as const) {
      if (!Number.isFinite(Math.fround(bias[axis]))) {
        throw new Error(`${what}.${key}.${axis} must be finite as float32, got ${bias[axis]}`);
      }
    }
  }
}
