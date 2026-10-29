import { createRng, STANDARD_GRAVITY_MS2, type Vec3 } from '@dronelab/physics';

import { checkBoolean, checkFinite3, checkSigma } from './checks';

export { STANDARD_GRAVITY_MS2, type Vec3 };

// White Gaussian noise with one sigma per sensor, the same on its three axes, and a constant bias
// per axis in body FRD.
export interface ImuParams {
  gyroSigmaRadS: number;
  accelSigmaMS2: number;
  gyroBiasRadS: Vec3;
  accelBiasMS2: Vec3;
  // While on, each reading repeats the one before it (spec §7: "IMU freeze for 50 ms").
  frozen: boolean;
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
}

const ZERO: Vec3 = Object.freeze({ x: 0, y: 0, z: 0 });

export const idealImuParams: ImuParams = Object.freeze({
  gyroSigmaRadS: 0,
  accelSigmaMS2: 0,
  gyroBiasRadS: ZERO,
  accelBiasMS2: ZERO,
  frozen: false,
});

export function createImu(seed: number): Imu {
  const rng = createRng(seed);
  // Draws three normals even at sigma 0, so a change of sigma does not shift later readings.
  const sensed = (ideal: Vec3, bias: Vec3, sigma: number): Vec3 => ({
    x: ideal.x + bias.x + sigma * rng.normal(),
    y: ideal.y + bias.y + sigma * rng.normal(),
    z: ideal.z + bias.z + sigma * rng.normal(),
  });

  // Zero before the first reading, as a frozen part reads before it ever answered.
  let last: ImuReading = { gyroRadS: ZERO, accelMS2: ZERO };

  return {
    sense(input, params) {
      // Before any draw, so a rejected reading leaves the stream where it was.
      checkImuParams(params);
      // Drawn even while frozen, so the readings after a freeze are those of an IMU that never froze.
      const gyroRadS = sensed(input.bodyRateRadS, params.gyroBiasRadS, params.gyroSigmaRadS);
      const accelMS2 = sensed(input.specificForceMS2, params.accelBiasMS2, params.accelSigmaMS2);
      if (!params.frozen) last = { gyroRadS, accelMS2 };
      return last;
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
  frozen: false,
});

// Throws naming the first offending field, prefixed with `what`.
export function checkImuParams(params: ImuParams, what = 'params') {
  checkSigma(params.gyroSigmaRadS, `${what}.gyroSigmaRadS`);
  checkSigma(params.accelSigmaMS2, `${what}.accelSigmaMS2`);
  checkFinite3(params.gyroBiasRadS, `${what}.gyroBiasRadS`);
  checkFinite3(params.accelBiasMS2, `${what}.accelBiasMS2`);
  checkBoolean(params.frozen, `${what}.frozen`);
}
