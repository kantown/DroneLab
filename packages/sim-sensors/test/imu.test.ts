import type { AxisState } from '@dronelab/physics';
import { describe, expect, it } from 'vitest';

import {
  checkImuParams,
  createImu,
  createRng,
  idealImuParams,
  mpu6050ImuParams,
  STANDARD_GRAVITY_MS2,
  type ImuInput,
  type ImuParams,
  type ImuReading,
} from '../src/index';

const G = 9.80665;
const DEG = Math.PI / 180;
const state: AxisState = { rollRad: 0.3, rollRateRadS: -0.7 };

const noisy: ImuParams = {
  gyroSigmaRadS: 0.02,
  accelSigmaMS2: 0.3,
  gyroBiasRadS: { x: 0.035, y: -0.01, z: 0.02 },
  accelBiasMS2: { x: -0.2, y: 0.15, z: 0.4 },
};

const reads = (seed: number, paramsAt: (i: number) => ImuParams, n: number) => {
  const imu = createImu(seed);
  return Array.from({ length: n }, (_, i) => imu.read(state, paramsAt(i)));
};

// The six channels of a reading in draw order.
const channels = (r: ImuReading) => [r.gyroRadS.x, r.gyroRadS.y, r.gyroRadS.z, r.accelMS2.x, r.accelMS2.y, r.accelMS2.z];

describe('createImu', () => {
  it.each([
    [0, { x: 0, y: 0, z: -G }],
    [90, { x: 0, y: -G, z: 0 }],
    [-90, { x: 0, y: G, z: 0 }],
    [180, { x: 0, y: 0, z: G }],
  ])('reads the ideal gyro and gravity at %s deg', (deg, accel) => {
    const reading = createImu(1).read({ rollRad: deg * DEG, rollRateRadS: 0.7 }, idealImuParams);
    expect(reading.gyroRadS).toEqual({ x: 0.7, y: 0, z: 0 });
    expect(reading.accelMS2.x).toBeCloseTo(accel.x, 12);
    expect(reading.accelMS2.y).toBeCloseTo(accel.y, 12);
    expect(reading.accelMS2.z).toBeCloseTo(accel.z, 12);
  });

  it.each([
    ['gyroBiasRadS', 'x'],
    ['gyroBiasRadS', 'y'],
    ['gyroBiasRadS', 'z'],
    ['accelBiasMS2', 'x'],
    ['accelBiasMS2', 'y'],
    ['accelBiasMS2', 'z'],
  ] as const)('adds %s.%s exactly to its own axis', (bias, axis) => {
    const params = { ...idealImuParams, [bias]: { ...idealImuParams[bias], [axis]: 0.123 } };
    const ideal = createImu(1).read(state, idealImuParams);
    const sensor = bias === 'gyroBiasRadS' ? 'gyroRadS' : 'accelMS2';
    expect(createImu(2).read(state, params)).toEqual({
      ...ideal,
      [sensor]: { ...ideal[sensor], [axis]: ideal[sensor][axis] + 0.123 },
    });
  });

  it('adds noise with the mean and sigma of its params, independent on each axis', () => {
    const n = 100_000;
    const ideal = [state.rollRateRadS, 0, 0, 0, -G * Math.sin(state.rollRad), -G * Math.cos(state.rollRad)];
    const bias = [noisy.gyroBiasRadS, noisy.accelBiasMS2].flatMap((b) => [b.x, b.y, b.z]);
    const sigma = [0, 1, 2, 3, 4, 5].map((k) => (k < 3 ? noisy.gyroSigmaRadS : noisy.accelSigmaMS2));
    const noise = reads(3, () => noisy, n).map((r) => channels(r).map((v, k) => v - ideal[k]! - bias[k]!));

    const mean = sigma.map((_, k) => noise.reduce((sum, e) => sum + e[k]!, 0) / n);
    const covariance = (k: number, j: number) =>
      noise.reduce((sum, e) => sum + (e[k]! - mean[k]!) * (e[j]! - mean[j]!), 0) / (n - 1);
    const sd = sigma.map((_, k) => Math.sqrt(covariance(k, k)));
    // About 5 standard errors each: sigma/sqrt(n) for a mean, 1/sqrt(2n) for sigma relative to
    // itself and 1/sqrt(n) for a correlation.
    for (let k = 0; k < 6; k++) {
      expect(Math.abs(mean[k]!)).toBeLessThan((5 * sigma[k]!) / Math.sqrt(n));
      expect(Math.abs(sd[k]! / sigma[k]! - 1)).toBeLessThan(5 / Math.sqrt(2 * n));
      for (let j = 0; j < k; j++) {
        expect(Math.abs(covariance(k, j) / (sd[k]! * sd[j]!))).toBeLessThan(5 / Math.sqrt(n));
      }
    }
  });

  it('draws six normals of its seed per reading: gyro x, y, z, then accel x, y, z', () => {
    const unit: ImuParams = { ...idealImuParams, gyroSigmaRadS: 1, accelSigmaMS2: 1 };
    const level: AxisState = { rollRad: 0, rollRateRadS: 0 };
    const imu = createImu(5);
    const rng = createRng(5);
    for (let i = 0; i < 3; i++) {
      const z = Array.from({ length: 6 }, () => rng.normal());
      expect(imu.read(level, unit)).toEqual({
        gyroRadS: { x: z[0], y: z[1], z: z[2] },
        accelMS2: { x: z[3], y: z[4], z: -G + z[5]! },
      });
    }
  });

  it('gives the same readings for the same seed and different ones for another', () => {
    const paramsAt = (i: number) => ({ ...noisy, gyroSigmaRadS: 0.01 * (i % 3) });
    expect(reads(7, paramsAt, 50)).toEqual(reads(7, paramsAt, 50));
    const [a, b] = [7, 8].map((seed) => reads(seed, () => noisy, 50).flatMap(channels));
    expect(a!.some((v, i) => v === b![i])).toBe(false);
  });

  it('draws at sigma 0 too, so noise turned on mid-run matches a run noisy throughout', () => {
    const switchedOn = reads(9, (i) => (i < 10 ? idealImuParams : noisy), 20);
    expect(switchedOn.slice(10)).toEqual(reads(9, () => noisy, 20).slice(10));
  });

  it('keeps the accelerometer stream when only the gyro sigma changes', () => {
    const calm = reads(11, () => noisy, 20);
    const shaky = reads(11, () => ({ ...noisy, gyroSigmaRadS: 5 * noisy.gyroSigmaRadS }), 20);
    shaky.forEach((r, i) => {
      expect(r.accelMS2).toEqual(calm[i]!.accelMS2);
      expect(r.gyroRadS.x - state.rollRateRadS - noisy.gyroBiasRadS.x).toBeCloseTo(
        5 * (calm[i]!.gyroRadS.x - state.rollRateRadS - noisy.gyroBiasRadS.x),
        12,
      );
    });
  });

  it('rejects bad params before drawing, so the stream does not move', () => {
    const imu = createImu(13);
    expect(() => imu.read(state, { ...noisy, accelSigmaMS2: -1 })).toThrow(
      new Error('params.accelSigmaMS2 must be >= 0 and finite as float32, got -1'),
    );
    expect(imu.read(state, noisy)).toEqual(createImu(13).read(state, noisy));
  });

  it('rejects a seed createRng would', () => {
    expect(() => createImu(2 ** 32)).toThrow(/^seed must be a whole number/);
  });
});

describe('sense', () => {
  const motion: ImuInput = {
    bodyRateRadS: { x: 0.4, y: -1.1, z: 2.5 },
    specificForceMS2: { x: 1.5, y: -0.8, z: -9.1 },
  };

  it('reads the body rates and the specific force on all three axes', () => {
    expect(createImu(1).sense(motion, idealImuParams)).toEqual({
      gyroRadS: motion.bodyRateRadS,
      accelMS2: motion.specificForceMS2,
    });
  });

  it.each([
    ['gyroBiasRadS', 'x'],
    ['gyroBiasRadS', 'y'],
    ['gyroBiasRadS', 'z'],
    ['accelBiasMS2', 'x'],
    ['accelBiasMS2', 'y'],
    ['accelBiasMS2', 'z'],
  ] as const)('adds %s.%s exactly to its own axis', (bias, axis) => {
    const params = { ...idealImuParams, [bias]: { ...idealImuParams[bias], [axis]: 0.123 } };
    const ideal = createImu(1).sense(motion, idealImuParams);
    const sensor = bias === 'gyroBiasRadS' ? 'gyroRadS' : 'accelMS2';
    expect(createImu(2).sense(motion, params)).toEqual({
      ...ideal,
      [sensor]: { ...ideal[sensor], [axis]: ideal[sensor][axis] + 0.123 },
    });
  });

  it('adds the normals of its seed times each sigma: gyro x, y, z, then accel x, y, z', () => {
    const params: ImuParams = { ...idealImuParams, gyroSigmaRadS: 0.5, accelSigmaMS2: 2 };
    const imu = createImu(5);
    const rng = createRng(5);
    const { bodyRateRadS: w, specificForceMS2: f } = motion;
    for (let i = 0; i < 3; i++) {
      const z = Array.from({ length: 6 }, () => rng.normal());
      expect(imu.sense(motion, params)).toEqual({
        gyroRadS: { x: w.x + 0.5 * z[0]!, y: w.y + 0.5 * z[1]!, z: w.z + 0.5 * z[2]! },
        accelMS2: { x: f.x + 2 * z[3]!, y: f.y + 2 * z[4]!, z: f.z + 2 * z[5]! },
      });
    }
  });

  it('is what the single-axis read gives for the pivot, on the same stream', () => {
    const pivot = (s: AxisState): ImuInput => ({
      bodyRateRadS: { x: s.rollRateRadS, y: 0, z: 0 },
      specificForceMS2: { x: 0, y: -G * Math.sin(s.rollRad), z: -G * Math.cos(s.rollRad) },
    });
    const axis = createImu(17);
    const general = createImu(17);
    for (let i = 0; i < 20; i++) {
      const s = { rollRad: 0.1 * i, rollRateRadS: 0.3 - 0.05 * i };
      expect(axis.read(s, noisy)).toEqual(general.sense(pivot(s), noisy));
    }
  });

  it('rejects bad params before drawing, so the stream does not move', () => {
    const imu = createImu(13);
    expect(() => imu.sense(motion, { ...noisy, gyroBiasRadS: { ...noisy.gyroBiasRadS, y: NaN } })).toThrow(
      new Error('params.gyroBiasRadS.y must be finite as float32, got NaN'),
    );
    expect(imu.sense(motion, noisy)).toEqual(createImu(13).sense(motion, noisy));
  });
});

describe('idealImuParams', () => {
  it('is zero noise and bias, frozen all the way down', () => {
    expect(idealImuParams).toEqual({
      gyroSigmaRadS: 0,
      accelSigmaMS2: 0,
      gyroBiasRadS: { x: 0, y: 0, z: 0 },
      accelBiasMS2: { x: 0, y: 0, z: 0 },
    });
    expect([idealImuParams, idealImuParams.gyroBiasRadS, idealImuParams.accelBiasMS2].every(Object.isFrozen)).toBe(true);
  });
});

describe('mpu6050ImuParams', () => {
  it('is the datasheet noise per sample at 500 Hz, without bias, frozen', () => {
    expect(mpu6050ImuParams.gyroSigmaRadS * (180 / Math.PI)).toBeCloseTo(0.0791, 4);
    expect(mpu6050ImuParams.accelSigmaMS2 / STANDARD_GRAVITY_MS2).toBeCloseTo(0.00632, 5);
    expect(mpu6050ImuParams).toMatchObject({ gyroBiasRadS: idealImuParams.gyroBiasRadS, accelBiasMS2: idealImuParams.accelBiasMS2 });
    expect(Object.isFrozen(mpu6050ImuParams)).toBe(true);
    expect(() => checkImuParams(mpu6050ImuParams)).not.toThrow();
  });
});

describe('checkImuParams', () => {
  it('accepts zero sigma and negative bias', () => {
    expect(() =>
      checkImuParams({ ...idealImuParams, gyroBiasRadS: { x: -1, y: -2, z: -3 }, accelBiasMS2: { x: -4, y: -5, z: -6 } }),
    ).not.toThrow();
  });

  // 1e39 is finite as a double but Infinity as float32.
  const nonFinite = [Number.NaN, Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY, 1e39, -1e39];

  it.each(
    (['gyroSigmaRadS', 'accelSigmaMS2'] as const).flatMap((key) => [...nonFinite, -0.001].map((value) => [key, value] as const)),
  )('rejects %s = %s', (key, value) => {
    expect(() => checkImuParams({ ...noisy, [key]: value }, 'scenario.imu.params')).toThrow(
      new Error(`scenario.imu.params.${key} must be >= 0 and finite as float32, got ${value}`),
    );
  });

  it.each(
    (['gyroBiasRadS', 'accelBiasMS2'] as const).flatMap((key) =>
      (['x', 'y', 'z'] as const).flatMap((axis) => nonFinite.map((value) => [key, axis, value] as const)),
    ),
  )('rejects %s.%s = %s', (key, axis, value) => {
    expect(() => checkImuParams({ ...noisy, [key]: { ...noisy[key], [axis]: value } }, 'scenario.imu.params')).toThrow(
      new Error(`scenario.imu.params.${key}.${axis} must be finite as float32, got ${value}`),
    );
  });
});
