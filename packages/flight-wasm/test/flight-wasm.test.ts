import { readFile } from 'node:fs/promises';
import { beforeEach, expect, it } from 'vitest';

import {
  createAxisFlightCore,
  FLIGHT_FLAG_FAILSAFE,
  FLIGHT_FLAG_UNALIGNED,
  layoutTable,
  type EstimatorParams,
  type AxisFlightCore,
  type PidParams,
  type SensorFrame,
} from '../src/index';

const wasm = await readFile(new URL('../wasm/flight_core.wasm', import.meta.url));

const G_MS2 = 9.80665;
const noGains: PidParams = { kp: 0, ki: 0, kd: 0, iLimit: 1, outLimit: 1 };
// A one-sample window aligns on the first frame, to its tilt, and the PID runs on that frame.
const quickAlign: EstimatorParams = {
  kp: 1,
  ki: 0,
  biasLimitRadS: 1,
  alignSamples: 1,
  alignAccelSpreadMS2: 0.5,
  alignGyroSpreadRadS: 0.05,
  alignTimeoutS: 1,
};
// What an ideal IMU reads at this roll and roll rate on the fixed pivot.
const imuAt = (rollRad: number, rollRateRadS = 0): SensorFrame => ({
  gyroRadS: { x: rollRateRadS, y: 0, z: 0 },
  accelMS2: { x: 0, y: -G_MS2 * Math.sin(rollRad), z: -G_MS2 * Math.cos(rollRad) },
});
const level = imuAt(0);
const toLevel = { rollRad: 0 };

let core: AxisFlightCore;

function withRoll(roll: Partial<PidParams>, baseThrottle = 0.5, attitude: Partial<EstimatorParams> = {}) {
  core.setParams({ roll: { ...noGains, ...roll }, baseThrottle, attitude: { ...quickAlign, ...attitude } });
}

beforeEach(async () => {
  core = await createAxisFlightCore(wasm);
});

it('C struct layout matches the generated TS layout', () => {
  expect(core.layout()).toEqual(layoutTable());
});

it('kp drives P and the motor split from the estimated roll', () => {
  withRoll({ kp: 2 });
  const out = core.update(imuAt(0.1), toLevel, 0.002);

  expect(out.rollPid.p).toBeCloseTo(-0.2, 6);
  expect(out.rollPid.out).toBeCloseTo(-0.2, 6);
  expect(out.motorLeft).toBeCloseTo(0.3, 6);
  expect(out.motorRight).toBeCloseTo(0.7, 6);
  expect(out.flags).toBe(0);
});

it('ki drives I', () => {
  withRoll({ ki: 0.5 });
  const out = core.update(imuAt(0.1), toLevel, 0.01);
  expect(out.rollPid.i).toBeCloseTo(-0.0005, 8);
});

it('kd drives D against the gyro rate', () => {
  withRoll({ kd: 0.1 });
  const out = core.update(imuAt(0, 1), toLevel, 0.002);
  expect(out.rollPid.d).toBeCloseTo(-0.1, 6);
});

it('iLimit clamps I', () => {
  withRoll({ ki: 100, iLimit: 0.05 });
  const out = core.update(imuAt(0.1), toLevel, 0.01);
  expect(out.rollPid.i).toBeCloseTo(-0.05, 6);
});

it('outLimit clamps the PID output', () => {
  withRoll({ kp: 10, outLimit: 0.2 });
  const out = core.update(imuAt(0.1), toLevel, 0.002);
  expect(out.rollPid.out).toBeCloseTo(-0.2, 6);
});

it('baseThrottle sets both motors when level', () => {
  withRoll({}, 0.7);
  const out = core.update(level, toLevel, 0.002);
  expect(out.motorLeft).toBeCloseTo(0.7, 6);
  expect(out.motorRight).toBeCloseTo(0.7, 6);
});

it('target is read', () => {
  withRoll({ kp: 1 });
  const out = core.update(level, { rollRad: 0.1 }, 0.002);
  expect(out.rollPid.p).toBeCloseTo(0.1, 6);
});

it('keeps both motors off until the alignment window is full', () => {
  withRoll({ kp: 2 }, 0.5, { alignSamples: 3 });
  for (let k = 0; k < 2; k++) {
    expect(core.update(imuAt(0.1), toLevel, 0.002)).toMatchObject({ motorLeft: 0, motorRight: 0, flags: FLIGHT_FLAG_UNALIGNED });
  }
  expect(core.update(imuAt(0.1), toLevel, 0.002)).toMatchObject({ motorLeft: expect.closeTo(0.3, 6), flags: 0 });
});

it('outputs the estimated attitude and the learned gyro bias, within its limit', () => {
  withRoll({}, 0.5, { ki: 1 });
  const aligned = core.update(imuAt(0.3), toLevel, 0.01);
  expect(aligned.attitude.w).toBeCloseTo(Math.cos(0.15), 6);
  expect(aligned.attitude.x).toBeCloseTo(Math.sin(0.15), 6);

  withRoll({}, 0.5, { ki: 1 });
  core.reset();
  const biased = { ...level, gyroRadS: { x: 0.1, y: 0, z: 0 } };
  for (let k = 0; k < 1000; k++) core.update(biased, toLevel, 0.01);
  expect(core.update(biased, toLevel, 0.01).gyroBiasRadS).toEqual({ x: expect.closeTo(0.1, 2), y: 0, z: 0 });

  withRoll({}, 0.5, { ki: 1, biasLimitRadS: 0.05 });
  expect(core.update(biased, toLevel, 0.01).gyroBiasRadS.x).toBeCloseTo(0.05, 6);
});

it('non-finite sensor sets the failsafe flag', () => {
  withRoll({ kp: 2 });
  core.update(level, toLevel, 0.002);
  const out = core.update({ ...level, accelMS2: { x: 0, y: Number.NaN, z: -G_MS2 } }, toLevel, 0.002);
  expect(out.flags).toBe(FLIGHT_FLAG_FAILSAFE);
  expect(out.motorLeft).toBeCloseTo(0.5, 6);
  expect(out.motorRight).toBeCloseTo(0.5, 6);
});

it('reset clears the integrator and the alignment', () => {
  withRoll({ ki: 0.5 }, 0.5, { alignSamples: 2 });
  core.update(imuAt(0.1), toLevel, 0.01);
  core.update(imuAt(0.1), toLevel, 0.01);
  core.reset();
  expect(core.update(level, toLevel, 0.01).flags).toBe(FLIGHT_FLAG_UNALIGNED);
  const out = core.update(level, toLevel, 0.01);
  expect(out.flags).toBe(0);
  expect(out.rollPid.i).toBe(0);
});

// Live tuning hands new params to a running core: the PID and estimator state must survive, and a
// new ki must only weight the error from then on.
it('setParams keeps the integrator and the alignment, so changing ki does not bump the output', () => {
  withRoll({ ki: 0.5 }, 0.5, { alignSamples: 2 });
  for (let k = 0; k < 10; k++) core.update(imuAt(0.1), toLevel, 0.01);
  const held = core.update(imuAt(0.1), { rollRad: 0.1 }, 0.01);
  expect(held.rollPid.i).toBeCloseTo(-0.0045, 6);

  withRoll({ ki: 5 }, 0.5, { alignSamples: 2 });
  const retuned = core.update(imuAt(0.1), { rollRad: 0.1 }, 0.01);
  expect(retuned.flags).toBe(0);
  expect(retuned.rollPid.i).toBe(held.rollPid.i);
  expect(retuned.rollPid.out).toBe(held.rollPid.out);

  const next = core.update(imuAt(0.1), toLevel, 0.01).rollPid;
  expect(next.i - held.rollPid.i).toBeCloseTo(5 * -0.1 * 0.01, 6);
});

it('module instances do not share state', async () => {
  const other = await createAxisFlightCore(wasm);
  other.setParams({ roll: noGains, baseThrottle: 0.5, attitude: quickAlign });
  withRoll({ ki: 0.5 });

  core.update(imuAt(0.1), toLevel, 0.01);
  const out = other.update(level, toLevel, 0.01);

  expect(out.rollPid.i).toBe(0);
});
