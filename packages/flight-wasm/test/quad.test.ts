import { readFile } from 'node:fs/promises';
import { beforeEach, expect, it } from 'vitest';

import {
  createAxisFlightCore,
  createFlightCore,
  FLIGHT_FLAG_FAILSAFE,
  FLIGHT_FLAG_UNALIGNED,
  layoutTable,
  type ControlTarget,
  type FlightCore,
  type FlightParams,
  type PidParams,
  type SensorFrame,
} from '../src/index';

const wasm = await readFile(new URL('../wasm/flight_core.wasm', import.meta.url));

const G_MS2 = 9.80665;
const DT = 0.002;
const noGains: PidParams = { kp: 0, ki: 0, kd: 0, iLimit: 1, outLimit: 1 };
// A one-sample window aligns on the first frame; kp = ki = 0 holds the estimate there.
const params: FlightParams = {
  angleKp: 4,
  tiltRateLimitRadS: 3,
  rollRate: noGains,
  pitchRate: noGains,
  yawRate: noGains,
  dCutoffHz: 0,
  attitude: {
    kp: 0,
    ki: 0,
    biasLimitRadS: 1,
    alignSamples: 1,
    alignAccelSpreadMS2: 0.5,
    alignGyroSpreadRadS: 0.05,
    alignTimeoutS: 1,
  },
};
const level = (gyro = { x: 0, y: 0, z: 0 }): SensorFrame => ({ gyroRadS: gyro, accelMS2: { x: 0, y: 0, z: -G_MS2 } });
// What an ideal IMU reads at rest rolled right by this much.
const rolled = (rad: number): SensorFrame => ({
  gyroRadS: { x: 0, y: 0, z: 0 },
  accelMS2: { x: 0, y: -G_MS2 * Math.sin(rad), z: -G_MS2 * Math.cos(rad) },
});
const hover: ControlTarget = { rollRad: 0, pitchRad: 0, yawRateRadS: 0, throttle: 0.5 };

let core: FlightCore;

beforeEach(async () => {
  core = await createFlightCore(wasm);
  core.setParams(params);
});

it('C struct layout matches the generated TS layout', () => {
  expect(core.layout()).toEqual(layoutTable());
});

it('runs all four motors at the throttle level and still', () => {
  expect(core.update(level(), { ...hover, throttle: 0.6 }, DT)).toMatchObject({
    motorFrontLeft: expect.closeTo(0.6, 6),
    motorFrontRight: expect.closeTo(0.6, 6),
    motorRearRight: expect.closeTo(0.6, 6),
    motorRearLeft: expect.closeTo(0.6, 6),
    flags: 0,
  });
});

it('reads the target roll, pitch and yaw rate into the rate setpoint, through angleKp', () => {
  const out = core.update(level(), { ...hover, rollRad: 0.1, pitchRad: -0.05, yawRateRadS: 0.7 }, DT);
  expect(out.rateSetpointRadS).toEqual({ x: expect.closeTo(0.4, 6), y: expect.closeTo(-0.2, 6), z: expect.closeTo(0.7, 6) });
});

it('limits the tilt rate setpoint to tiltRateLimitRadS', () => {
  core.setParams({ ...params, tiltRateLimitRadS: 0.25 });
  expect(core.update(level(), { ...hover, rollRad: 1 }, DT).rateSetpointRadS.x).toBeCloseTo(0.25, 6);
});

it('drives each rate PID from its own gains, and the mixer from their outputs', () => {
  core.setParams({
    ...params,
    rollRate: { ...noGains, kp: 0.01 },
    pitchRate: { ...noGains, kp: 0.02 },
    yawRate: { ...noGains, kp: 0.03 },
  });
  // Aligned still first, so the window seeds no bias.
  core.update(level(), hover, DT);
  const out = core.update(level({ x: -1, y: -1, z: -1 }), hover, DT);
  // The estimate turned with the gyro over the tick, so the tilt setpoint is small but not 0.
  const sp = out.rateSetpointRadS;
  expect(out.rollRatePid.p).toBeCloseTo(0.01 * (sp.x + 1), 7);
  expect(out.pitchRatePid.p).toBeCloseTo(0.02 * (sp.y + 1), 7);
  expect(out.yawRatePid.p).toBeCloseTo(0.03 * (sp.z + 1), 7);
  // Front-left: throttle + roll + pitch - yaw.
  expect(out.motorFrontLeft).toBeCloseTo(0.5 + out.rollRatePid.out + out.pitchRatePid.out - out.yawRatePid.out, 6);
});

it('filters the derivative D acts on at dCutoffHz', () => {
  const withD = { ...params, rollRate: { ...noGains, kd: 0.01 } };
  core.setParams(withD);
  core.update(level(), hover, DT);
  const unfiltered = core.update(level({ x: 0.1, y: 0, z: 0 }), hover, DT).rollRatePid.d;
  expect(unfiltered).toBeCloseTo((-0.01 * 0.1) / DT, 5);

  core.reset();
  core.setParams({ ...withD, dCutoffHz: 10 });
  core.update(level(), hover, DT);
  const filtered = core.update(level({ x: 0.1, y: 0, z: 0 }), hover, DT).rollRatePid.d;
  expect(filtered).toBeCloseTo(unfiltered * (1 - Math.exp(-2 * Math.PI * 10 * DT)), 5);
});

it('outputs the estimated attitude and keeps the motors off until the alignment window is full', () => {
  core.setParams({ ...params, attitude: { ...params.attitude, alignSamples: 2 } });
  expect(core.update(rolled(0.3), hover, DT)).toMatchObject({ motorFrontLeft: 0, flags: FLIGHT_FLAG_UNALIGNED });
  const aligned = core.update(rolled(0.3), hover, DT);
  expect(aligned.flags).toBe(0);
  expect(aligned.attitude).toEqual({ w: expect.closeTo(Math.cos(0.15), 6), x: expect.closeTo(Math.sin(0.15), 6), y: 0, z: 0 });
});

it('starts reset, reporting the identity attitude before it aligns', async () => {
  const unaligned = { ...params.attitude, alignSamples: 2 };
  const fresh = await createFlightCore(wasm);
  fresh.setParams({ ...params, attitude: unaligned });
  expect(fresh.update(level(), hover, DT)).toMatchObject({ flags: FLIGHT_FLAG_UNALIGNED, attitude: { w: 1, x: 0, y: 0, z: 0 } });

  const axis = await createAxisFlightCore(wasm);
  axis.setParams({ roll: noGains, baseThrottle: 0.5, attitude: unaligned });
  expect(axis.update(level(), { rollRad: 0 }, DT)).toMatchObject({ flags: FLIGHT_FLAG_UNALIGNED, attitude: { w: 1, x: 0, y: 0, z: 0 } });
});

it('outputs the gyro bias it seeds from a still window', () => {
  const out = core.update(level({ x: 0.01, y: -0.02, z: 0.03 }), hover, DT);
  expect(out.gyroBiasRadS).toEqual({ x: expect.closeTo(0.01, 7), y: expect.closeTo(-0.02, 7), z: expect.closeTo(0.03, 7) });
});

it('fails safe on a non-finite target at the target throttle, and stops at zero throttle', () => {
  core.update(level(), hover, DT);
  expect(core.update(level(), { ...hover, pitchRad: Number.NaN, throttle: 0.4 }, DT)).toMatchObject({
    flags: FLIGHT_FLAG_FAILSAFE,
    motorRearLeft: expect.closeTo(0.4, 6),
  });
  expect(core.update(level(), { ...hover, rollRad: 0.5, throttle: 0 }, DT)).toMatchObject({
    flags: 0,
    motorFrontLeft: 0,
    motorFrontRight: 0,
    motorRearRight: 0,
    motorRearLeft: 0,
  });
});

it('reset clears the integrators and the alignment; setParams keeps them', () => {
  core.setParams({ ...params, rollRate: { ...noGains, ki: 1 } });
  core.update(level(), hover, DT);
  core.update(level({ x: -1, y: 0, z: 0 }), hover, DT);
  const held = core.update(level({ x: -1, y: 0, z: 0 }), hover, DT).rollRatePid.i;
  expect(held).toBeGreaterThan(0);

  core.setParams({ ...params, rollRate: { ...noGains, ki: 1 } });
  const next = core.update(level(), hover, DT);
  expect(next.rollRatePid.i).toBeCloseTo(held + next.rateSetpointRadS.x * DT, 7);

  core.reset();
  core.setParams({ ...params, rollRate: { ...noGains, ki: 1 }, attitude: { ...params.attitude, alignSamples: 2 } });
  expect(core.update(level(), hover, DT).flags).toBe(FLIGHT_FLAG_UNALIGNED);
  expect(core.update(level(), hover, DT).rollRatePid.i).toBe(0);
});

it('module instances, and the quad and axis controllers, do not share state', async () => {
  const other = await createFlightCore(wasm);
  other.setParams({ ...params, rollRate: { ...noGains, ki: 1 } });
  core.setParams({ ...params, rollRate: { ...noGains, ki: 1 } });
  core.update(level({ x: -1, y: 0, z: 0 }), hover, DT);
  expect(other.update(level(), hover, DT).rollRatePid.i).toBe(0);

  const axis = await createAxisFlightCore(wasm);
  axis.setParams({ roll: noGains, baseThrottle: 0.5, attitude: params.attitude });
  expect(axis.update(level(), { rollRad: 0 }, DT)).toMatchObject({ motorLeft: expect.closeTo(0.5, 6), flags: 0 });
});
