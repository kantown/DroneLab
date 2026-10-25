import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createAxisFlightCore, FLIGHT_FLAG_UNALIGNED } from '@dronelab/flight-wasm';
import { idealImuParams, mpu6050ImuParams, STANDARD_GRAVITY_MS2, type ImuParams } from '@dronelab/sim-sensors';
import { expect, it } from 'vitest';

import {
  attitudeRollRad,
  createAxisSim,
  evaluateAxisRun,
  rollRecovery,
  runAxisScenario,
  wrapRad,
  type AxisEventAt,
  type AxisSample,
  type AxisScenario,
} from '../src/index';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));

const DEG = Math.PI / 180;
const run = async (scenario: AxisScenario, schedule: AxisEventAt[] = []) => runAxisScenario(scenario, await createAxisFlightCore(wasm), schedule);
const withImu = (params: ImuParams, seed = 7): AxisScenario => ({ ...rollRecovery, imu: { seed, params } });
const gyroBias = (radS: number): ImuParams => ({ ...idealImuParams, gyroBiasRadS: { x: radS, y: 0, z: 0 } });
const tickAt = (tS: number) => Math.round(tS / rollRecovery.controlDtS);
const kickAt = (tS: number, degS: number): AxisEventAt => ({ tick: tickAt(tS), event: { kind: 'disturb', deltaRollRateRadS: degS * DEG } });
const withoutKi = (scenario: AxisScenario): AxisScenario => ({
  ...scenario,
  flight: { ...scenario.flight, attitude: { ...scenario.flight.attitude, ki: 0 } },
});
// The usual I2C failure of an MPU6050: level, it reads all zero.
const deadAccel: ImuParams = { ...idealImuParams, accelBiasMS2: { x: 0, y: 0, z: STANDARD_GRAVITY_MS2 } };
const atTarget: AxisScenario = { ...rollRecovery, initial: { rollRad: 0, rollRateRadS: 0 } };

const alignedFromS = (samples: AxisSample[]) => samples.find((s) => (s.output.flags & FLIGHT_FLAG_UNALIGNED) === 0)?.tS;

const settledMeanRollRad = (samples: AxisSample[]) => {
  const settled = samples.filter((s) => s.tS >= rollRecovery.criteria.settledFromS);
  return settled.reduce((sum, s) => sum + s.rollRad, 0) / settled.length;
};

it('recovers from 20 deg and stays within 1 deg from 5 s to 10 s', async () => {
  expect(evaluateAxisRun(await run(rollRecovery), rollRecovery.criteria)).toEqual({ passed: true, failures: [] });
});

it('fails the same criteria without control', async () => {
  const uncontrolled: AxisScenario = {
    ...rollRecovery,
    flight: { ...rollRecovery.flight, roll: { ...rollRecovery.flight.roll, kp: 0, ki: 0, kd: 0 } },
  };
  expect(evaluateAxisRun(await run(uncontrolled), uncontrolled.criteria).passed).toBe(false);
});

it('is deterministic', async () => {
  expect(await run(rollRecovery)).toEqual(await run(rollRecovery));
  expect(await run(withImu(mpu6050ImuParams))).toEqual(await run(withImu(mpu6050ImuParams)));
});

// Measured 0.09 deg, during the recovery from 20 deg: the gyro is read once per tick while the
// physics steps four times inside it.
it('with its ideal IMU aligns after one window and keeps the estimate within 0.25 deg of the true roll', async () => {
  expect(rollRecovery.imu.params).toBe(idealImuParams);
  const samples = await run(rollRecovery);
  const { alignSamples } = rollRecovery.flight.attitude;
  expect(alignedFromS(samples)).toBe((alignSamples - 1) * rollRecovery.controlDtS);

  const aligned = samples.slice(alignSamples - 1);
  expect(aligned.every((s) => (s.output.flags & FLIGHT_FLAG_UNALIGNED) === 0)).toBe(true);
  const worst = Math.max(...aligned.map((s) => Math.abs(attitudeRollRad(s.output.attitude) - s.rollRad)));
  expect(worst).toBeGreaterThan(0);
  expect(worst).toBeLessThan(0.25 * DEG);
});

it('passes with MPU6050-class noise, which reaches the controller', async () => {
  const noisy = await run(withImu(mpu6050ImuParams));
  expect(evaluateAxisRun(noisy, rollRecovery.criteria)).toEqual({ passed: true, failures: [] });
  expect(noisy.map((s) => s.output.rollPid.d)).not.toEqual((await run(rollRecovery)).map((s) => s.output.rollPid.d));
  expect(await run(withImu(mpu6050ImuParams, 8))).not.toEqual(noisy);
});

// With the estimator's ki = 0 the bias stays unlearned. The estimate settles asin(bias / kp) ahead of
// the true roll, where its correction cancels the bias, and the loop settles the estimate where P
// cancels D on the biased rate: kp * -estimate = kd * bias.
it.each([
  [1, true],
  [2, false],
  [10, false],
])('settles a %s deg/s gyro bias unlearned at roll = -kd * bias / kp - asin(bias / kp_est), passing: %s', async (biasDegS, passes) => {
  const { kp, kd } = rollRecovery.flight.roll;
  const bias = biasDegS * DEG;
  const samples = await run(withoutKi(withImu(gyroBias(bias))));
  expect(samples.at(-1)?.output.gyroBiasRadS.x).toBe(0);
  const expected = (-kd * bias) / kp - Math.asin(bias / rollRecovery.flight.attitude.kp);
  expect(settledMeanRollRad(samples) / expected).toBeCloseTo(1, 3);
  expect(evaluateAxisRun(samples, rollRecovery.criteria).passed).toBe(passes);
});

// The integral term learns the bias, so the error it leaves decays as the estimate error does
// (s^2 + kp s + ki, wn = 1 rad/s), halving about every second: a bias takes about 6 s to pull in.
// Measured with MPU6050 noise over seeds 0 to 19, from the start and switched on at 2 s: a settled
// mean error of at most 0.05 and 0.12 deg, against M1's 0.28 deg and the 1.28 deg the same bias
// leaves with ki = 0, though the switch-on's transient is still about 0.4 deg at 5 s; from 6 s
// after the bias appears, at most 0.09 deg; the bias estimate over the last 2 s within 1.2% of the
// bias.
it.each<[string, number, AxisScenario, AxisEventAt[]]>([
  ['present from the start', 0, withImu({ ...mpu6050ImuParams, gyroBiasRadS: { x: 2 * DEG, y: 0, z: 0 } }), []],
  [
    'switched on at 2 s',
    2,
    withImu(mpu6050ImuParams),
    [{ tick: tickAt(2), event: { kind: 'imu', params: { ...mpu6050ImuParams, gyroBiasRadS: { x: 2 * DEG, y: 0, z: 0 } } } }],
  ],
])(
  'pulls in a +2 deg/s gyro bias %s: settled mean error under 0.2 deg, and under 0.15 deg from 6 s after the bias appears',
  async (_, appearsS, scenario, schedule) => {
    const samples = await run(scenario, schedule);
    expect(Math.abs(settledMeanRollRad(samples) - rollRecovery.targetRollRad)).toBeLessThan(0.2 * DEG);
    const pulledIn = samples.filter((s) => s.tS >= appearsS + 6);
    expect(Math.max(...pulledIn.map((s) => Math.abs(s.rollRad - s.targetRollRad)))).toBeLessThan(0.15 * DEG);
    const last2S = samples.filter((s) => s.tS >= 8);
    const learnedRadS = last2S.reduce((sum, s) => sum + s.output.gyroBiasRadS.x, 0) / last2S.length;
    expect(Math.abs(learnedRadS / (2 * DEG) - 1)).toBeLessThan(0.03);
    expect(evaluateAxisRun(samples, rollRecovery.criteria)).toEqual({ passed: true, failures: [] });
  },
);

// Measured 0.06 to 0.12 deg over these seeds, at its worst during the recovery from 20 deg.
it('keeps the estimate within 0.2 deg of the true roll after alignment, with MPU6050 noise, for seeds 0 to 19', async () => {
  const { alignSamples } = rollRecovery.flight.attitude;
  for (let seed = 0; seed < 20; seed++) {
    const samples = await run(withImu(mpu6050ImuParams, seed));
    expect(alignedFromS(samples), `seed ${seed}`).toBe((alignSamples - 1) * rollRecovery.controlDtS);
    const aligned = samples.filter((s) => (s.output.flags & FLIGHT_FLAG_UNALIGNED) === 0);
    const worst = Math.max(...aligned.map((s) => Math.abs(attitudeRollRad(s.output.attitude) - s.rollRad)));
    expect(worst, `seed ${seed}`).toBeLessThan(0.2 * DEG);
  }
});

// One axis on a fixed pivot cannot tell an accelerometer y bias from tilt: the estimator takes the
// tilt the accelerometer gives, the loop holds that estimate level, and so the drone settles where
// g sin(roll) = b. Nothing is left for the gyro bias estimate to learn.
it.each([
  [10, true],
  [20, false],
])('settles a %s mg accelerometer y bias at roll = asin(b / g), the estimate level, passing: %s', async (mg, passes) => {
  const b = mg * 1e-3 * STANDARD_GRAVITY_MS2;
  const samples = await run(withImu({ ...idealImuParams, accelBiasMS2: { x: 0, y: b, z: 0 } }));
  expect(settledMeanRollRad(samples) / Math.asin(b / STANDARD_GRAVITY_MS2)).toBeCloseTo(1, 2);
  const settled = samples.filter((s) => s.tS >= rollRecovery.criteria.settledFromS);
  expect(Math.max(...settled.map((s) => Math.abs(attitudeRollRad(s.output.attitude))))).toBeLessThan(0.01 * DEG);
  expect(Math.abs(samples.at(-1)!.output.gyroBiasRadS.x)).toBeLessThan(0.01 * DEG);
  expect(evaluateAxisRun(samples, rollRecovery.criteria).passed).toBe(passes);
});

// Past the limit the bias estimate stops at it, and the rest of the bias acts as in a ki = 0 core:
// roll = -kd * r / kp - asin(r / kp_est) for the residual r.
it('holds a 15 deg/s gyro bias estimate at the 10 deg/s limit, the 5 deg/s residual showing in the settled roll', async () => {
  const { kp, kd } = rollRecovery.flight.roll;
  const { biasLimitRadS } = rollRecovery.flight.attitude;
  const bias = 15 * DEG;
  const samples = await run(withImu(gyroBias(bias)));
  const settled = samples.filter((s) => s.tS >= rollRecovery.criteria.settledFromS);
  expect(settled.every((s) => s.output.gyroBiasRadS.x === Math.fround(biasLimitRadS))).toBe(true);
  const residual = bias - biasLimitRadS;
  const expected = (-kd * residual) / kp - Math.asin(residual / rollRecovery.flight.attitude.kp);
  expect(settledMeanRollRad(samples) / expected).toBeCloseTo(1, 2);
  expect(evaluateAxisRun(samples, rollRecovery.criteria)).toEqual({
    passed: false,
    failures: ['settled |roll - target| violated at t=5.000 s'],
  });
});

it('fails a run whose accelerometer never gives it an attitude, though it sits at the target', async () => {
  const samples = await run({ ...atTarget, imu: { seed: 0, params: deadAccel } });
  expect(alignedFromS(samples)).toBeUndefined();
  expect(samples.every((s) => s.rollRad === 0 && s.output.motorLeft === 0 && s.output.motorRight === 0)).toBe(true);
  expect(evaluateAxisRun(samples, rollRecovery.criteria)).toEqual({ passed: false, failures: ['aligned when settled violated at t=5.000 s'] });
});

it.each([
  [4, true],
  [4.8, false],
])('with the accelerometer back at %s s, aligns a window later and passes: %s', async (fixedS, passes) => {
  const fixed: AxisEventAt = { tick: tickAt(fixedS), event: { kind: 'imu', params: idealImuParams } };
  const samples = await run({ ...atTarget, imu: { seed: 0, params: deadAccel } }, [fixed]);
  expect(alignedFromS(samples)).toBeCloseTo(fixedS + (rollRecovery.flight.attitude.alignSamples - 1) * rollRecovery.controlDtS, 9);
  expect(evaluateAxisRun(samples, rollRecovery.criteria).passed).toBe(passes);
});

// The v0 pivot is frictionless and the motors are off until aligned, so the drone keeps turning:
// the first window is not still, and the estimator aligns on the first full window past its timeout,
// to its latest sample. Aligned to the window's mean instead, it would start half a window behind and
// learn the gap as gyro bias (9 deg/s after a 100 deg/s kick, failing the run), and past 450 deg/s
// the mean would be too short to align to at all. Bounds set at about twice the measured bias.
it.each<[string, number, AxisScenario, AxisEventAt[]]>([
  ['a 10 deg/s kick at t = 0', 0.05, rollRecovery, [kickAt(0, 10)]],
  ['a -15 deg/s initial rate', 0.02, { ...rollRecovery, initial: { rollRad: 20 * DEG, rollRateRadS: -15 * DEG } }, []],
  ['the app default 100 deg/s kick at t = 0', 0.2, rollRecovery, [kickAt(0, 100)]],
  ['a 3600 deg/s kick at t = 0.2 s, the most the app takes', 3, rollRecovery, [kickAt(0.2, 3600)]],
])('aligns at the timeout and recovers after %s, learning a false bias under %s deg/s', async (_, maxBiasDegS, scenario, schedule) => {
  const samples = await run(scenario, schedule);
  const { alignSamples, alignTimeoutS } = rollRecovery.flight.attitude;
  expect(alignedFromS(samples)).toBeCloseTo((2 * alignSamples - 1) * rollRecovery.controlDtS, 9);
  expect(alignedFromS(samples)).toBeGreaterThan(alignTimeoutS);
  expect(Math.max(...samples.map((s) => Math.abs(s.output.gyroBiasRadS.x)))).toBeLessThan(maxBiasDegS * DEG);
  expect(evaluateAxisRun(samples, rollRecovery.criteria)).toEqual({ passed: true, failures: [] });
});

// At 2500 deg/s even full opposite thrust stops the drone only past 180 deg, so the short way to
// level is on round to 360 deg.
it('settles level at 360 deg after a kick that flips it past 180 deg, and passes', async () => {
  const samples = await run(rollRecovery, [kickAt(2, 2500)]);
  expect(Math.max(...samples.map((s) => s.rollRad))).toBeGreaterThan(Math.PI);
  expect(settledMeanRollRad(samples)).toBeCloseTo(2 * Math.PI, 2);
  expect(Math.abs(wrapRad(attitudeRollRad(samples.at(-1)!.output.attitude) - samples.at(-1)!.rollRad))).toBeLessThan(0.1 * DEG);
  expect(evaluateAxisRun(samples, rollRecovery.criteria)).toEqual({ passed: true, failures: [] });
});

it('reproduces a live session, kicked and retuned mid-run, from its event log', async () => {
  const core = await createAxisFlightCore(wasm);
  const live = createAxisSim(rollRecovery, core);

  while (live.tick < tickAt(3)) live.step();
  live.apply({ kind: 'disturb', deltaRollRateRadS: 100 * DEG });
  while (live.tick < tickAt(3.5)) live.step();
  live.apply({ kind: 'params', flight: { ...rollRecovery.flight, roll: { ...rollRecovery.flight.roll, ki: 0.5 } } });
  while (!live.done) live.step();
  const recorded = [...live.samples];

  expect(recorded).not.toEqual(await run(rollRecovery));
  expect(evaluateAxisRun(recorded, rollRecovery.criteria).passed).toBe(true);
  // Same core: the replay also proves reset clears the integrator and the estimator the run built up.
  expect(runAxisScenario(rollRecovery, core, live.events)).toEqual(recorded);
});

it('reproduces a noisy session, kicked and with a gyro bias switched on mid-run, from its event log', async () => {
  const noisy = withImu(mpu6050ImuParams);
  const core = await createAxisFlightCore(wasm);
  const live = createAxisSim(noisy, core);
  while (live.tick < 1500) live.step();
  live.apply({ kind: 'imu', params: { ...mpu6050ImuParams, gyroBiasRadS: { x: 5 * DEG, y: 0, z: 0 } } });
  while (live.tick < 2000) live.step();
  live.apply({ kind: 'disturb', deltaRollRateRadS: -200 * DEG });
  while (!live.done) live.step();
  const recorded = [...live.samples];

  expect(recorded.slice(0, 1500)).toEqual((await run(noisy)).slice(0, 1500));
  expect(recorded.slice(1500)).not.toEqual((await run(noisy)).slice(1500));
  expect(runAxisScenario(noisy, core, live.events)).toEqual(recorded);
});
