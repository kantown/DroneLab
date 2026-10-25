import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore, type FlightCore } from '@dronelab/flight-wasm';
import { stepAxis } from '@dronelab/physics';
import { idealImuParams, mpu6050ImuParams, type ImuParams } from '@dronelab/sim-sensors';
import { expect, it } from 'vitest';

import { createAxisSim, evaluateAxisRun, rollRecovery, runAxisScenario, type AxisSample, type AxisScenario } from '../src/index';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));

const DEG = Math.PI / 180;
const run = async (scenario: AxisScenario) => runAxisScenario(scenario, await createFlightCore(wasm));
const withImu = (params: ImuParams, seed = 7): AxisScenario => ({ ...rollRecovery, imu: { seed, params } });
const gyroBias = (radS: number): ImuParams => ({ ...idealImuParams, gyroBiasRadS: { x: radS, y: 0, z: 0 } });

// The M0.1 loop, from before the IMU: the controller reads the true state.
function trueStateRun(s: AxisScenario, core: FlightCore) {
  core.setParams(s.flight);
  core.reset();
  const lastTick = Math.round(s.durationS / s.controlDtS);
  const perTick = Math.round(s.controlDtS / s.physicsDtS);
  const samples = [];
  let state = s.initial;
  for (let tick = 0; tick <= lastTick; tick++) {
    const output = core.update(state, { rollRad: s.targetRollRad }, s.controlDtS);
    samples.push({ ...state, tS: tick * s.controlDtS, targetRollRad: s.targetRollRad, output });
    if (tick < lastTick) for (let i = 0; i < perTick; i++) state = stepAxis(state, output, s.axis, s.physicsDtS);
  }
  return samples;
}

const withoutImu = (samples: AxisSample[]) =>
  samples.map((s) => ({ tS: s.tS, rollRad: s.rollRad, rollRateRadS: s.rollRateRadS, targetRollRad: s.targetRollRad, output: s.output }));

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

it('with its ideal IMU runs the M0.1 loop, where the controller read the true state', async () => {
  expect(rollRecovery.imu.params).toBe(idealImuParams);
  expect(withoutImu(await run(rollRecovery))).toEqual(trueStateRun(rollRecovery, await createFlightCore(wasm)));
});

it('passes with MPU6050-class noise, which reaches the controller', async () => {
  const noisy = await run(withImu(mpu6050ImuParams));
  expect(evaluateAxisRun(noisy, rollRecovery.criteria)).toEqual({ passed: true, failures: [] });
  expect(noisy.map((s) => s.output.rollPid.d)).not.toEqual((await run(rollRecovery)).map((s) => s.output.rollPid.d));
  expect(await run(withImu(mpu6050ImuParams, 8))).not.toEqual(noisy);
});

// With ki = 0 the loop settles where P cancels D on the biased rate: kp * -roll = kd * bias.
it.each([
  [2, true],
  [10, false],
])('settles a %s deg/s gyro bias at roll = -kd * bias / kp, passing: %s', async (biasDegS, passes) => {
  const { kp, kd } = rollRecovery.flight.roll;
  const samples = await run(withImu(gyroBias(biasDegS * DEG)));
  expect(settledMeanRollRad(samples) / ((-kd * biasDegS * DEG) / kp)).toBeCloseTo(1, 2);
  expect(evaluateAxisRun(samples, rollRecovery.criteria).passed).toBe(passes);
});

it('reproduces a live session, kicked and retuned mid-run, from its event log', async () => {
  const core = await createFlightCore(wasm);
  const tickAt = (tS: number) => Math.round(tS / rollRecovery.controlDtS);
  const live = createAxisSim(rollRecovery, core);

  while (live.tick < tickAt(3)) live.step();
  live.apply({ kind: 'disturb', deltaRollRad: 10 * DEG, deltaRollRateRadS: 0 });
  while (live.tick < tickAt(3.5)) live.step();
  live.apply({ kind: 'params', flight: { ...rollRecovery.flight, roll: { ...rollRecovery.flight.roll, ki: 0.5 } } });
  while (!live.done) live.step();
  const recorded = [...live.samples];

  expect(recorded).not.toEqual(await run(rollRecovery));
  expect(evaluateAxisRun(recorded, rollRecovery.criteria).passed).toBe(true);
  // Same core: the replay also proves reset clears the integrator the retuned run built up.
  expect(runAxisScenario(rollRecovery, core, live.events)).toEqual(recorded);
});

it('reproduces a noisy session with a gyro bias switched on mid-run from its event log', async () => {
  const noisy = withImu(mpu6050ImuParams);
  const core = await createFlightCore(wasm);
  const live = createAxisSim(noisy, core);
  while (live.tick < 1500) live.step();
  live.apply({ kind: 'imu', params: { ...mpu6050ImuParams, gyroBiasRadS: { x: 5 * DEG, y: 0, z: 0 } } });
  while (!live.done) live.step();
  const recorded = [...live.samples];

  expect(recorded.slice(0, 1500)).toEqual((await run(noisy)).slice(0, 1500));
  expect(recorded.slice(1500)).not.toEqual((await run(noisy)).slice(1500));
  expect(runAxisScenario(noisy, core, live.events)).toEqual(recorded);
});
