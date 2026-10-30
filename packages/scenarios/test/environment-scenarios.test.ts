import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore } from '@dronelab/flight-wasm';
import { describe, expect, it } from 'vitest';

import {
  evaluateQuadRun,
  quadGust,
  quadGustSchedule,
  quadGyroBias,
  quadImuFreeze,
  quadImuFreezeSchedule,
  quadMotorFailure,
  quadMotorFailureSchedule,
  quadTakeoffAndLanding,
  quadTakeoffAndLandingSchedule,
  quadWind,
  runQuadScenario,
  tiltErrorRad,
  type QuadEventAt,
  type QuadSample,
  type QuadScenario,
} from '../src/index';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const core = await createFlightCore(wasm);

const DEG = Math.PI / 180;
const passes = { passed: true, failures: [] };
const SEEDS = Array.from({ length: 10 }, (_, k) => k);

// Seed 0 is the scenario's own.
const reseeded = (scenario: QuadScenario, seed: number): QuadScenario => ({
  ...scenario,
  imu: { ...scenario.imu, seed: 10 * seed },
  gps: { ...scenario.gps!, seed: 10 * seed + 1 },
  baro: { ...scenario.baro!, seed: 10 * seed + 2 },
  mag: { ...scenario.mag!, seed: 10 * seed + 3 },
  ...(scenario.wind && { wind: { ...scenario.wind, seed: 10 * seed + 4 } }),
});
const run = (scenario: QuadScenario, schedule: readonly QuadEventAt[] = []) => runQuadScenario(scenario, core, schedule);
const between = (samples: QuadSample[], fromS: number, toS = Number.POSITIVE_INFINITY) => samples.filter((s) => s.tS >= fromS && s.tS <= toS);
const most = (values: number[]) => values.reduce((a, b) => Math.max(a, b), Number.NEGATIVE_INFINITY);
const offLevel = (s: QuadSample) => tiltErrorRad(s.attitude, { rollRad: 0, pitchRad: 0 });
const touchdowns = (samples: QuadSample[]) => samples.filter((s, i) => i > 0 && s.contact && !samples[i - 1]!.contact);

// Each scenario's comment gives the worst of seeds 0 to 9 against its bounds.

it('wind: in 5 m/s from the west it holds, leaning about 10 deg into it', () => {
  for (const seed of SEEDS) {
    const scenario = reseeded(quadWind, seed);
    const samples = run(scenario);
    expect(evaluateQuadRun(samples, scenario.criteria, scenario), `seed ${seed}`).toEqual(passes);
    const tilts = between(samples, 15).map(offLevel);
    expect(tilts.reduce((a, b) => a + b, 0) / tilts.length / DEG, `seed ${seed}`).toBeCloseTo(10, -0.5);
  }
});

it('gust: 10 m/s from the north for 2 s pushes it under 3 m south, and it holds', () => {
  for (const seed of SEEDS) {
    const scenario = reseeded(quadGust, seed);
    const samples = run(scenario, quadGustSchedule);
    expect(evaluateQuadRun(samples, scenario.criteria, scenario), `seed ${seed}`).toEqual(passes);
    const startNorthM = samples.find((s) => s.tS >= 20)!.positionM.x;
    const southM = most(between(samples, 20, 30).map((s) => startNorthM - s.positionM.x));
    expect(southM, `seed ${seed}`).toBeGreaterThan(1);
    expect(southM, `seed ${seed}`).toBeLessThan(3);
  }
});

it('takeoff and landing: lifted by the ground effect, up 5 m and down again, touching down once at under 1.2 m/s', () => {
  for (const seed of SEEDS) {
    const scenario = reseeded(quadTakeoffAndLanding, seed);
    const samples = run(scenario, quadTakeoffAndLandingSchedule);
    expect(evaluateQuadRun(samples, scenario.criteria, scenario), `seed ${seed}`).toEqual(passes);
    expect(most(between(samples, 0, 2).map((s) => -s.positionM.z)), `seed ${seed}`).toBeGreaterThan(0.05);
    expect(most(samples.map((s) => -s.positionM.z)), `seed ${seed}`).toBeCloseTo(5, 1);
    expect(touchdowns(samples).map((s) => Math.floor(s.tS)), `seed ${seed}`).toEqual([16]);
    expect(samples.at(-1)!.contact, `seed ${seed}`).toBe(true);
  }
});

it('motor failure: with the rear-right motor at 70 % it yaws and tilts for under a second, then holds', () => {
  for (const seed of SEEDS) {
    const scenario = reseeded(quadMotorFailure, seed);
    const samples = run(scenario, quadMotorFailureSchedule);
    expect(evaluateQuadRun(samples, scenario.criteria, scenario), `seed ${seed}`).toEqual(passes);
    expect(most(between(samples, 20, 21).map((s) => Math.abs(s.bodyRateRadS.z))), `seed ${seed}`).toBeGreaterThan(5 * DEG);
    expect(most(between(samples, 21).map((s) => Math.abs(s.bodyRateRadS.z))), `seed ${seed}`).toBeLessThan(0.5 * DEG);
    const { output } = samples.at(-1)!;
    expect(output.motorRearRight - output.motorFrontLeft, `seed ${seed}`).toBeGreaterThan(0.15);
  }
});

it('IMU freeze: the core gets one reading for 50 ms, and the hold passes', () => {
  for (const seed of SEEDS) {
    const scenario = reseeded(quadImuFreeze, seed);
    const samples = run(scenario, quadImuFreezeSchedule);
    expect(evaluateQuadRun(samples, scenario.criteria, scenario), `seed ${seed}`).toEqual(passes);
    const frozen = samples.filter((s) => s.tS >= 20 && s.tS < 20.05 - 1e-9);
    expect(frozen, `seed ${seed}`).toHaveLength(25);
    for (const s of frozen) expect(s.imu, `seed ${seed}`).toEqual(samples.find((t) => t.tS >= 20 - 0.002 - 1e-9)!.imu);
  }
});

describe('gyro bias', () => {
  const samples = run(quadGyroBias);

  it('aligns with its estimate clamped at the 10 deg/s limit, so it rolls over and does not pass', () => {
    const { attitude } = quadGyroBias.flight;
    expect(samples.at(-1)!.output.gyroBiasRadS.x).toBeCloseTo(attitude.biasLimitRadS, 6);
    expect(evaluateQuadRun(samples, quadGyroBias.criteria, quadGyroBias).failures).toContainEqual(expect.stringMatching(/^settled tilt error violated/));
  });

  it('falls onto the ground and comes to rest on its back', () => {
    expect(touchdowns(samples).length).toBeGreaterThan(0);
    const last = samples.at(-1)!;
    expect(last.contact).toBe(true);
    expect(offLevel(last)).toBeGreaterThan(170 * DEG);
  });
});
