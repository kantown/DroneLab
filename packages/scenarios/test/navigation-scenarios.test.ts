import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import {
  createFlightCore,
  FLIGHT_FLAG_NO_ALTITUDE,
  FLIGHT_FLAG_NO_HEADING,
  FLIGHT_FLAG_NO_POSITION,
  FLIGHT_MODE_MISSION,
  SENSOR_FRESH_BARO,
  SENSOR_FRESH_GPS,
  SENSOR_FRESH_MAG,
} from '@dronelab/flight-wasm';
import { nedFromGeodetic, type Vec3 } from '@dronelab/physics';
import { dipoleField, hmc5883lMagParams, mpu6050ImuParams, ms5611BaroParams, neoM8GpsParams } from '@dronelab/sim-sensors';
import { describe, expect, it } from 'vitest';

import {
  evaluateQuadRun,
  quadAltitudeStep,
  quadAltitudeStepSchedule,
  quadCompassOutage,
  quadCompassOutageSchedule,
  quadFastLeg,
  quadGpsOutage,
  quadGpsOutageSchedule,
  quadLongGpsOutage,
  quadLongGpsOutageSchedule,
  quadPositionHold,
  quadSquareMission,
  quadUncalibratedCompass,
  runQuadScenario,
  tiltErrorRad,
  tiltRad,
  type QuadEventAt,
  type QuadSample,
  type QuadScenario,
  type QuadTarget,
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
});
const run = (scenario: QuadScenario, schedule: readonly QuadEventAt[] = []) => runQuadScenario(scenario, core, schedule);
const between = (samples: QuadSample[], fromS: number, toS = Number.POSITIVE_INFINITY) => samples.filter((s) => s.tS >= fromS && s.tS <= toS);
const most = (values: number[]) => values.reduce((a, b) => Math.max(a, b), Number.NEGATIVE_INFINITY);
const least = (values: number[]) => values.reduce((a, b) => Math.min(a, b), Number.POSITIVE_INFINITY);
const flagged = (flag: number) => (s: QuadSample) => (s.output.flags & flag) !== 0;
const offLevel = (s: QuadSample) => tiltErrorRad(s.attitude, { rollRad: 0, pitchRad: 0 });
const estimateErrorRad = (s: QuadSample) => tiltErrorRad(s.attitude, tiltRad(s.output.attitude));
const horizontalM = (a: Vec3, b: Vec3) => Math.hypot(a.x - b.x, a.y - b.y);
// The core's own error: its estimate against the target, both from home.
const offTarget = (s: QuadSample, { latitudeRad, longitudeRad }: Pick<QuadTarget, 'latitudeRad' | 'longitudeRad'>) => {
  const home = { latitudeRad: s.output.homeLatitudeRad, longitudeRad: s.output.homeLongitudeRad, altitudeM: 0 };
  return horizontalM(s.output.positionM, nedFromGeodetic(home, { latitudeRad, longitudeRad, altitudeM: 0 }));
};
// How far the quad goes from where it was at fromS, until toS.
const driftM = (samples: QuadSample[], fromS: number, toS: number) => {
  const start = samples.find((s) => s.tS >= fromS)!.positionM;
  return most(between(samples, fromS, toS).map((s) => horizontalM(s.positionM, start)));
};
const firstS = (samples: QuadSample[], fromS: number, ok: (s: QuadSample) => boolean) => samples.find((s) => s.tS >= fromS && ok(s))!.tS;
const lastS = (samples: QuadSample[], ok: (s: QuadSample) => boolean) => [...samples].reverse().find(ok)!.tS;
const NO_ESTIMATE = FLIGHT_FLAG_NO_POSITION | FLIGHT_FLAG_NO_ALTITUDE | FLIGHT_FLAG_NO_HEADING;

// Each scenario's comment gives the worst of seeds 0 to 9 against its bounds.

it('flies every navigation scenario on the noise of the parts the quad carries', () => {
  const scenarios = [quadPositionHold, quadAltitudeStep, quadSquareMission, quadGpsOutage, quadCompassOutage, quadLongGpsOutage, quadUncalibratedCompass, quadFastLeg];
  for (const { name, imu, gps, baro, mag } of scenarios) {
    expect([imu.params, gps!.params, baro!.params], name).toEqual([mpu6050ImuParams, neoM8GpsParams, ms5611BaroParams]);
    expect(mag!.params.sigmaUt, name).toBe(hmc5883lMagParams.sigmaUt);
  }
});

it('position hold: in the GPS noise it holds within 3.5 sigmas of the GPS drift of the target and 0.15 m of its altitude', () => {
  for (const seed of SEEDS) {
    const scenario = reseeded(quadPositionHold, seed);
    const samples = run(scenario);
    expect(evaluateQuadRun(samples, scenario.criteria, scenario), `seed ${seed}`).toEqual(passes);
    expect(samples.some((s) => !s.held && flagged(NO_ESTIMATE)(s)), `seed ${seed}`).toBe(false);
  }
});

it('altitude step: 5 m up in ALTITUDE, climbing near the limit and never past it, then held', () => {
  for (const seed of SEEDS) {
    const scenario = reseeded(quadAltitudeStep, seed);
    const samples = run(scenario, quadAltitudeStepSchedule);
    expect(evaluateQuadRun(samples, scenario.criteria, scenario), `seed ${seed}`).toEqual(passes);
    const upM = (s: QuadSample) => -s.positionM.z;
    expect(upM(samples.at(-1)!) - upM(samples.find((s) => s.tS >= 5)!), `seed ${seed}`).toBeCloseTo(5, 1);
    expect(most(samples.map((s) => -s.velocityMS.z)), `seed ${seed}`).toBeGreaterThan(1.7);
    expect(most(samples.map((s) => Math.hypot(s.positionM.x, s.positionM.y))), `seed ${seed}`).toBeLessThan(1);
  }
});

describe('square mission', () => {
  const origin = quadSquareMission.origin!;

  it('is four waypoints 20 m apart, 5 m above home, flown in MISSION, told the declination at its origin', () => {
    const corners = quadSquareMission.mission!.map((w) => nedFromGeodetic(origin, { ...w, altitudeM: origin.altitudeM }));
    expect(corners.map(({ x, y }) => [x, y])).toEqual(
      [
        [20, 0],
        [20, 20],
        [0, 20],
        [0, 0],
      ].map(([x, y]) => [expect.closeTo(x!, 6), expect.closeTo(y!, 6)]),
    );
    expect(quadSquareMission.mission!.every((w) => w.altitudeM === 5)).toBe(true);
    expect(quadSquareMission.target.mode).toBe(FLIGHT_MODE_MISSION);
    expect(quadSquareMission.flight.attitude.declinationRad).toBe(dipoleField(origin.latitudeRad, origin.longitudeRad).declinationRad);
  });

  it('reads all three navigation sensors and flies each waypoint in turn within its time and overshoot, ending within the radius of the last', () => {
    for (const seed of SEEDS) {
      const scenario = reseeded(quadSquareMission, seed);
      const samples = run(scenario);
      expect(samples.reduce((bits, s) => bits | s.sensors.fresh, 0)).toBe(SENSOR_FRESH_GPS | SENSOR_FRESH_BARO | SENSOR_FRESH_MAG);
      const indices = samples.map((s) => s.output.missionIndex);
      expect(indices.filter((index, k) => k === 0 || index !== indices[k - 1]), `seed ${seed}`).toEqual([0, 1, 2, 3]);
      expect(evaluateQuadRun(samples, scenario.criteria, scenario), `seed ${seed}`).toEqual(passes);

      // The truth is off by what the GPS is: loosely, within three of its drift's sigmas.
      const { positionM } = samples.at(-1)!;
      const last = scenario.mission!.at(-1)!;
      const truth = nedFromGeodetic(origin, { ...last, altitudeM: origin.altitudeM });
      expect(horizontalM(positionM, truth), `seed ${seed}`).toBeLessThan(3 * neoM8GpsParams.driftSigmaM);
      expect(Math.abs(-positionM.z - last.altitudeM), `seed ${seed}`).toBeLessThan(scenario.flight.navigation.acceptanceRadiusM);
    }
  });
});

it('GPS outage: 2 s without fixes, it holds level at its altitude, drifts within 1.5 m and flies back', () => {
  for (const seed of SEEDS) {
    const scenario = reseeded(quadGpsOutage, seed);
    const samples = run(scenario, quadGpsOutageSchedule);
    expect(evaluateQuadRun(samples, scenario.criteria, scenario), `seed ${seed}`).toEqual(passes);
    const noPosition = flagged(FLIGHT_FLAG_NO_POSITION);
    expect(firstS(samples, 1, noPosition), `seed ${seed}`).toBeCloseTo(20.4, 2);
    expect(lastS(samples, noPosition), `seed ${seed}`).toBeLessThan(22.01);
    expect(driftM(samples, 20, 22), `seed ${seed}`).toBeLessThan(1.5);
    expect(most(between(samples, 27).map((s) => offTarget(s, scenario.target))), `seed ${seed}`).toBeLessThan(2);
  }
});

it('compass outage: 10 s without a field, past the timeout it holds level with a yaw rate of 0, and flies back once the field does', () => {
  for (const seed of SEEDS) {
    const scenario = reseeded(quadCompassOutage, seed);
    const samples = run(scenario, quadCompassOutageSchedule);
    expect(evaluateQuadRun(samples, scenario.criteria, scenario), `seed ${seed}`).toEqual(passes);
    const noHeading = flagged(FLIGHT_FLAG_NO_HEADING);
    const fromS = firstS(samples, 1, noHeading);
    expect(fromS, `seed ${seed}`).toBeCloseTo(20.09, 2);
    expect(lastS(samples, noHeading), `seed ${seed}`).toBeLessThan(30.01);
    const lost = between(samples, fromS + 0.5, 29.99);
    expect(lost.every(noHeading), `seed ${seed}`).toBe(true);
    expect(most(lost.map(offLevel)), `seed ${seed}`).toBeLessThan(0.6 * DEG);
    expect(most(lost.map((s) => Math.abs(s.bodyRateRadS.z))), `seed ${seed}`).toBeLessThan(0.25 * DEG);
    expect(driftM(samples, 20, 30), `seed ${seed}`).toBeLessThan(2);
    expect(most(between(samples, 35).map((s) => offTarget(s, scenario.target))), `seed ${seed}`).toBeLessThan(2);
  }
});

it('long GPS outage: 60 s without fixes, it holds level on the fallback estimator gains, the tilt estimate within 0.75 deg', () => {
  for (const seed of SEEDS) {
    const scenario = reseeded(quadLongGpsOutage, seed);
    const samples = run(scenario, quadLongGpsOutageSchedule);
    expect(evaluateQuadRun(samples, scenario.criteria, scenario), `seed ${seed}`).toEqual(passes);
    const noPosition = flagged(FLIGHT_FLAG_NO_POSITION);
    expect(firstS(samples, 1, noPosition), `seed ${seed}`).toBeCloseTo(20.4, 2);
    expect(lastS(samples, noPosition), `seed ${seed}`).toBeLessThan(80.01);
    const lost = between(samples, 21, 80);
    expect(most(lost.map(offLevel)), `seed ${seed}`).toBeLessThan(0.75 * DEG);
    expect(most(lost.map(estimateErrorRad)), `seed ${seed}`).toBeLessThan(0.75 * DEG);
    expect(driftM(samples, 20, 80), `seed ${seed}`).toBeLessThan(3);
  }
});

it('uncalibrated compass: the hold circles the target, from 150 s 12 to 50 m out, and does not pass', () => {
  for (const seed of SEEDS) {
    const scenario = reseeded(quadUncalibratedCompass, seed);
    const samples = run(scenario);
    expect(evaluateQuadRun(samples, scenario.criteria, scenario).failures, `seed ${seed}`).toContainEqual(
      expect.stringMatching(/^settled position error violated/),
    );
    const circling = between(samples, 150);
    const radii = circling.map((s) => offTarget(s, scenario.target));
    expect(least(radii), `seed ${seed}`).toBeGreaterThan(12);
    expect(most(radii), `seed ${seed}`).toBeLessThan(50);
    expect(most(circling.map((s) => Math.hypot(s.velocityMS.x, s.velocityMS.y))), `seed ${seed}`).toBeLessThan(16);

    // Turns of the estimate about the target, seen from above.
    const bearing = (s: QuadSample) => {
      const home = { latitudeRad: s.output.homeLatitudeRad, longitudeRad: s.output.homeLongitudeRad, altitudeM: 0 };
      const target = nedFromGeodetic(home, { ...scenario.target, altitudeM: 0 });
      return Math.atan2(s.output.positionM.y - target.y, s.output.positionM.x - target.x);
    };
    const turns = circling.slice(1).reduce((sum, s, k) => {
      const step = bearing(s) - bearing(circling[k]!);
      return sum + Math.atan2(Math.sin(step), Math.cos(step));
    }, 0);
    expect(Math.abs(turns) / (2 * Math.PI), `seed ${seed}`).toBeGreaterThan(1.2);
  }
});

it('acceleration compensation: on a fast leg the tilt estimate stays within 0.75 deg with it, and runs past 5 deg without it', () => {
  const uncompensated = { ...quadFastLeg.flight, attitude: { ...quadFastLeg.flight.attitude, compensatedKp: 0 } };
  for (const seed of SEEDS) {
    const scenario = reseeded(quadFastLeg, seed);
    const samples = run(scenario);
    expect(evaluateQuadRun(samples, scenario.criteria, scenario), `seed ${seed}`).toEqual(passes);
    expect(most(samples.map((s) => Math.hypot(s.velocityMS.x, s.velocityMS.y))), `seed ${seed}`).toBeGreaterThan(9.5);

    const without = run({ ...scenario, flight: uncompensated });
    expect(evaluateQuadRun(without, scenario.criteria, scenario).failures, `seed ${seed}`).toContainEqual(
      expect.stringMatching(/^settled estimate error violated/),
    );
    expect(most(between(without, 2).map(estimateErrorRad)), `seed ${seed}`).toBeGreaterThan(5 * DEG);
  }
});
