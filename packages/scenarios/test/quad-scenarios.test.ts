import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import {
  createFlightCore,
  FLIGHT_FLAG_FAILSAFE,
  FLIGHT_FLAG_NO_ALTITUDE,
  FLIGHT_FLAG_NO_HEADING,
  FLIGHT_FLAG_NO_POSITION,
  FLIGHT_FLAG_UNALIGNED,
  FLIGHT_MODE_MISSION,
  FLIGHT_MODE_POSITION,
  SENSOR_FRESH_BARO,
  SENSOR_FRESH_GPS,
  SENSOR_FRESH_MAG,
  type ControlTarget,
  type EstimatorParams,
} from '@dronelab/flight-wasm';
import { defaultQuadParams, geodeticFromNed, hoverCommand, nedFromGeodetic, type Quat, type Vec3 } from '@dronelab/physics';
import {
  dipoleField,
  hmc5883lMagParams,
  idealGpsParams,
  idealImuParams,
  mpu6050ImuParams,
  ms5611BaroParams,
  neoM8GpsParams,
  type GpsParams,
  type ImuParams,
} from '@dronelab/sim-sensors';
import { describe, expect, it } from 'vitest';

import {
  createQuadSim,
  evaluateQuadRun,
  quadHover,
  quadRollRecovery,
  quadSquareMission,
  runQuadScenario,
  tiltErrorRad,
  tiltRad,
  type QuadCriteria,
  type QuadEventAt,
  type QuadSample,
  type QuadScenario,
} from '../src/index';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));

const DEG = Math.PI / 180;
const MOTORS = ['motorFrontLeft', 'motorFrontRight', 'motorRearRight', 'motorRearLeft'] as const;
const run = async (scenario: QuadScenario, schedule: QuadEventAt[] = []) => runQuadScenario(scenario, await createFlightCore(wasm), schedule);
const tickAt = (tS: number) => Math.round(tS / quadHover.controlDtS);
const withImu = (scenario: QuadScenario, params: ImuParams, seed = 0): QuadScenario => ({ ...scenario, imu: { seed, params } });
const setpointAt = (tS: number, target: Partial<ControlTarget>): QuadEventAt => ({
  tick: tickAt(tS),
  event: { kind: 'setpoint', target: { ...quadHover.target, ...target } },
});
const between = (samples: QuadSample[], fromS: number, toS = Number.POSITIVE_INFINITY) => samples.filter((s) => s.tS >= fromS && s.tS <= toS);
const maxTiltErrorRad = (samples: QuadSample[]) => Math.max(...samples.map((s) => tiltErrorRad(s.attitude, s.target)));
const maxYawRateErrorRadS = (samples: QuadSample[]) => Math.max(...samples.map((s) => Math.abs(s.bodyRateRadS.z - s.target.yawRateRadS)));
const aligned = (s: QuadSample) => (s.output.flags & FLIGHT_FLAG_UNALIGNED) === 0;
// The rotation angle between the true tilt and the core's estimate of it, from alignment on.
const maxEstimateErrorRad = (samples: QuadSample[]) => Math.max(...samples.filter(aligned).map((s) => tiltErrorRad(s.attitude, tiltRad(s.output.attitude))));
const passes = { passed: true, failures: [] };

const twoDegS = { x: 2 * DEG, y: 2 * DEG, z: 2 * DEG };
const biased: ImuParams = { ...idealImuParams, gyroBiasRadS: twoDegS };

const origin = { latitudeRad: 0.9, longitudeRad: 0.3, altitudeM: 250 };
const NO_ESTIMATE = FLIGHT_FLAG_NO_ALTITUDE | FLIGHT_FLAG_NO_POSITION;
const distance = (a: Vec3, b: Vec3) => Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);
// Of the body's x axis, from north.
const headingRad = ({ w, x, y, z }: Quat) => Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
const heading: Partial<EstimatorParams> = {
  magKp: 0.5,
  magMinHorizontalUt: 5,
  declinationRad: dipoleField(origin.latitudeRad, origin.longitudeRad).declinationRad,
  magTimeoutS: 0.1,
};
// The starting values of the M4 Decisions, which slice 8 measures and sets: the filter at 2.5 s and
// 5 s, the cascade at the bandwidths there, and compensatedKp as the compensation test has it.
const withNavigation = (scenario: QuadScenario, gps: GpsParams, seed: number, attitude: Partial<EstimatorParams> = {}): QuadScenario => ({
  ...scenario,
  origin,
  imu: { seed, params: mpu6050ImuParams },
  gps: { seed: seed + 1, params: gps },
  baro: { seed: seed + 2, params: ms5611BaroParams },
  mag: { seed: seed + 3, params: hmc5883lMagParams },
  flight: {
    ...scenario.flight,
    attitude: { ...scenario.flight.attitude, ...heading, compensatedKp: 2, ...attitude },
    position: { horizontalTauS: 2.5, verticalTauS: 5, gpsTimeoutS: 0.5, baroTimeoutS: 0.2, accelerationCutoffHz: 2 },
    navigation: {
      positionKp: 0.4,
      velocity: { kp: 1.5, ki: 0.5, kd: 0, iLimit: 3, outLimit: 5 },
      altitudeKp: 0.75,
      climb: { kp: 3, ki: 1, kd: 0, iLimit: 5, outLimit: 6 },
      hoverThrottle: hoverCommand(defaultQuadParams),
      minCollective: 0.1,
      maxSpeedMS: 5,
      maxClimbMS: 2,
      maxDescentMS: 1,
      maxDescentAccelerationMS2: 5,
      maxTiltRad: 35 * DEG,
      headingKp: 2,
      maxYawRateRadS: 1,
      acceptanceRadiusM: 1,
    },
  },
});
const positionAt = (northM: number, eastM: number, upM: number): QuadScenario['target'] => {
  const { latitudeRad, longitudeRad } = geodeticFromNed(origin, { x: northM, y: eastM, z: -upM });
  return { ...quadHover.target, mode: FLIGHT_MODE_POSITION, latitudeRad, longitudeRad, altitudeM: upM, headingRad: 0 };
};

it('hover: released level at the hover throttle, it stays level and does not turn', async () => {
  const samples = await run(quadHover);
  expect(evaluateQuadRun(samples, quadHover.criteria)).toEqual(passes);
  expect(maxTiltErrorRad(samples)).toBeLessThan(1e-9);
  expect(maxYawRateErrorRadS(samples)).toBeLessThan(1e-9);
});

// Measured 4.9 mN; the window is 250 samples, so the first aligned one is tick 249.
it('releases the quad releaseS after its first aligned sample, held still until then, the thrust caught up', async () => {
  const samples = await run(quadRollRecovery);
  const firstAligned = samples.findIndex(aligned);
  const release = samples.findIndex((s) => !s.held);
  expect(firstAligned).toBe(quadRollRecovery.flight.attitude.alignSamples - 1);
  expect(release).toBe(firstAligned + tickAt(quadRollRecovery.releaseS));
  expect(samples.slice(release).every((s) => !s.held)).toBe(true);

  const { positionM, attitude } = quadRollRecovery.initial;
  for (const s of samples.slice(0, release + 1)) {
    expect([s.positionM, s.attitude, s.velocityMS, s.bodyRateRadS]).toEqual([positionM, attitude, { x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0 }]);
  }
  const followed = samples[release - 1]!.output;
  for (const motor of MOTORS) {
    expect(Math.abs(samples[release]!.thrustN[motor] - followed[motor] * quadRollRecovery.vehicle.maxThrustN)).toBeLessThan(0.01);
  }
});

// Held but shaken, so that no window is still: the first full window past the timeout aligns to its
// latest sample and seeds nothing.
it('aligns at the timeout on a window that is never still, seeding no bias', async () => {
  const shaken = withImu(quadHover, { ...idealImuParams, accelSigmaMS2: 0.3, gyroBiasRadS: twoDegS }, 5);
  const { alignSamples, alignTimeoutS } = shaken.flight.attitude;
  const samples = await run(shaken);
  const firstAligned = samples.findIndex(aligned);
  expect(firstAligned).toBe(2 * alignSamples - 1);
  expect(samples[firstAligned]!.tS).toBeGreaterThan(alignTimeoutS);
  expect(samples[firstAligned]!.output.gyroBiasRadS).toEqual({ x: 0, y: 0, z: 0 });
  expect(samples.findIndex((s) => !s.held)).toBe(firstAligned + tickAt(shaken.releaseS));
});

// Measured: within 0.23 deg from 2 s, and the estimate within 0.28 deg of the true tilt while the
// quad accelerates sideways and back.
it('roll recovery: held at 20 deg roll and released, it levels within the criteria', async () => {
  const samples = await run(quadRollRecovery);
  expect(tiltRad(quadRollRecovery.initial.attitude).rollRad).toBeCloseTo(20 * DEG, 12);
  expect(evaluateQuadRun(samples, quadRollRecovery.criteria)).toEqual(passes);
  expect(maxEstimateErrorRad(samples)).toBeLessThan(0.4 * DEG);
});

it('fails the same criteria without rate control', async () => {
  const off = { kp: 0, ki: 0, kd: 0, iLimit: 0, outLimit: 0 };
  const uncontrolled: QuadScenario = { ...quadRollRecovery, flight: { ...quadRollRecovery.flight, rollRate: off, pitchRate: off, yawRate: off } };
  expect(evaluateQuadRun(await run(uncontrolled), uncontrolled.criteria)).toEqual({
    passed: false,
    failures: ['settled tilt error violated at t=2.000 s'],
  });
});

it('is deterministic', async () => {
  expect(await run(quadRollRecovery)).toEqual(await run(quadRollRecovery));
  const noisy = withImu(quadRollRecovery, mpu6050ImuParams, 4);
  expect(await run(noisy)).toEqual(await run(noisy));
});

// Measured over seeds 0 to 19: aligned and released at the same ticks as with an ideal IMU, within
// 0.27 deg of level and 0.03 deg/s of the yaw rate from 2 s, the estimate within 0.31 deg.
it('roll recovery with MPU6050 noise passes for seeds 0 to 19, the estimate within 0.4 deg', async () => {
  const ideal = await run(quadRollRecovery);
  for (let seed = 0; seed < 20; seed++) {
    const samples = await run(withImu(quadRollRecovery, mpu6050ImuParams, seed));
    expect(samples.findIndex((s) => !s.held), `seed ${seed}`).toBe(ideal.findIndex((s) => !s.held));
    expect(evaluateQuadRun(samples, quadRollRecovery.criteria), `seed ${seed}`).toEqual(passes);
    expect(maxEstimateErrorRad(samples), `seed ${seed}`).toBeLessThan(0.4 * DEG);
  }
});

// Tilted, the quad accelerates, and until drag catches up over m / c = 3 s the accelerometer sees
// less tilt than there is: the estimator follows it slowly, the loop holds the estimate at the
// target, and the true tilt runs past it. Measured: 3.8 deg past at worst, 0.2 deg from 30 s.
it('setpoint step: to 10 deg of roll and pitch at 5 s, tracked within 4.5 deg and within 0.3 deg from 30 s', async () => {
  const criteria: QuadCriteria = { ...quadHover.criteria, settledFromS: 6, maxTiltErrorRad: 4.5 * DEG };
  const samples = await run({ ...quadHover, durationS: 40, criteria }, [setpointAt(5, { rollRad: 10 * DEG, pitchRad: 10 * DEG })]);
  expect(evaluateQuadRun(samples, criteria)).toEqual(passes);
  expect(maxTiltErrorRad(between(samples, 6))).toBeGreaterThan(3 * DEG);
  expect(maxTiltErrorRad(between(samples, 30))).toBeLessThan(0.3 * DEG);
  const settled = samples.at(-1)!;
  expect(tiltRad(settled.attitude).rollRad).toBeCloseTo(10 * DEG, 2);
  expect(tiltRad(settled.attitude).pitchRad).toBeCloseTo(10 * DEG, 2);
});

// The yaw integrator winds up while held, so the rate overshoots to 93.5 deg/s after the release.
// Measured: within 0.9 deg/s from 2.5 s and 0.51 deg/s from 3 s.
it('yaw: a 90 deg/s yaw rate target is tracked from 3 s while the tilt stays level', async () => {
  const criteria: QuadCriteria = { ...quadHover.criteria, settledFromS: 3, maxYawRateErrorRadS: 1 * DEG };
  const samples = await run({ ...quadHover, target: { ...quadHover.target, yawRateRadS: 90 * DEG }, criteria });
  expect(evaluateQuadRun(samples, criteria)).toEqual(passes);
  expect(maxTiltErrorRad(samples)).toBeLessThan(1e-9);
  expect(Math.max(...samples.map((s) => s.bodyRateRadS.z))).toBeLessThan(95 * DEG);
  expect(samples.at(-1)!.bodyRateRadS.z).toBeCloseTo(90 * DEG, 4);
});

// A 20 rad/s pitch kick takes the nose to 111.8 deg. Read as yaw, pitch and roll it would be a
// 68 deg pitch facing backwards rolled over, and a loop on those would roll; read as a tilt it
// pitches back. Measured over seeds 0 to 9: roll within 0.11 deg, never more than 0.81 deg past
// level on the way back, within 0.81 deg of level from 6 s, the estimate within 2.3 deg.
it('past vertical: after a pitch kick past 90 deg it pitches back to level without rolling over', async () => {
  const criteria: QuadCriteria = { ...quadHover.criteria, settledFromS: 6, maxTiltErrorRad: 1 * DEG };
  for (let seed = 0; seed < 10; seed++) {
    const samples = await run({ ...withImu(quadHover, mpu6050ImuParams, seed), criteria }, [
      { tick: tickAt(3), event: { kind: 'kick', deltaBodyRateRadS: { x: 0, y: 20, z: 0 } } },
    ]);
    const after = between(samples, 3).map((s) => tiltRad(s.attitude));
    const pitch = after.map((t) => t.pitchRad);
    const peak = pitch.indexOf(Math.max(...pitch));
    expect(pitch[peak], `seed ${seed}`).toBeGreaterThan(100 * DEG);
    expect(pitch[peak], `seed ${seed}`).toBeLessThan(120 * DEG);
    expect(Math.min(...pitch.slice(peak)), `seed ${seed}`).toBeGreaterThan(-1.5 * DEG);
    expect(Math.max(...after.map((t) => Math.abs(t.rollRad))), `seed ${seed}`).toBeLessThan(0.25 * DEG);
    expect(evaluateQuadRun(samples, criteria), `seed ${seed}`).toEqual(passes);
    expect(maxEstimateErrorRad(samples), `seed ${seed}`).toBeLessThan(3 * DEG);
  }
});

// Measured: the run moves by at most 0.07 mm from the unbiased one.
it('seeds a +2 deg/s gyro bias on x, y and z present from the start at alignment, and flies as without it', async () => {
  const samples = await run(withImu(quadRollRecovery, biased));
  const firstAligned = samples.find(aligned)!;
  // The window's float32 mean.
  for (const axis of ['x', 'y', 'z'] as const) expect(firstAligned.output.gyroBiasRadS[axis]).toBeCloseTo(2 * DEG, 6);

  const unbiased = await run(quadRollRecovery);
  for (const [k, s] of samples.entries()) {
    const u = unbiased[k]!;
    expect(tiltErrorRad(s.attitude, tiltRad(u.attitude))).toBeLessThan(0.001 * DEG);
    expect(Math.abs(s.bodyRateRadS.z - u.bodyRateRadS.z)).toBeLessThan(0.001 * DEG);
    expect(Math.hypot(s.positionM.x - u.positionM.x, s.positionM.y - u.positionM.y, s.positionM.z - u.positionM.z)).toBeLessThan(1e-4);
  }
  expect(evaluateQuadRun(samples, quadRollRecovery.criteria)).toEqual(passes);
});

// The rate loops hold the biased gyro at the setpoint, so the quad turns at -2 deg/s on every
// axis. The estimate turns with the gyro and the accelerometer pulls it back only through kp = 0.12
// against the drag lag, so on x and y the tilt runs to 21.5 deg before the integral term learns
// the bias, over tens of seconds. Level, the correction has no z component: z is never learned and
// the heading turns at the bias. Measured: 7.8 deg from 60 s, 3.8 deg from 85 s, and x and y
// learned to 1.67 and 2.06 deg/s by 90 s.
it('a +2 deg/s gyro bias switched on mid-run shows as a tilt error the integral term removes slowly, and as a turn on z', async () => {
  const samples = await run({ ...quadRollRecovery, durationS: 90 }, [{ tick: tickAt(5), event: { kind: 'imu', params: biased } }]);
  expect(maxTiltErrorRad(between(samples, 2, 5))).toBeLessThan(0.5 * DEG);
  const peak = maxTiltErrorRad(samples);
  expect(peak).toBeGreaterThan(15 * DEG);
  expect(peak).toBeLessThan(25 * DEG);
  expect(maxTiltErrorRad(between(samples, 60))).toBeLessThan(9 * DEG);
  expect(maxTiltErrorRad(between(samples, 85))).toBeLessThan(4.5 * DEG);

  const learned = samples.at(-1)!.output.gyroBiasRadS;
  expect(learned.x).toBeGreaterThan(1.5 * DEG);
  expect(learned.y).toBeGreaterThan(1.5 * DEG);
  expect(Math.max(...samples.map((s) => Math.abs(s.output.gyroBiasRadS.z)))).toBeLessThan(0.001 * DEG);
  for (const s of between(samples, 10)) expect(s.bodyRateRadS.z).toBeCloseTo(-2 * DEG, 3);

  expect(evaluateQuadRun(samples, quadRollRecovery.criteria)).toEqual({
    passed: false,
    failures: ['settled tilt error violated at t=5.178 s', 'settled yaw rate error violated at t=5.056 s'],
  });
});

// The pivot's estimator gains on the quad: kp = 2, ki = 1 put the tilt error's poles at
// +0.063 +- 0.85j, so it swings on. Measured: every 5 s window from 10 s to 60 s reaches 27 deg;
// the quad's gains are within 0.15 deg from 30 s.
it('the pivot estimator gains on the quad: after a roll step the tilt never settles, as the quad gains do', async () => {
  const pivotGains = { ...quadHover.flight, attitude: { ...quadHover.flight.attitude, kp: 2, ki: 1 } };
  const criteria: QuadCriteria = { ...quadHover.criteria, settledFromS: 30 };
  const step = [setpointAt(2, { rollRad: 10 * DEG })];
  const pivot = await run({ ...quadHover, durationS: 60, flight: pivotGains, criteria }, step);
  for (let fromS = 10; fromS < 60; fromS += 5) {
    expect(maxTiltErrorRad(between(pivot, fromS, fromS + 5)), `from ${fromS} s`).toBeGreaterThan(20 * DEG);
  }
  expect(evaluateQuadRun(pivot, criteria).passed).toBe(false);

  const quad = await run({ ...quadHover, durationS: 60, criteria }, step);
  expect(evaluateQuadRun(quad, criteria)).toEqual(passes);
  expect(maxTiltErrorRad(between(quad, 30))).toBeLessThan(0.3 * DEG);
});

// angleFlightParams leaves the magnetometer and the position estimate off, so a quad that has the
// sensors still flies on M3's heading, here a turn off the true one that any field would correct,
// and makes no estimate.
it('the M3 flight params take no heading, position or altitude from the sensors the scenario has', async () => {
  const turned: QuadScenario = { ...quadHover, durationS: 2, initial: { ...quadHover.initial, attitude: { w: Math.cos(0.5), x: 0, y: 0, z: Math.sin(0.5) } } };
  const plain = await run(turned);
  const withSensors = await run({
    ...turned,
    origin,
    gps: { seed: 1, params: neoM8GpsParams },
    baro: { seed: 2, params: ms5611BaroParams },
    mag: { seed: 4, params: hmc5883lMagParams },
  });
  expect(withSensors.some((s) => s.sensors.fresh === (SENSOR_FRESH_GPS | SENSOR_FRESH_BARO | SENSOR_FRESH_MAG))).toBe(true);
  const none = FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE;
  expect(withSensors.every((s) => (s.output.flags & none) === none)).toBe(true);
  expect(withSensors.map((s) => s.output)).toEqual(plain.map((s) => s.output));
});

// With a heading but no GPS acceleration, the accelerometer correction falls back to kp, whatever
// compensatedKp is: the level hold through a GPS outage runs on it. Measured: the quad's gains
// within 0.15 deg from 30 s, the pivot's still past 19 deg in every 5 s window.
it('with a heading and no GPS acceleration the correction runs on kp: the quad gains settle, the pivot gains do not', async () => {
  const criteria: QuadCriteria = { ...quadHover.criteria, settledFromS: 30 };
  const step = [setpointAt(2, { rollRad: 10 * DEG })];
  const withHeading = (attitude: Partial<EstimatorParams>): QuadScenario => ({
    ...quadHover,
    durationS: 60,
    origin,
    mag: { seed: 4, params: hmc5883lMagParams },
    flight: {
      ...quadHover.flight,
      attitude: { ...quadHover.flight.attitude, ...heading, ...attitude },
    },
    criteria,
  });

  const quad = await run(withHeading({ compensatedKp: 2 }), step);
  expect(quad.filter(aligned).every((s) => (s.output.flags & FLIGHT_FLAG_NO_HEADING) === 0)).toBe(true);
  expect(evaluateQuadRun(quad, criteria)).toEqual(passes);
  expect(maxTiltErrorRad(between(quad, 30))).toBeLessThan(0.3 * DEG);

  // Tilted that far off, the field's horizontal part as the estimate sees it now and then falls under
  // the minimum, so the heading comes and goes; with or without it the correction runs on kp.
  const pivot = await run(withHeading({ kp: 2, ki: 1, compensatedKp: 0.12 }), step);
  for (let fromS = 10; fromS < 60; fromS += 5) {
    expect(maxTiltErrorRad(between(pivot, fromS, fromS + 5)), `from ${fromS} s`).toBeGreaterThan(15 * DEG);
  }
  expect(evaluateQuadRun(pivot, criteria).passed).toBe(false);
});

// compensatedKp = 0 keeps the GPS acceleration out of the attitude estimate, so the position estimate
// could reach the motors only through the cascade, which ANGLE does not run. The roll step carries
// the quad 15 m east and 0.8 m down; the estimate is off by what the attitude estimate's drag lag
// makes of the accelerometer. Measured over seeds 0 to 4: within 0.38 m and 0.47 m/s.
it('in ANGLE, the position estimate changes nothing the motors see, and follows the quad', async () => {
  for (let seed = 0; seed < 5; seed++) {
    const scenario = withNavigation(quadHover, idealGpsParams, seed, { compensatedKp: 0 });
    const step = [setpointAt(2, { rollRad: 5 * DEG })];
    const on = await run(scenario, step);
    const off = await run({ ...scenario, flight: { ...scenario.flight, position: quadHover.flight.position } }, step);
    const flown = (samples: QuadSample[]) => samples.map((s) => [s.positionM, s.attitude, MOTORS.map((motor) => s.output[motor])]);
    expect(flown(on), `seed ${seed}`).toEqual(flown(off));
    expect(off.every((s) => (s.output.flags & NO_ESTIMATE) === NO_ESTIMATE)).toBe(true);

    // The reference is the window's mean, home the first fix after it, at tick 250.
    const firstAligned = on.findIndex(aligned);
    expect(on.findIndex((s) => (s.output.flags & FLIGHT_FLAG_NO_ALTITUDE) === 0)).toBe(firstAligned);
    expect(on.findIndex((s) => (s.output.flags & FLIGHT_FLAG_NO_POSITION) === 0)).toBe(250);
    const estimated = on.slice(250);
    expect(estimated.every((s) => (s.output.flags & NO_ESTIMATE) === 0)).toBe(true);
    expect(estimated[0]!.output.homeLatitudeRad).toBeCloseTo(origin.latitudeRad, 8);
    expect(estimated[0]!.output.homeLongitudeRad).toBeCloseTo(origin.longitudeRad, 8);
    expect(on.at(-1)!.positionM.y).toBeGreaterThan(10);
    expect(Math.max(...estimated.map((s) => distance(s.output.positionM, s.positionM))), `seed ${seed}`).toBeLessThan(0.5);
    expect(Math.max(...estimated.map((s) => distance(s.output.velocityMS, s.velocityMS))), `seed ${seed}`).toBeLessThan(0.6);
  }
});

const flyingOn = (samples: QuadSample[]) => samples.filter((s) => !s.held).every((s) => (s.output.flags & (NO_ESTIMATE | FLIGHT_FLAG_NO_HEADING | FLIGHT_FLAG_FAILSAFE)) === 0);

// With an ideal GPS only the estimate's own error is left. Measured over seeds 0 to 9: within 0.11 m
// from 15 s, 0.019 m horizontally and 0.035 m vertically from 20 s, never more than 0.035 m past the
// target on any axis, the heading within 0.34 deg of north.
it('POSITION flies to a target 5 m north, 3 m east and 2 m up on the estimate the core makes, and holds it', async () => {
  const target = { x: 5, y: 3, z: -2 };
  for (let seed = 0; seed < 10; seed++) {
    const samples = await run({ ...withNavigation(quadHover, idealGpsParams, seed), durationS: 30, target: positionAt(5, 3, 2) });
    expect(flyingOn(samples), `seed ${seed}`).toBe(true);
    const off = ({ positionM: p }: QuadSample) => ({ x: p.x - target.x, y: p.y - target.y, z: p.z - target.z });
    expect(Math.max(...between(samples, 15).map((s) => distance(s.positionM, target))), `seed ${seed}`).toBeLessThan(0.2);
    expect(Math.max(...between(samples, 20).map((s) => Math.hypot(off(s).x, off(s).y))), `seed ${seed}`).toBeLessThan(0.05);
    expect(Math.max(...between(samples, 20).map((s) => Math.abs(off(s).z))), `seed ${seed}`).toBeLessThan(0.06);
    expect(Math.max(...samples.map((s) => Math.max(off(s).x, off(s).y, -off(s).z))), `seed ${seed}`).toBeLessThan(0.06);
    expect(Math.max(...between(samples, 1).map((s) => Math.abs(headingRad(s.attitude)))), `seed ${seed}`).toBeLessThan(0.5 * DEG);
  }
});

// The quad flies to where the GPS puts the target, so it is off by the GPS's error at the time, about
// 2.1 m per axis wandering over a minute. Measured over seeds 0 to 9: within 6.9 m horizontally and
// 0.27 m vertically from 10 s, 0.11 m vertically from 15 s, then at most 1.1 m/s and 5.8 deg of tilt.
it('POSITION flies 20 m north and 5 m up and holds there in the noise of the sim GPS, barometer and magnetometer', async () => {
  const target = { x: 20, y: 0, z: -5 };
  for (let seed = 0; seed < 10; seed++) {
    const samples = await run({ ...withNavigation(quadHover, neoM8GpsParams, seed), durationS: 30, target: positionAt(20, 0, 5) });
    expect(flyingOn(samples), `seed ${seed}`).toBe(true);
    const [from10, from15] = [between(samples, 10), between(samples, 15)];
    expect(Math.max(...from10.map((s) => Math.hypot(s.positionM.x - target.x, s.positionM.y - target.y))), `seed ${seed}`).toBeLessThan(8);
    expect(Math.max(...from10.map((s) => Math.abs(s.positionM.z - target.z))), `seed ${seed}`).toBeLessThan(0.4);
    expect(Math.max(...from15.map((s) => Math.abs(s.positionM.z - target.z))), `seed ${seed}`).toBeLessThan(0.15);
    expect(Math.max(...from15.map((s) => Math.hypot(s.velocityMS.x, s.velocityMS.y))), `seed ${seed}`).toBeLessThan(1.5);
    expect(Math.max(...from15.map((s) => tiltErrorRad(s.attitude, { rollRad: 0, pitchRad: 0 }))), `seed ${seed}`).toBeLessThan(8 * DEG);
  }
});

it('reproduces a live session, given setpoints, retuned, kicked and given a gyro bias mid-run, from its event log', async () => {
  const core = await createFlightCore(wasm);
  const scenario = withImu(quadHover, mpu6050ImuParams, 2);
  const live = createQuadSim(scenario, core);
  const stepTo = (tS: number) => {
    while (live.tick < tickAt(tS)) live.step();
  };

  // A kick while held does nothing, but stays in the log.
  live.apply({ kind: 'kick', deltaBodyRateRadS: { x: 5, y: 0, z: 0 } });
  stepTo(1);
  live.apply({ kind: 'setpoint', target: { ...quadHover.target, rollRad: 5 * DEG, yawRateRadS: 30 * DEG } });
  stepTo(2);
  live.apply({ kind: 'kick', deltaBodyRateRadS: { x: -2, y: 1, z: 3 } });
  stepTo(2.5);
  live.apply({ kind: 'params', flight: { ...quadHover.flight, angleKp: 4, rollRate: { ...quadHover.flight.rollRate, kd: 0.001 } } });
  stepTo(3);
  live.apply({ kind: 'imu', params: { ...mpu6050ImuParams, gyroBiasRadS: { x: 0, y: -1 * DEG, z: 0 } } });
  while (!live.done) live.step();
  const recorded = [...live.samples];

  expect(live.events).toHaveLength(5);
  expect(recorded).not.toEqual(await run(scenario));
  // Same core: the replay also proves reset clears what the run built up.
  expect(runQuadScenario(scenario, core, live.events)).toEqual(recorded);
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

  it('reads all three navigation sensors and flies the mission: each waypoint in turn, ending within the radius of the last', async () => {
    const samples = await run(quadSquareMission);
    const fresh = samples.reduce((bits, s) => bits | s.sensors.fresh, 0);
    expect(fresh).toBe(SENSOR_FRESH_GPS | SENSOR_FRESH_BARO | SENSOR_FRESH_MAG);
    const indices = samples.map((s) => s.output.missionIndex);
    expect(indices.filter((index, k) => k === 0 || index !== indices[k - 1])).toEqual([0, 1, 2, 3]);
    expect(evaluateQuadRun(samples, quadSquareMission.criteria)).toEqual(passes);

    // Where the core flies it: from home, the first fix after alignment.
    const { output, positionM } = samples.at(-1)!;
    const home = { latitudeRad: output.homeLatitudeRad, longitudeRad: output.homeLongitudeRad, altitudeM: origin.altitudeM };
    const last = quadSquareMission.mission!.at(-1)!;
    const fromHome = nedFromGeodetic(home, { ...last, altitudeM: origin.altitudeM });
    const radiusM = quadSquareMission.flight.navigation.acceptanceRadiusM;
    expect(Math.hypot(output.positionM.x - fromHome.x, output.positionM.y - fromHome.y, -output.positionM.z - last.altitudeM)).toBeLessThan(radiusM);
    // The truth is off by what the GPS is: loosely, within three of its drift's sigmas.
    const truth = nedFromGeodetic(origin, { ...last, altitudeM: origin.altitudeM });
    expect(Math.hypot(positionM.x - truth.x, positionM.y - truth.y)).toBeLessThan(3 * neoM8GpsParams.driftSigmaM);
    expect(Math.abs(-positionM.z - last.altitudeM)).toBeLessThan(radiusM);
  });
});
