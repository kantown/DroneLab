import { readFile } from 'node:fs/promises';
import { beforeEach, describe, expect, it } from 'vitest';

import {
  createFlightCore,
  FLIGHT_FLAG_FAILSAFE,
  FLIGHT_FLAG_NO_ALTITUDE,
  FLIGHT_FLAG_NO_HEADING,
  FLIGHT_FLAG_NO_POSITION,
  FLIGHT_FLAG_UNALIGNED,
  FLIGHT_MISSION_CAPACITY,
  FLIGHT_MODE_ALTITUDE,
  FLIGHT_MODE_ANGLE,
  FLIGHT_MODE_MISSION,
  FLIGHT_MODE_POSITION,
  CONTRACT_HASH,
  CONTRACT_SCHEMA,
  layoutTable,
  MESSAGES,
  SENSOR_FRESH_BARO,
  SENSOR_FRESH_GPS,
  SENSOR_FRESH_MAG,
  valuesTable,
  type ControlTarget,
  type FlightCore,
  type FlightParams,
  type PidParams,
  type SensorFrame,
  type Waypoint,
} from '../src/index';

const wasm = await readFile(new URL('../wasm/flight_core.wasm', import.meta.url));
// The params leave the position estimate off, so outside its own test nothing makes one.
const NO_ESTIMATE = FLIGHT_FLAG_NO_ALTITUDE | FLIGHT_FLAG_NO_POSITION;

const G_MS2 = 9.80665;
const DT = 0.002;
const ZERO = { x: 0, y: 0, z: 0 };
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
    magKp: 0,
    magMinHorizontalUt: 0,
    declinationRad: 0,
    magOffsetUt: ZERO,
    magTimeoutS: 0,
    compensatedKp: 0,
  },
  position: { horizontalTauS: 0, verticalTauS: 0, gpsTimeoutS: 0, baroTimeoutS: 0, accelerationCutoffHz: 0 },
  navigation: {
    positionKp: 0,
    velocity: noGains,
    altitudeKp: 0,
    climb: noGains,
    hoverThrottle: 0,
    minCollective: 0,
    maxSpeedMS: 0,
    maxClimbMS: 0,
    maxDescentMS: 0,
    maxDescentAccelerationMS2: 0,
    maxTiltRad: 0,
    headingKp: 0,
    maxYawRateRadS: 0,
    acceptanceRadiusM: 0,
  },
};
const imu = (gyroRadS: SensorFrame['gyroRadS'], accelMS2: SensorFrame['accelMS2']): SensorFrame => ({
  gyroRadS,
  accelMS2,
  magUt: ZERO,
  pressurePa: 0,
  gps: { latitudeBam: 0, longitudeBam: 0, velocityMS: ZERO },
  fresh: 0,
});
const level = (gyro = ZERO): SensorFrame => imu(gyro, { x: 0, y: 0, z: -G_MS2 });
// What an ideal IMU reads at rest rolled right by this much.
const rolled = (rad: number): SensorFrame => imu(ZERO, { x: 0, y: -G_MS2 * Math.sin(rad), z: -G_MS2 * Math.cos(rad) });
const hover: ControlTarget = {
  rollRad: 0,
  pitchRad: 0,
  yawRateRadS: 0,
  throttle: 0.5,
  mode: FLIGHT_MODE_ANGLE,
  climbRateMS: 0,
  latitudeBam: 0,
  longitudeBam: 0,
  altitudeM: 0,
  headingRad: 0,
};

let core: FlightCore;

beforeEach(async () => {
  core = await createFlightCore(wasm);
  core.setParams(params);
});

it('C struct layout matches the generated TS layout', () => {
  expect(core.layout()).toEqual(layoutTable());
});

it('C flag, enum and constant values match the generated TS ones', () => {
  expect(core.values()).toEqual(valuesTable());
});

it('C message table, description and hash match the generated TS ones', () => {
  expect(core.messages()).toEqual(MESSAGES.flatMap((m) => [m.type, m.size, m.itemSize, m.maxItems, m.reserved ? 1 : 0]));
  expect(core.schema()).toEqual(new TextEncoder().encode(CONTRACT_SCHEMA));
  expect(core.contractHash()).toBe(CONTRACT_HASH);
});

it('reads an i32 TS writes as signed', () => {
  // Read unsigned, the south pole would be past the north one and refused.
  expect(core.loadMission([{ latitudeBam: -(2 ** 30), longitudeBam: -1, altitudeM: 0 }], 0)).toBe(true);
  expect(core.loadMission([{ latitudeBam: -(2 ** 30) - 1, longitudeBam: -1, altitudeM: 0 }], 0)).toBe(false);
});

it('fails safe in a mode it does not fly, at the last collective whatever the throttle', () => {
  core.update(level(), { ...hover, throttle: 0.6 }, DT);
  for (const mode of [4, 0xffffffff]) {
    expect(core.update(level(), { ...hover, mode: mode as ControlTarget['mode'], throttle: 1 }, DT)).toMatchObject({
      flags: FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE,
      motorFrontLeft: expect.closeTo(0.6, 6),
      collective: expect.closeTo(0.6, 6),
    });
  }
});

it('flies altitude, position and mission, level at the hover throttle without an altitude estimate', () => {
  core.setParams({ ...params, navigation: { ...params.navigation, hoverThrottle: 0.45 } });
  core.update(level(), hover, DT);
  for (const mode of [FLIGHT_MODE_ALTITUDE, FLIGHT_MODE_POSITION, FLIGHT_MODE_MISSION] as const) {
    expect(core.update(level(), { ...hover, mode, rollRad: 0.3, throttle: 1 }, DT)).toMatchObject({
      flags: FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE,
      tiltTargetRollRad: 0,
      motorFrontLeft: expect.closeTo(0.45, 6),
      collective: expect.closeTo(0.45, 6),
    });
  }
  expect(core.update(level(), { ...hover, mode: FLIGHT_MODE_POSITION, latitudeBam: 2 ** 30 + 1 }, DT).flags).toBe(
    FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE,
  );
});

it('flies a mission from the index it carries, which stays without a position to judge it by', () => {
  core.setParams({ ...params, navigation: { ...params.navigation, hoverThrottle: 0.45 } });
  core.update(level(), hover, DT);
  const route: Waypoint[] = [
    { latitudeBam: 1000, longitudeBam: -2000, altitudeM: 3 },
    { latitudeBam: 0, longitudeBam: 0, altitudeM: 0 },
  ];
  expect(core.loadMission(route, 0)).toBe(true);
  const mission: ControlTarget = { ...hover, mode: FLIGHT_MODE_MISSION, rollRad: Number.NaN, throttle: 1 };
  expect(core.update(level(), mission, DT)).toMatchObject({
    flags: FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE,
    missionIndex: 0,
    collective: expect.closeTo(0.45, 6),
  });
  expect(core.loadMission(route, 1)).toBe(true);
  expect(core.update(level(), mission, DT)).toMatchObject({ flags: FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, missionIndex: 1 });
});

it('with the position estimate off, ignores a fresh barometer and GPS, a field that is not finite, and the fields angle mode does not read', () => {
  const plain = core.update(level(), hover, DT);
  core.reset();
  const frame: SensorFrame = {
    ...level(),
    magUt: { x: Number.NaN, y: 1, z: 2 },
    pressurePa: Number.POSITIVE_INFINITY,
    gps: { latitudeBam: -0x80000000, longitudeBam: 1, velocityMS: { x: Number.NaN, y: 0, z: 0 } },
    fresh: SENSOR_FRESH_MAG | SENSOR_FRESH_GPS,
  };
  const target: ControlTarget = { ...hover, climbRateMS: Number.NaN, altitudeM: Number.NaN, headingRad: Number.NaN };
  expect(core.update(frame, target, DT)).toEqual(plain);
});

it('makes a position estimate from fresh pressures and fixes, which the flags and the output follow', () => {
  core.setParams({ ...params, position: { horizontalTauS: 2.5, verticalTauS: 5, gpsTimeoutS: 0.101, baroTimeoutS: 0.041, accelerationCutoffHz: 2 } });
  const home = { latitudeBam: 2 ** 29, longitudeBam: -123456789, velocityMS: ZERO };
  const frame = (fresh: number, gps = home): SensorFrame => ({ ...level(), pressurePa: 98000, gps, fresh });
  expect(core.update(frame(0), hover, DT).flags).toBe(FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE);
  expect(core.update(frame(SENSOR_FRESH_BARO), hover, DT).flags).toBe(FLIGHT_FLAG_NO_HEADING | FLIGHT_FLAG_NO_POSITION);
  expect(core.update(frame(SENSOR_FRESH_BARO | SENSOR_FRESH_GPS), hover, DT)).toMatchObject({
    flags: FLIGHT_FLAG_NO_HEADING,
    homeLatitudeBam: home.latitudeBam,
    homeLongitudeBam: home.longitudeBam,
  });
  const north = { ...home, latitudeBam: home.latitudeBam + 1100 };
  let out = core.update(frame(SENSOR_FRESH_GPS, north), hover, DT);
  for (let i = 1; i < 50; i++) out = core.update(frame(i % 10 === 0 ? SENSOR_FRESH_BARO : 0), hover, DT);
  expect(out.flags).toBe(FLIGHT_FLAG_NO_HEADING);
  expect(out.positionM.x).toBeGreaterThan(0.1);
  expect(out.velocityMS.x).toBeGreaterThan(0.3);
  expect(core.update(frame(0), hover, DT).flags).toBe(FLIGHT_FLAG_NO_HEADING);
  expect(core.update(frame(0), hover, DT).flags).toBe(FLIGHT_FLAG_NO_HEADING | FLIGHT_FLAG_NO_POSITION);
});

it('takes its heading from a fresh field and coasts without one for the magnetometer timeout', () => {
  core.setParams({ ...params, attitude: { ...params.attitude, magKp: 1, magMinHorizontalUt: 5, magTimeoutS: 9.5 * DT } });
  // Level, the field pointing right: north is to the right, so the quad faces west.
  const field = (fresh: number): SensorFrame => ({ ...level(), magUt: { x: 0, y: 20, z: 45 }, fresh });
  expect(core.update(field(SENSOR_FRESH_GPS), hover, DT).flags).toBe(FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE);
  const out = core.update(field(SENSOR_FRESH_MAG), hover, DT);
  expect(out.flags).toBe(NO_ESTIMATE);
  expect(2 * Math.atan2(out.attitude.z, out.attitude.w)).toBeCloseTo(-Math.PI / 2, 5);
  for (let i = 0; i < 9; i++) expect(core.update(field(0), hover, DT).flags).toBe(NO_ESTIMATE);
  expect(core.update(field(0), hover, DT).flags).toBe(FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE);
});

describe('loadMission', () => {
  const waypoint = (i: number): Waypoint => ({ latitudeBam: 1000 * i - 5000, longitudeBam: -7 * i - 1, altitudeM: 2 + i });
  const index = () => core.update(level(), hover, DT).missionIndex;

  it('stores the waypoints in order, as the native load does', () => {
    const waypoints = [waypoint(0), waypoint(1), waypoint(2)];
    expect(core.loadMission(waypoints, 1)).toBe(true);
    expect(core.mission()).toEqual(waypoints);
    // float32: altitudes a float32 holds exactly round-trip unchanged.
    const full = Array.from({ length: FLIGHT_MISSION_CAPACITY }, (_, i) => ({ ...waypoint(i), altitudeM: 0.5 * i - 3 }));
    expect(core.loadMission(full, 0)).toBe(true);
    expect(core.mission()).toEqual(full);
    expect(core.loadMission([waypoint(5)], 0)).toBe(true);
    expect(core.mission()).toEqual([waypoint(5)]);
  });

  it('loads the waypoints and the index to fly next, clamped into the list', () => {
    expect(core.loadMission([waypoint(0), waypoint(1), waypoint(2)], 1)).toBe(true);
    expect(index()).toBe(1);
    expect(core.loadMission([waypoint(0), waypoint(1)], 7)).toBe(true);
    expect(index()).toBe(1);
    // Past 2^32 the module would see the index modulo 2^32, 1 here, rather than one past the end.
    expect(core.loadMission([waypoint(0), waypoint(1), waypoint(2)], 2 ** 32 + 1)).toBe(true);
    expect(index()).toBe(2);
    expect(core.loadMission([], 3)).toBe(true);
    expect(index()).toBe(0);
  });

  it('takes a full mission', () => {
    const full = Array.from({ length: FLIGHT_MISSION_CAPACITY }, (_, i) => waypoint(i));
    expect(core.loadMission(full, FLIGHT_MISSION_CAPACITY - 1)).toBe(true);
    expect(index()).toBe(FLIGHT_MISSION_CAPACITY - 1);
  });

  it('refuses a count over capacity before writing anything, keeping the old mission', () => {
    expect(core.loadMission([waypoint(0), waypoint(1), waypoint(2)], 2)).toBe(true);
    // Writing a waypoint means reading it first.
    const unread = new Proxy(
      Array.from({ length: FLIGHT_MISSION_CAPACITY + 1 }, (_, i) => waypoint(i)),
      {
        get(target, key, receiver) {
          if (typeof key === 'string' && /^\d+$/.test(key)) throw new Error(`waypoint ${key} was read`);
          return Reflect.get(target, key, receiver) as unknown;
        },
      },
    );
    expect(core.loadMission(unread, 0)).toBe(false);
    expect(index()).toBe(2);
    expect(core.mission()).toEqual([waypoint(0), waypoint(1), waypoint(2)]);
  });

  it('refuses a waypoint that does not check, keeping the old mission', () => {
    expect(core.loadMission([waypoint(0), waypoint(1), waypoint(2)], 2)).toBe(true);
    expect(core.loadMission([waypoint(0), { ...waypoint(1), latitudeBam: 2 ** 30 + 1 }], 0)).toBe(false);
    expect(core.loadMission([waypoint(0), { ...waypoint(1), altitudeM: Number.NaN }], 0)).toBe(false);
    expect(index()).toBe(2);
    expect(core.mission()).toEqual([waypoint(0), waypoint(1), waypoint(2)]);
  });

  it.each([
    ['latitudeBam', Number.NaN],
    ['latitudeBam', 0.5],
    ['latitudeBam', 3 * 2 ** 30],
    ['longitudeBam', 2 ** 31],
    ['longitudeBam', -(2 ** 31) - 1],
  ] as const)('rejects a %s of %d, which is no binary angle, keeping the old mission', (key, value) => {
    expect(core.loadMission([waypoint(0), waypoint(1)], 1)).toBe(true);
    expect(() => core.loadMission([waypoint(2), { ...waypoint(3), [key]: value }], 0)).toThrow(
      `waypoints[1].${key} must be a whole number in [-2^31, 2^31), got ${value}`,
    );
    expect(core.mission()).toEqual([waypoint(0), waypoint(1)]);
    expect(index()).toBe(1);
  });

  it('takes the extreme binary angles', () => {
    const extremes = [{ latitudeBam: -(2 ** 30), longitudeBam: -(2 ** 31), altitudeM: 0 }, { latitudeBam: 2 ** 30, longitudeBam: 2 ** 31 - 1, altitudeM: 0 }];
    expect(core.loadMission(extremes, 0)).toBe(true);
    expect(core.mission()).toEqual(extremes);
  });

  it('rejects a current that is not a whole number from 0', () => {
    expect(() => core.loadMission([waypoint(0)], -1)).toThrow('current must be a whole number from 0, got -1');
    expect(() => core.loadMission([waypoint(0)], 0.5)).toThrow('current must be a whole number from 0, got 0.5');
  });

  it('is cleared by reset', () => {
    expect(core.loadMission([waypoint(0), waypoint(1)], 1)).toBe(true);
    core.reset();
    expect(index()).toBe(0);
    expect(core.mission()).toEqual([]);
  });
});

it('runs all four motors at the throttle level and still', () => {
  expect(core.update(level(), { ...hover, throttle: 0.6 }, DT)).toMatchObject({
    motorFrontLeft: expect.closeTo(0.6, 6),
    motorFrontRight: expect.closeTo(0.6, 6),
    motorRearRight: expect.closeTo(0.6, 6),
    motorRearLeft: expect.closeTo(0.6, 6),
    flags: FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE,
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
  expect(core.update(rolled(0.3), hover, DT)).toMatchObject({ motorFrontLeft: 0, flags: FLIGHT_FLAG_UNALIGNED | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE });
  const aligned = core.update(rolled(0.3), hover, DT);
  expect(aligned.flags).toBe(FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE);
  expect(aligned.attitude).toEqual({ w: expect.closeTo(Math.cos(0.15), 6), x: expect.closeTo(Math.sin(0.15), 6), y: 0, z: 0 });
});

it('starts reset, reporting the identity attitude before it aligns', async () => {
  const unaligned = { ...params.attitude, alignSamples: 2 };
  const fresh = await createFlightCore(wasm);
  fresh.setParams({ ...params, attitude: unaligned });
  expect(fresh.update(level(), hover, DT)).toMatchObject({ flags: FLIGHT_FLAG_UNALIGNED | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE, attitude: { w: 1, x: 0, y: 0, z: 0 } });
});

it('outputs the gyro bias it seeds from a still window', () => {
  const out = core.update(level({ x: 0.01, y: -0.02, z: 0.03 }), hover, DT);
  expect(out.gyroBiasRadS).toEqual({ x: expect.closeTo(0.01, 7), y: expect.closeTo(-0.02, 7), z: expect.closeTo(0.03, 7) });
});

it('fails safe on a non-finite target at the target throttle, and stops at zero throttle', () => {
  core.update(level(), hover, DT);
  expect(core.update(level(), { ...hover, pitchRad: Number.NaN, throttle: 0.4 }, DT)).toMatchObject({
    flags: FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE,
    motorRearLeft: expect.closeTo(0.4, 6),
  });
  expect(core.update(level(), { ...hover, rollRad: 0.5, throttle: 0 }, DT)).toMatchObject({
    flags: FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE,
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
  expect(core.update(level(), hover, DT).flags).toBe(FLIGHT_FLAG_UNALIGNED | FLIGHT_FLAG_NO_HEADING | NO_ESTIMATE);
  expect(core.update(level(), hover, DT).rollRatePid.i).toBe(0);
});

it('module instances do not share state', async () => {
  const other = await createFlightCore(wasm);
  other.setParams({ ...params, rollRate: { ...noGains, ki: 1 } });
  core.setParams({ ...params, rollRate: { ...noGains, ki: 1 } });
  core.update(level({ x: -1, y: 0, z: 0 }), hover, DT);
  expect(other.update(level(), hover, DT).rollRatePid.i).toBe(0);
});
