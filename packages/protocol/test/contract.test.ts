import { expect, it } from 'vitest';

import {
  FLIGHT_FLAG_FAILSAFE,
  FLIGHT_FLAG_NO_POSITION,
  FLIGHT_FLAG_UNALIGNED,
  FLIGHT_MODE_POSITION,
  readControlTarget,
  readFlightOutput,
  readFlightParams,
  readSensorFrame,
  SENSOR_FRESH_BARO,
  SENSOR_FRESH_GPS,
  STRUCT_SIZE,
  writeControlTarget,
  writeFlightOutput,
  writeFlightParams,
  writeSensorFrame,
  type ControlTarget,
  type FlightOutput,
  type FlightParams,
  type SensorFrame,
} from '../src/index';

// Values a float32 holds exactly, so a round trip compares equal.
const params: FlightParams = {
  angleKp: 4,
  tiltRateLimitRadS: 3.5,
  rollRate: { kp: 2, ki: 0.5, kd: 0.125, iLimit: 0.25, outLimit: 0.75 },
  pitchRate: { kp: 1.5, ki: 0.25, kd: 0.0625, iLimit: 0.5, outLimit: 0.625 },
  yawRate: { kp: 1, ki: 0.125, kd: 0, iLimit: 0.375, outLimit: 0.25 },
  dCutoffHz: 40,
  attitude: {
    kp: 1,
    ki: 0.25,
    biasLimitRadS: 0.125,
    alignSamples: 50,
    alignAccelSpreadMS2: 0.5,
    alignGyroSpreadRadS: 0.0625,
    alignTimeoutS: 2,
    magKp: 0.5,
    magMinHorizontalUt: 5,
    declinationRad: -0.25,
    magOffsetUt: { x: 1.5, y: -2, z: 0.5 },
    magTimeoutS: 1,
    compensatedKp: 2,
  },
  position: { horizontalTauS: 2.5, verticalTauS: 5, gpsTimeoutS: 0.5, baroTimeoutS: 0.25, accelerationCutoffHz: 2 },
  navigation: {
    positionKp: 0.375,
    velocity: { kp: 1.5, ki: 0.25, kd: 0, iLimit: 2, outLimit: 4 },
    altitudeKp: 0.75,
    climb: { kp: 3, ki: 0.5, kd: 0, iLimit: 1, outLimit: 5 },
    hoverThrottle: 0.5,
    minCollective: 0.125,
    maxSpeedMS: 5,
    maxClimbMS: 2,
    maxDescentMS: 1.5,
    maxDescentAccelerationMS2: 6,
    maxTiltRad: 0.5,
    headingKp: 2,
    maxYawRateRadS: 1,
    acceptanceRadiusM: 1.5,
  },
};
const output: FlightOutput = {
  motorFrontLeft: 0.25,
  motorFrontRight: 0.75,
  motorRearRight: 0.5,
  motorRearLeft: 1,
  rateSetpointRadS: { x: -1.5, y: 0.25, z: 3 },
  rollRatePid: { p: -0.5, i: 0.125, d: 2, out: -1 },
  pitchRatePid: { p: 0.5, i: -0.125, d: -2, out: 1 },
  yawRatePid: { p: 0.25, i: 0, d: 0, out: 0.25 },
  flags: FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_UNALIGNED,
  attitude: { w: 0.5, x: -0.5, y: 0.5, z: -0.5 },
  gyroBiasRadS: { x: 0.25, y: -0.125, z: 4 },
  positionM: { x: 12.5, y: -3, z: -10 },
  velocityMS: { x: 0.5, y: 0, z: -0.25 },
  homeLatitudeBam: -536870912,
  homeLongitudeBam: -2147483648,
  velocitySetpointMS: { x: 1, y: -1, z: 0.5 },
  accelerationSetpointMS2: { x: 0.25, y: -0.5, z: -1 },
  tiltTargetRollRad: 0.125,
  tiltTargetPitchRad: -0.25,
  headingTargetRad: -3,
  collective: 0.625,
  missionIndex: 31,
};

it('reads back what it writes, nested structs, flags and negative i32 included', () => {
  const view = new DataView(new ArrayBuffer(512));
  writeFlightParams(view, 8, params);
  expect(readFlightParams(view, 8)).toEqual(params);

  writeFlightOutput(view, 8, { ...output, flags: output.flags | FLIGHT_FLAG_NO_POSITION });
  expect(readFlightOutput(view, 8)).toEqual({ ...output, flags: output.flags | FLIGHT_FLAG_NO_POSITION });

  const target: ControlTarget = {
    rollRad: 0.25,
    pitchRad: -0.5,
    yawRateRadS: 1,
    throttle: 0.75,
    mode: FLIGHT_MODE_POSITION,
    climbRateMS: -1.5,
    latitudeBam: -1,
    longitudeBam: 2147483647,
    altitudeM: 20,
    headingRad: 3,
  };
  writeControlTarget(view, 8, target);
  expect(readControlTarget(view, 8)).toEqual(target);
});

it('sizes each struct as C lays it out', () => {
  const view = new DataView(new ArrayBuffer(512));
  writeFlightOutput(view, 0, output);
  // missionIndex is the last field.
  expect(view.getUint32(STRUCT_SIZE.FlightOutput - 4, true)).toBe(31);
  expect(STRUCT_SIZE.Waypoint).toBe(12);
});

it('writes at the given pointer, at the C offsets, little-endian', () => {
  const view = new DataView(new ArrayBuffer(80));
  const frame: SensorFrame = {
    gyroRadS: { x: 1, y: -2, z: 3 },
    accelMS2: { x: 4, y: 5, z: -9.5 },
    magUt: { x: 20, y: -1, z: 45 },
    pressurePa: 101325,
    gps: { latitudeBam: -2, longitudeBam: 3, velocityMS: { x: 0.5, y: -0.5, z: 0.25 } },
    fresh: SENSOR_FRESH_BARO | SENSOR_FRESH_GPS,
  };
  writeSensorFrame(view, 4, frame);

  // 1.0f is 0x3f800000.
  expect([0, 1, 2, 3].map((i) => view.getUint8(4 + i))).toEqual([0x00, 0x00, 0x80, 0x3f]);
  expect(view.getFloat32(8, true)).toBe(-2);
  expect(view.getFloat32(16, true)).toBe(4);
  expect(view.getFloat32(24, true)).toBe(-9.5);
  expect(view.getUint32(0, true)).toBe(0);
  expect(view.getFloat32(40, true)).toBe(101325);
  // Two's complement: -2 is 0xfffffffe.
  expect(view.getUint32(44, true)).toBe(0xfffffffe);
  expect(view.getUint32(64, true)).toBe(SENSOR_FRESH_BARO | SENSOR_FRESH_GPS);
  expect(view.getUint32(68, true)).toBe(0);
  expect(readSensorFrame(view, 4)).toEqual(frame);
});

it('places nested fields after the struct that holds them', () => {
  const view = new DataView(new ArrayBuffer(512));
  writeFlightParams(view, 0, params);
  expect(view.getFloat32(24, true)).toBe(params.rollRate.outLimit);
  expect(view.getFloat32(28, true)).toBe(params.pitchRate.kp);
  expect(view.getFloat32(68, true)).toBe(params.dCutoffHz);
  expect(view.getUint32(84, true)).toBe(params.attitude.alignSamples);

  writeFlightOutput(view, 0, output);
  expect(view.getFloat32(24, true)).toBe(output.rateSetpointRadS.z);
  expect(view.getFloat32(40, true)).toBe(output.rollRatePid.out);
  expect(view.getUint32(76, true)).toBe(FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_UNALIGNED);
  expect(view.getFloat32(80, true)).toBe(output.attitude.w);
  expect(view.getFloat32(104, true)).toBe(output.gyroBiasRadS.z);
});
