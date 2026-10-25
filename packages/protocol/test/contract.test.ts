import { expect, it } from 'vitest';

import {
  FLIGHT_FLAG_FAILSAFE,
  FLIGHT_FLAG_UNALIGNED,
  readFlightOutput,
  readFlightParams,
  readSensorFrame,
  writeFlightOutput,
  writeFlightParams,
  writeSensorFrame,
  type FlightOutput,
  type FlightParams,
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
};

it('reads back what it writes, nested structs and flags included', () => {
  const view = new DataView(new ArrayBuffer(128));
  writeFlightParams(view, 8, params);
  expect(readFlightParams(view, 8)).toEqual(params);

  writeFlightOutput(view, 8, output);
  expect(readFlightOutput(view, 8)).toEqual(output);
});

it('writes at the given pointer, at the C offsets, little-endian', () => {
  const view = new DataView(new ArrayBuffer(32));
  const frame = { gyroRadS: { x: 1, y: -2, z: 3 }, accelMS2: { x: 4, y: 5, z: -9.5 } };
  writeSensorFrame(view, 4, frame);

  // 1.0f is 0x3f800000.
  expect([0, 1, 2, 3].map((i) => view.getUint8(4 + i))).toEqual([0x00, 0x00, 0x80, 0x3f]);
  expect(view.getFloat32(8, true)).toBe(-2);
  expect(view.getFloat32(16, true)).toBe(4);
  expect(view.getFloat32(24, true)).toBe(-9.5);
  expect(view.getUint32(0, true)).toBe(0);
  expect(view.getUint32(28, true)).toBe(0);
  expect(readSensorFrame(view, 4)).toEqual(frame);
});

it('places nested fields after the struct that holds them', () => {
  const view = new DataView(new ArrayBuffer(128));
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
