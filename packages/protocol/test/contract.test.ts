import { expect, it } from 'vitest';

import {
  FLIGHT_FLAG_FAILSAFE,
  FLIGHT_FLAG_UNALIGNED,
  readAxisFlightOutput,
  readAxisFlightParams,
  readSensorFrame,
  writeAxisFlightOutput,
  writeAxisFlightParams,
  writeSensorFrame,
  type AxisFlightOutput,
  type AxisFlightParams,
} from '../src/index';

// Values a float32 holds exactly, so a round trip compares equal.
const params: AxisFlightParams = {
  roll: { kp: 2, ki: 0.5, kd: 0.125, iLimit: 0.25, outLimit: 0.75 },
  baseThrottle: 0.5,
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
const output: AxisFlightOutput = {
  motorLeft: 0.25,
  motorRight: 0.75,
  rollPid: { p: -0.5, i: 0.125, d: 2, out: -1 },
  flags: FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_UNALIGNED,
  attitude: { w: 0.5, x: -0.5, y: 0.5, z: -0.5 },
  gyroBiasRadS: { x: 0.25, y: -0.125, z: 4 },
};

it('reads back what it writes, nested structs and flags included', () => {
  const view = new DataView(new ArrayBuffer(128));
  writeAxisFlightParams(view, 8, params);
  expect(readAxisFlightParams(view, 8)).toEqual(params);

  writeAxisFlightOutput(view, 8, output);
  expect(readAxisFlightOutput(view, 8)).toEqual(output);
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
  const view = new DataView(new ArrayBuffer(64));
  writeAxisFlightParams(view, 0, params);
  expect(view.getFloat32(16, true)).toBe(params.roll.outLimit);
  expect(view.getFloat32(20, true)).toBe(params.baseThrottle);
  expect(view.getUint32(36, true)).toBe(params.attitude.alignSamples);

  writeAxisFlightOutput(view, 0, output);
  expect(view.getFloat32(20, true)).toBe(output.rollPid.out);
  expect(view.getUint32(24, true)).toBe(FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_UNALIGNED);
  expect(view.getFloat32(28, true)).toBe(output.attitude.w);
  expect(view.getFloat32(52, true)).toBe(output.gyroBiasRadS.z);
});
