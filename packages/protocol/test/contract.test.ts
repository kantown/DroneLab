import { expect, it } from 'vitest';

import {
  FLIGHT_FLAG_FAILSAFE,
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
const params: FlightParams = { roll: { kp: 2, ki: 0.5, kd: 0.125, iLimit: 0.25, outLimit: 0.75 }, baseThrottle: 0.5 };
const output: FlightOutput = { motorLeft: 0.25, motorRight: 0.75, rollPid: { p: -0.5, i: 0.125, d: 2, out: -1 }, flags: FLIGHT_FLAG_FAILSAFE };

it('reads back what it writes, nested structs and flags included', () => {
  const view = new DataView(new ArrayBuffer(64));
  writeFlightParams(view, 8, params);
  expect(readFlightParams(view, 8)).toEqual(params);

  writeFlightOutput(view, 8, output);
  expect(readFlightOutput(view, 8)).toEqual(output);
});

it('writes at the given pointer, at the C offsets, little-endian', () => {
  const view = new DataView(new ArrayBuffer(16));
  writeSensorFrame(view, 4, { rollRad: 1, rollRateRadS: -2 });

  // 1.0f is 0x3f800000.
  expect([0, 1, 2, 3].map((i) => view.getUint8(4 + i))).toEqual([0x00, 0x00, 0x80, 0x3f]);
  expect(view.getFloat32(8, true)).toBe(-2);
  expect(view.getUint32(0, true)).toBe(0);
  expect(view.getUint32(12, true)).toBe(0);
  expect(readSensorFrame(view, 4)).toEqual({ rollRad: 1, rollRateRadS: -2 });
});

it('places nested fields after the struct that holds them', () => {
  const view = new DataView(new ArrayBuffer(32));
  writeFlightParams(view, 0, params);
  expect(view.getFloat32(16, true)).toBe(params.roll.outLimit);
  expect(view.getFloat32(20, true)).toBe(params.baseThrottle);

  writeFlightOutput(view, 0, output);
  expect(view.getFloat32(20, true)).toBe(output.rollPid.out);
  expect(view.getUint32(24, true)).toBe(FLIGHT_FLAG_FAILSAFE);
});
