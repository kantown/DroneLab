import { readFile } from 'node:fs/promises';
import { beforeEach, expect, it } from 'vitest';

import { createFlightCore, FLIGHT_FLAG_FAILSAFE, layoutTable, type FlightCore, type PidParams } from '../src/index';

const wasm = await readFile(new URL('../wasm/flight_core.wasm', import.meta.url));

const noGains: PidParams = { kp: 0, ki: 0, kd: 0, iLimit: 1, outLimit: 1 };
const level = { rollRad: 0, rollRateRadS: 0 };
const toLevel = { rollRad: 0 };

let core: FlightCore;

function withRoll(roll: Partial<PidParams>, baseThrottle = 0.5) {
  core.setParams({ roll: { ...noGains, ...roll }, baseThrottle });
}

beforeEach(async () => {
  core = await createFlightCore(wasm);
});

it('C struct layout matches the generated TS layout', () => {
  expect(core.layout()).toEqual(layoutTable());
});

it('kp drives P and the motor split', () => {
  withRoll({ kp: 2 });
  const out = core.update({ rollRad: 0.1, rollRateRadS: 0 }, toLevel, 0.002);

  expect(out.rollPid.p).toBeCloseTo(-0.2, 6);
  expect(out.rollPid.out).toBeCloseTo(-0.2, 6);
  expect(out.motorLeft).toBeCloseTo(0.3, 6);
  expect(out.motorRight).toBeCloseTo(0.7, 6);
  expect(out.flags).toBe(0);
});

it('ki drives I', () => {
  withRoll({ ki: 0.5 });
  const out = core.update({ rollRad: 0.1, rollRateRadS: 0 }, toLevel, 0.01);
  expect(out.rollPid.i).toBeCloseTo(-0.0005, 8);
});

it('kd drives D against the rate', () => {
  withRoll({ kd: 0.1 });
  const out = core.update({ rollRad: 0, rollRateRadS: 1 }, toLevel, 0.002);
  expect(out.rollPid.d).toBeCloseTo(-0.1, 6);
});

it('iLimit clamps I', () => {
  withRoll({ ki: 100, iLimit: 0.05 });
  const out = core.update({ rollRad: 0.1, rollRateRadS: 0 }, toLevel, 0.01);
  expect(out.rollPid.i).toBeCloseTo(-0.05, 6);
});

it('outLimit clamps the PID output', () => {
  withRoll({ kp: 10, outLimit: 0.2 });
  const out = core.update({ rollRad: 0.1, rollRateRadS: 0 }, toLevel, 0.002);
  expect(out.rollPid.out).toBeCloseTo(-0.2, 6);
});

it('baseThrottle sets both motors when level', () => {
  withRoll({}, 0.7);
  const out = core.update(level, toLevel, 0.002);
  expect(out.motorLeft).toBeCloseTo(0.7, 6);
  expect(out.motorRight).toBeCloseTo(0.7, 6);
});

it('target is read', () => {
  withRoll({ kp: 1 });
  const out = core.update(level, { rollRad: 0.1 }, 0.002);
  expect(out.rollPid.p).toBeCloseTo(0.1, 6);
});

it('non-finite sensor sets the failsafe flag', () => {
  withRoll({ kp: 2 });
  const out = core.update({ rollRad: Number.NaN, rollRateRadS: 0 }, toLevel, 0.002);
  expect(out.flags).toBe(FLIGHT_FLAG_FAILSAFE);
  expect(out.motorLeft).toBeCloseTo(0.5, 6);
  expect(out.motorRight).toBeCloseTo(0.5, 6);
});

it('reset clears the integrator', () => {
  withRoll({ ki: 0.5 });
  core.update({ rollRad: 0.1, rollRateRadS: 0 }, toLevel, 0.01);
  core.reset();
  const out = core.update(level, toLevel, 0.01);
  expect(out.rollPid.i).toBe(0);
});

// Live tuning hands new params to a running core: the PID state must survive, and a new ki must
// only weight the error from then on.
it('setParams keeps the integrator, so changing ki does not bump the output', () => {
  withRoll({ ki: 0.5 });
  for (let k = 0; k < 10; k++) core.update({ rollRad: 0.1, rollRateRadS: 0 }, toLevel, 0.01);
  const held = core.update(level, toLevel, 0.01).rollPid;
  expect(held.i).toBeCloseTo(-0.005, 6);

  withRoll({ ki: 5 });
  const retuned = core.update(level, toLevel, 0.01).rollPid;
  expect(retuned.i).toBe(held.i);
  expect(retuned.out).toBe(held.out);

  const next = core.update({ rollRad: 0.1, rollRateRadS: 0 }, toLevel, 0.01).rollPid;
  expect(next.i - held.i).toBeCloseTo(5 * -0.1 * 0.01, 6);
});

it('module instances do not share state', async () => {
  const other = await createFlightCore(wasm);
  other.setParams({ roll: noGains, baseThrottle: 0.5 });
  withRoll({ ki: 0.5 });

  core.update({ rollRad: 0.1, rollRateRadS: 0 }, toLevel, 0.01);
  const out = other.update(level, toLevel, 0.01);

  expect(out.rollPid.i).toBe(0);
});
