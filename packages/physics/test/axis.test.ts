import { expect, it } from 'vitest';

import { stepAxis, type AxisParams } from '../src/index';

const params: AxisParams = { maxThrustN: 8, armM: 0.12, inertiaKgM2: 0.005 };
const dtS = 0.001;
const rest = { rollRad: 0, rollRateRadS: 0 };

const alphaHalfVsQuarter = ((params.maxThrustN * 0.5 - params.maxThrustN * 0.25) * params.armM) / params.inertiaKgM2;

it('balanced motors keep a body at rest', () => {
  expect(stepAxis(rest, { motorLeft: 0.6, motorRight: 0.6 }, params, dtS)).toEqual(rest);
});

it('more left thrust accelerates towards positive roll', () => {
  const next = stepAxis(rest, { motorLeft: 0.5, motorRight: 0.25 }, params, dtS);
  expect(next.rollRateRadS).toBeCloseTo(alphaHalfVsQuarter * dtS, 12);
});

it('the angle advances with the updated rate', () => {
  const next = stepAxis(rest, { motorLeft: 0.5, motorRight: 0.25 }, params, dtS);
  expect(next.rollRad).toBeCloseTo(alphaHalfVsQuarter * dtS * dtS, 12);
});

it('balanced motors keep a constant rate', () => {
  const next = stepAxis({ rollRad: 0.1, rollRateRadS: 2 }, { motorLeft: 0.4, motorRight: 0.4 }, params, dtS);
  expect(next.rollRateRadS).toBe(2);
  expect(next.rollRad).toBeCloseTo(0.1 + 2 * dtS, 12);
});

it('constant torque over n steps matches the closed form', () => {
  const n = 1000;
  let state = rest;
  for (let i = 0; i < n; i++) {
    state = stepAxis(state, { motorLeft: 0.5, motorRight: 0.25 }, params, dtS);
  }
  expect(state.rollRateRadS).toBeCloseTo(alphaHalfVsQuarter * n * dtS, 9);
  expect(state.rollRad).toBeCloseTo((alphaHalfVsQuarter * dtS * dtS * n * (n + 1)) / 2, 9);
});

it('commands saturate at [0, 1]', () => {
  const over = stepAxis(rest, { motorLeft: 1.5, motorRight: 1 }, params, dtS);
  const under = stepAxis(rest, { motorLeft: 0, motorRight: -0.5 }, params, dtS);
  expect(over).toEqual(rest);
  expect(under).toEqual(rest);
});

it('does not mutate the input state', () => {
  const state = { rollRad: 0.1, rollRateRadS: 1 };
  stepAxis(state, { motorLeft: 1, motorRight: 0 }, params, dtS);
  expect(state).toEqual({ rollRad: 0.1, rollRateRadS: 1 });
});
