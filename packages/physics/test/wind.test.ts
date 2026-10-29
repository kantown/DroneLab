import { expect, it } from 'vitest';

import { createWind, type Vec3, type WindParams } from '../src/index';

const AXES = ['x', 'y', 'z'] as const;

it('the turbulence has the sigma, the correlation at τ and the mean it is given, on each axis', () => {
  const params: WindParams = { meanMS: { x: 1, y: -2, z: 0.5 }, turbulenceSigmaMS: 1, turbulenceTimeS: 2 };
  const dtS = 0.01;
  const wind = createWind(3);
  // 2000 time constants, after 5 to forget the start at rest.
  const air: Vec3[] = [];
  for (let k = 0; k < 400_000; k++) air.push(wind.step(params, dtS));
  const tail = air.slice(1000);
  const lag = Math.round(params.turbulenceTimeS / dtS);
  for (const axis of AXES) {
    const xs = tail.map((v) => v[axis]);
    const mean = xs.reduce((a, b) => a + b, 0) / xs.length;
    const variance = xs.reduce((a, b) => a + (b - mean) ** 2, 0) / xs.length;
    let covariance = 0;
    for (let i = 0; i + lag < xs.length; i++) covariance += (xs[i]! - mean) * (xs[i + lag]! - mean);
    expect(mean, axis).toBeCloseTo(params.meanMS[axis], 1);
    expect(Math.sqrt(variance) / params.turbulenceSigmaMS, axis).toBeCloseTo(1, 1);
    expect(covariance / (xs.length - lag) / variance, axis).toBeCloseTo(Math.exp(-1), 1);
  }
});

it('a change of sigma takes effect at once, on a stream still air draws from as turbulent air does', () => {
  // A time constant far above the step, so a gust from before the change would linger.
  const params = (turbulenceSigmaMS: number): WindParams => ({ meanMS: { x: 0, y: 0, z: 0 }, turbulenceSigmaMS, turbulenceTimeS: 2 });
  const dtS = 0.01;
  const steady = createWind(7);
  const changed = createWind(7);
  for (let k = 0; k < 10; k++) {
    steady.step(params(1), dtS);
    const still = changed.step(params(0), dtS);
    // +0, never −0, so the air leaves v − w bit for bit v.
    expect(AXES.every((axis) => Object.is(still[axis], 0))).toBe(true);
  }
  for (let k = 0; k < 10; k++) expect(changed.step(params(1), dtS)).toEqual(steady.step(params(1), dtS));
});
