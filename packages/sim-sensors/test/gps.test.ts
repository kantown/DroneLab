import { nedFromGeodetic, fromBinaryAngle, type Geodetic } from '@dronelab/physics';
import { describe, expect, it } from 'vitest';

import { checkGpsParams, createGps, createRng, idealGpsParams, neoM8GpsParams, type GpsFix, type GpsInput, type GpsParams } from '../src/index';

const DEG = Math.PI / 180;
const origin: Geodetic = { latitudeRad: 52.2297 * DEG, longitudeRad: 21.0122 * DEG, altitudeM: 110 };
const PERIOD_S = 0.1;
const input: GpsInput = { positionM: { x: 120, y: -45, z: -30 }, velocityMS: { x: 3, y: -1.5, z: 0.4 } };

// The fix back in NED from the origin; down is not in a fix.
const ned = (fix: GpsFix) =>
  nedFromGeodetic(origin, { latitudeRad: fromBinaryAngle(fix.latitudeBam), longitudeRad: fromBinaryAngle(fix.longitudeBam), altitudeM: 0 });

const fixes = (seed: number, paramsAt: (i: number) => GpsParams, n: number) => {
  const gps = createGps(seed, origin, PERIOD_S);
  return Array.from({ length: n }, (_, i) => gps.sense(input, paramsAt(i)));
};

const mean = (xs: number[]) => xs.reduce((s, x) => s + x, 0) / xs.length;
const sd = (xs: number[]) => {
  const m = mean(xs);
  return Math.sqrt(xs.reduce((s, x) => s + (x - m) ** 2, 0) / (xs.length - 1));
};

describe('createGps', () => {
  it('reads the true position, to the binary angle, and the true velocity without errors', () => {
    const [fix] = fixes(1, () => idealGpsParams, 1);
    const at = ned(fix!);
    // A binary angle step is under a centimetre.
    expect(Math.abs(at.x - input.positionM.x)).toBeLessThan(0.01);
    expect(Math.abs(at.y - input.positionM.y)).toBeLessThan(0.01);
    expect(fix!.velocityMS).toEqual(input.velocityMS);
  });

  it('draws seven normals per fix: drift north, east, white north, east, velocity north, east, down', () => {
    const params: GpsParams = { positionSigmaM: 0.5, driftSigmaM: 2, driftTimeS: 1, velocitySigmaMS: 0.1, outage: false };
    const gps = createGps(5, origin, PERIOD_S);
    const rng = createRng(5);
    const step = Math.exp(-PERIOD_S / params.driftTimeS);
    let drift = { x: 0, y: 0 };
    for (let i = 0; i < 4; i++) {
      const z = Array.from({ length: 7 }, () => rng.normal());
      drift =
        i === 0
          ? { x: 2 * z[0]!, y: 2 * z[1]! }
          : { x: step * drift.x + 2 * Math.sqrt(1 - step * step) * z[0]!, y: step * drift.y + 2 * Math.sqrt(1 - step * step) * z[1]! };
      const fix = gps.sense(input, params)!;
      const at = ned(fix);
      expect(at.x).toBeCloseTo(input.positionM.x + drift.x + 0.5 * z[2]!, 2);
      expect(at.y).toBeCloseTo(input.positionM.y + drift.y + 0.5 * z[3]!, 2);
      expect(fix.velocityMS).toEqual({ x: 3 + 0.1 * z[4]!, y: -1.5 + 0.1 * z[5]!, z: 0.4 + 0.1 * z[6]! });
    }
  });

  it('wanders with the drift sigma and correlation time, from a stationary start', () => {
    const params: GpsParams = { ...idealGpsParams, driftSigmaM: 2, driftTimeS: 1 };
    const n = 200_000;
    const error = fixes(3, () => params, n).map((f) => ned(f!).x - input.positionM.x);
    const m = mean(error);
    const lag = error.slice(1).reduce((s, e, i) => s + (e - m) * (error[i]! - m), 0) / (n - 1) / sd(error) ** 2;
    // About ten thousand independent samples at a lag-one correlation of 0.905.
    expect(Math.abs(sd(error) / 2 - 1)).toBeLessThan(0.05);
    expect(Math.abs(-PERIOD_S / Math.log(lag) / params.driftTimeS - 1)).toBeLessThan(0.05);

    const first = Array.from({ length: 4000 }, (_, seed) => ned(fixes(seed, () => params, 1)[0]!).y - input.positionM.y);
    expect(Math.abs(sd(first) / 2 - 1)).toBeLessThan(0.05);
  });

  it('adds white noise to the position and the velocity with their sigmas', () => {
    const params: GpsParams = { ...idealGpsParams, positionSigmaM: 0.5, velocitySigmaMS: 0.2 };
    const all = fixes(4, () => params, 20_000).map((f) => f!);
    expect(Math.abs(sd(all.map((f) => ned(f).y)) / 0.5 - 1)).toBeLessThan(0.05);
    for (const axis of ['x', 'y', 'z'] as const) {
      expect(Math.abs(sd(all.map((f) => f.velocityMS[axis])) / 0.2 - 1)).toBeLessThan(0.05);
      expect(Math.abs(mean(all.map((f) => f.velocityMS[axis])) - input.velocityMS[axis])).toBeLessThan(0.01);
    }
  });

  it('gives no fixes during an outage and the fixes of an unbroken run after it', () => {
    const during = (i: number) => ({ ...neoM8GpsParams, outage: i >= 5 && i < 25 });
    const broken = fixes(6, during, 40);
    const unbroken = fixes(6, () => neoM8GpsParams, 40);
    expect(broken.map((f) => f === null)).toEqual(Array.from({ length: 40 }, (_, i) => i >= 5 && i < 25));
    expect(broken.slice(25)).toEqual(unbroken.slice(25));
  });

  it('draws at sigma 0 too, so noise turned on mid-run matches a run noisy throughout, drift included', () => {
    const switchedOn = fixes(9, (i) => (i < 10 ? idealGpsParams : { ...neoM8GpsParams, driftTimeS: idealGpsParams.driftTimeS }), 20);
    expect(switchedOn.slice(10)).toEqual(fixes(9, () => ({ ...neoM8GpsParams, driftTimeS: idealGpsParams.driftTimeS }), 20).slice(10));
  });

  it('reads the truth at once when the noise and drift are turned off mid-run', () => {
    const [fix] = fixes(9, (i) => (i < 10 ? neoM8GpsParams : idealGpsParams), 11).slice(10);
    expect(Math.abs(ned(fix!).x - input.positionM.x)).toBeLessThan(0.01);
    expect(Math.abs(ned(fix!).y - input.positionM.y)).toBeLessThan(0.01);
    expect(fix!.velocityMS).toEqual(input.velocityMS);
  });

  it('scales the wander it has when the drift sigma changes, rather than starting a new one', () => {
    const doubled = fixes(12, (i) => ({ ...idealGpsParams, driftSigmaM: i < 5 ? 1 : 2 }), 8);
    const steady = fixes(12, () => ({ ...idealGpsParams, driftSigmaM: 1 }), 8);
    for (const i of [5, 6, 7]) {
      expect(ned(doubled[i]!).x - input.positionM.x).toBeCloseTo(2 * (ned(steady[i]!).x - input.positionM.x), 1);
    }
  });

  it('gives the same fixes for the same seed and different ones for another', () => {
    expect(fixes(7, () => neoM8GpsParams, 30)).toEqual(fixes(7, () => neoM8GpsParams, 30));
    const [a, b] = [7, 8].map((seed) => fixes(seed, () => neoM8GpsParams, 30).map((f) => f!.latitudeBam));
    expect(a!.some((v, i) => v === b![i])).toBe(false);
  });

  it('rejects bad params before drawing, and a period or seed that cannot work', () => {
    const gps = createGps(13, origin, PERIOD_S);
    expect(() => gps.sense(input, { ...neoM8GpsParams, driftTimeS: 0 })).toThrow(
      new Error('params.driftTimeS must be > 0 and finite as float32, got 0'),
    );
    expect(gps.sense(input, neoM8GpsParams)).toEqual(createGps(13, origin, PERIOD_S).sense(input, neoM8GpsParams));
    expect(() => createGps(1, origin, 0)).toThrow(new Error('periodS must be > 0 and finite as float32, got 0'));
    expect(() => createGps(1, { ...origin, longitudeRad: Number.NaN }, PERIOD_S)).toThrow(new Error('origin.longitudeRad must be finite, got NaN'));
    expect(() => createGps(1, { ...origin, latitudeRad: 89 * DEG }, PERIOD_S)).toThrow(/^origin\.latitudeRad must be within/);
    expect(() => createGps(2 ** 32, origin, PERIOD_S)).toThrow(/^seed must be a whole number/);
  });
});

describe('neoM8GpsParams', () => {
  it('is the data sheet 2.5 m CEP horizontally and a 0.05 m/s median horizontal speed error, frozen', () => {
    const perAxis = Math.hypot(neoM8GpsParams.positionSigmaM, neoM8GpsParams.driftSigmaM);
    expect(1.1774 * perAxis).toBeCloseTo(2.5, 2);
    expect(1.1774 * neoM8GpsParams.velocitySigmaMS).toBeCloseTo(0.05, 6);
    expect([neoM8GpsParams, idealGpsParams].every(Object.isFrozen)).toBe(true);
    expect(() => checkGpsParams(neoM8GpsParams)).not.toThrow();
  });
});

describe('checkGpsParams', () => {
  const nonFinite = [Number.NaN, Number.POSITIVE_INFINITY, 1e39];

  it.each(
    (['positionSigmaM', 'driftSigmaM', 'velocitySigmaMS'] as const).flatMap((key) => [...nonFinite, -0.001].map((value) => [key, value] as const)),
  )('rejects %s = %s', (key, value) => {
    expect(() => checkGpsParams({ ...neoM8GpsParams, [key]: value }, 'scenario.gps.params')).toThrow(
      new Error(`scenario.gps.params.${key} must be >= 0 and finite as float32, got ${value}`),
    );
  });

  it.each([...nonFinite, 0, -1])('rejects driftTimeS = %s', (value) => {
    expect(() => checkGpsParams({ ...neoM8GpsParams, driftTimeS: value })).toThrow(
      new Error(`params.driftTimeS must be > 0 and finite as float32, got ${value}`),
    );
  });

  it('rejects an outage that is not a boolean', () => {
    expect(() => checkGpsParams({ ...neoM8GpsParams, outage: 1 as unknown as boolean })).toThrow(
      new Error('params.outage must be a boolean, got 1'),
    );
  });
});
