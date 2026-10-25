import { describe, expect, it } from 'vitest';

import { checkBaroParams, createBarometer, createRng, idealBaroParams, isaPressurePa, ms5611BaroParams, type BaroParams } from '../src/index';

describe('isaPressurePa', () => {
  // ICAO Doc 7488 tables.
  it.each([
    [0, 101325],
    [1000, 89874.6],
    [11000, 22632.1],
  ])('is the standard atmosphere at %d m: %d Pa', (altitudeM, pa) => {
    expect(isaPressurePa(altitudeM)).toBeCloseTo(pa, 0);
  });

  it('falls by about 12 Pa per metre near sea level', () => {
    expect(isaPressurePa(0) - isaPressurePa(1)).toBeCloseTo(12.01, 1);
  });
});

describe('createBarometer', () => {
  const reads = (seed: number, paramsAt: (i: number) => BaroParams, n: number) => {
    const baro = createBarometer(seed);
    return Array.from({ length: n }, (_, i) => baro.sense({ altitudeM: 250 }, paramsAt(i)).pressurePa);
  };

  it('reads the pressure at its altitude plus the offset, and one normal of its seed times sigma', () => {
    const rng = createRng(4);
    const params = { sigmaPa: 1.5, offsetPa: -40 };
    for (const p of reads(4, () => params, 5)) expect(p).toBe(isaPressurePa(250) - 40 + 1.5 * rng.normal());
  });

  it('adds noise with its sigma', () => {
    const noise = reads(2, () => ms5611BaroParams, 50_000).map((p) => p - isaPressurePa(250));
    const m = noise.reduce((s, x) => s + x, 0) / noise.length;
    const sd = Math.sqrt(noise.reduce((s, x) => s + (x - m) ** 2, 0) / (noise.length - 1));
    expect(Math.abs(m)).toBeLessThan((5 * 1.2) / Math.sqrt(noise.length));
    expect(Math.abs(sd / 1.2 - 1)).toBeLessThan(5 / Math.sqrt(2 * noise.length));
  });

  it('draws at sigma 0 too, and keeps its stream for a seed', () => {
    const switchedOn = reads(9, (i) => (i < 10 ? idealBaroParams : ms5611BaroParams), 20);
    expect(switchedOn.slice(10)).toEqual(reads(9, () => ms5611BaroParams, 20).slice(10));
    expect(reads(9, () => ms5611BaroParams, 20)).not.toEqual(reads(10, () => ms5611BaroParams, 20));
  });

  it('rejects bad params before drawing', () => {
    const baro = createBarometer(13);
    expect(() => baro.sense({ altitudeM: 0 }, { ...ms5611BaroParams, sigmaPa: -1 })).toThrow(
      new Error('params.sigmaPa must be >= 0 and finite as float32, got -1'),
    );
    expect(baro.sense({ altitudeM: 0 }, ms5611BaroParams)).toEqual(createBarometer(13).sense({ altitudeM: 0 }, ms5611BaroParams));
  });
});

describe('ms5611BaroParams', () => {
  it('is the data sheet 0.012 mbar RMS without an offset, frozen', () => {
    expect(ms5611BaroParams).toEqual({ sigmaPa: 1.2, offsetPa: 0 });
    expect([ms5611BaroParams, idealBaroParams].every(Object.isFrozen)).toBe(true);
  });
});

describe('checkBaroParams', () => {
  it.each([Number.NaN, Number.POSITIVE_INFINITY, 1e39])('rejects offsetPa = %s', (value) => {
    expect(() => checkBaroParams({ ...ms5611BaroParams, offsetPa: value }, 'scenario.baro.params')).toThrow(
      new Error(`scenario.baro.params.offsetPa must be finite as float32, got ${value}`),
    );
  });

  it('accepts a negative offset', () => {
    expect(() => checkBaroParams({ sigmaPa: 0, offsetPa: -300 })).not.toThrow();
  });
});
