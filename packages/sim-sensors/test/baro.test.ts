import { describe, expect, it } from 'vitest';

import { checkBaroParams, createBarometer, createRng, idealBaroParams, isaAltitudeM, isaPressurePa, ms5611BaroParams, type BaroParams } from '../src/index';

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

describe('isaAltitudeM', () => {
  it.each([-400, 0, 105, 1000, 4807, 11000])('takes the pressure at %d m back to it', (altitudeM) => {
    expect(isaAltitudeM(isaPressurePa(altitudeM))).toBeCloseTo(altitudeM, 6);
  });
});

describe('createBarometer', () => {
  const readings = (seed: number, paramsAt: (i: number) => BaroParams, n: number) => {
    const baro = createBarometer(seed);
    return Array.from({ length: n }, (_, i) => baro.sense({ altitudeM: 250 }, paramsAt(i)));
  };
  const reads = (seed: number, paramsAt: (i: number) => BaroParams, n: number) => readings(seed, paramsAt, n).map((r) => r!.pressurePa);

  it('reads the pressure at its altitude plus the offset, and one normal of its seed times sigma', () => {
    const rng = createRng(4);
    const params = { sigmaPa: 1.5, offsetPa: -40, outage: false };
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

  it('reads nothing during an outage and the readings of an unbroken run after it', () => {
    const broken = readings(6, (i) => ({ ...ms5611BaroParams, outage: i >= 5 && i < 25 }), 40);
    expect(broken.map((r) => r === null)).toEqual(Array.from({ length: 40 }, (_, i) => i >= 5 && i < 25));
    expect(broken.slice(25)).toEqual(readings(6, () => ms5611BaroParams, 40).slice(25));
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
    expect(ms5611BaroParams).toEqual({ sigmaPa: 1.2, offsetPa: 0, outage: false });
    expect(idealBaroParams).toEqual({ sigmaPa: 0, offsetPa: 0, outage: false });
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
    expect(() => checkBaroParams({ sigmaPa: 0, offsetPa: -300, outage: true })).not.toThrow();
  });

  it('rejects an outage that is not a boolean', () => {
    expect(() => checkBaroParams({ ...ms5611BaroParams, outage: 0 as unknown as boolean })).toThrow(new Error('params.outage must be a boolean, got 0'));
  });
});
