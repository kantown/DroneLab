import { describe, expect, it } from 'vitest';

import {
  BINARY_ANGLE_RAD,
  fromBinaryAngle,
  geodeticFromNed,
  nedFromGeodetic,
  radiiOfCurvature,
  checkOrigin,
  toBinaryAngle,
  wrapAngle,
  type Geodetic,
} from '../src/index';

const DEG = Math.PI / 180;
const at = (latDeg: number, lonDeg: number, altitudeM = 100): Geodetic => ({
  latitudeRad: latDeg * DEG,
  longitudeRad: lonDeg * DEG,
  altitudeM,
});

describe('nedFromGeodetic and geodeticFromNed', () => {
  const origins = [at(52.2297, 21.0122), at(-33.86, 151.21), at(0, 0, 0), at(64.15, -21.94), at(-54.8, -68.3, 30)];

  it.each(origins)('round-trips to well under a millimetre within 5 km of %o', (origin) => {
    for (const ned of [
      { x: 5000, y: 0, z: 0 },
      { x: -3535, y: 3535, z: -120 },
      { x: 0, y: -5000, z: 40 },
      { x: 1.234, y: -0.567, z: 0.89 },
    ]) {
      const back = nedFromGeodetic(origin, geodeticFromNed(origin, ned));
      expect(Math.hypot(back.x - ned.x, back.y - ned.y, back.z - ned.z)).toBeLessThan(1e-6);
    }
  });

  it('puts the origin at zero, north on x, east on y and down on z', () => {
    const origin = at(45, 10);
    expect(nedFromGeodetic(origin, origin)).toEqual({ x: 0, y: 0, z: 0 });
    const north = nedFromGeodetic(origin, at(45.001, 10));
    const east = nedFromGeodetic(origin, at(45, 10.001));
    const below = nedFromGeodetic(origin, at(45, 10, 90));
    expect([north.x > 0, north.y, east.x, east.y > 0, below.z]).toEqual([true, 0, 0, true, 10]);
  });

  // The meridian arc per degree, 111132.954 - 559.822 cos 2φ + 1.175 cos 4φ m (WGS-84).
  it.each([0, 30, 45, 60, 80])('makes a degree of latitude the meridian arc at %d°', (latDeg) => {
    const arc = 111132.954 - 559.822 * Math.cos(2 * latDeg * DEG) + 1.175 * Math.cos(4 * latDeg * DEG);
    expect(nedFromGeodetic(at(latDeg, 0), at(latDeg + 1, 0)).x).toBeCloseTo(arc, 0);
  });

  it('scales north by the meridian radius: 111131.779 m per degree at 45°', () => {
    expect(radiiOfCurvature(45 * DEG).northM * DEG).toBeCloseTo(111131.779, 2);
  });

  // A degree of longitude, 111412.84 cos φ - 93.5 cos 3φ + 0.118 cos 5φ m (WGS-84): the prime
  // vertical radius times cos φ.
  it.each([0, 30, 45, 52.23, 60, 80])('makes a degree of longitude its length at %d°', (latDeg) => {
    const [c1, c3, c5] = [1, 3, 5].map((k) => Math.cos(k * latDeg * DEG));
    expect(nedFromGeodetic(at(latDeg, 0), at(latDeg, 1)).y).toBeCloseTo(111412.84 * c1! - 93.5 * c3! + 0.118 * c5!, 0);
  });

  it('is continuous across the antimeridian, both ways', () => {
    const origin = at(-17.7, 179.999);
    const across = geodeticFromNed(origin, { x: 0, y: 500, z: 0 });
    expect(across.longitudeRad).toBeLessThan(-179.99 * DEG);
    expect(nedFromGeodetic(origin, across).y).toBeCloseTo(500, 6);
    expect(nedFromGeodetic(at(10, -179.9995), at(10, 179.9995)).y).toBeCloseTo(-radiiOfCurvature(10 * DEG).eastM * Math.cos(10 * DEG) * 0.001 * DEG, 6);
  });
});

describe('wrapAngle', () => {
  it('wraps into [-π, π)', () => {
    expect(wrapAngle(Math.PI)).toBeCloseTo(-Math.PI, 12);
    expect(wrapAngle(-Math.PI)).toBe(-Math.PI);
    expect(wrapAngle(3 * Math.PI + 0.5)).toBeCloseTo(-Math.PI + 0.5, 12);
    expect(wrapAngle(-0.25)).toBe(-0.25);
  });
});

describe('binary angles', () => {
  it('give a full turn 2^32 steps, so a step is about 9.3 mm on the equator', () => {
    expect(BINARY_ANGLE_RAD * 2 ** 32).toBe(2 * Math.PI);
    expect(BINARY_ANGLE_RAD * 6378137).toBeCloseTo(0.00933, 5);
    expect(toBinaryAngle(Math.PI / 2)).toBe(2 ** 30);
    expect(toBinaryAngle(-Math.PI / 2)).toBe(-(2 ** 30));
  });

  it('round to the nearest step, either sign', () => {
    expect(toBinaryAngle(3.4 * BINARY_ANGLE_RAD)).toBe(3);
    expect(toBinaryAngle(3.6 * BINARY_ANGLE_RAD)).toBe(4);
    expect(toBinaryAngle(-3.4 * BINARY_ANGLE_RAD)).toBe(-3);
    expect(toBinaryAngle(-3.6 * BINARY_ANGLE_RAD)).toBe(-4);
    const rad = 0.912345678;
    expect(Math.abs(fromBinaryAngle(toBinaryAngle(rad)) - rad)).toBeLessThanOrEqual(BINARY_ANGLE_RAD / 2);
  });

  it('wrap a whole turn into the int32 range', () => {
    expect(toBinaryAngle(Math.PI)).toBe(-(2 ** 31));
    expect(toBinaryAngle(2 * Math.PI + 0.3)).toBe(toBinaryAngle(0.3));
    expect(toBinaryAngle(-2 * Math.PI - 0.3)).toBe(toBinaryAngle(-0.3));
    expect(toBinaryAngle(Math.PI - BINARY_ANGLE_RAD)).toBe(2 ** 31 - 1);
  });

  it('reject an angle that is not finite', () => {
    expect(() => toBinaryAngle(Number.NaN)).toThrow(new Error('angle must be finite, got NaN'));
    expect(() => toBinaryAngle(Number.POSITIVE_INFINITY)).toThrow(/finite/);
  });
});

describe('checkOrigin', () => {
  it('accepts an origin up to 85° from the equator, any longitude and altitude', () => {
    expect(() => checkOrigin(at(85, -179.9, -400))).not.toThrow();
    expect(() => checkOrigin(at(-85, 540, 9000))).not.toThrow();
  });

  it.each([
    [at(85.01, 0), /^scenario\.origin\.latitudeRad must be within ±1\.48\d+ \(85°\), got 1\.48/],
    [{ ...at(0, 0), latitudeRad: Number.NaN }, /^scenario\.origin\.latitudeRad must be within .*, got NaN$/],
    [{ ...at(0, 0), longitudeRad: Number.POSITIVE_INFINITY }, /^scenario\.origin\.longitudeRad must be finite, got Infinity$/],
    [{ ...at(0, 0), altitudeM: Number.NaN }, /^scenario\.origin\.altitudeM must be finite, got NaN$/],
  ])('rejects %o', (origin, message) => {
    expect(() => checkOrigin(origin, 'scenario.origin')).toThrow(message);
  });
});
