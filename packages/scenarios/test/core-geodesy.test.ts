import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore, type Waypoint } from '@dronelab/flight-wasm';
import { BINARY_ANGLE_RAD, geodeticFromNed, nedFromGeodetic, toBinaryAngle, type Geodetic } from '@dronelab/physics';
import { expect, it } from 'vitest';

// The core's conversion against the TS geodesy the sim and the map use, so both put a point in the
// same place.
const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const core = await createFlightCore(wasm);

const DEG = Math.PI / 180;
const at = (latDeg: number, lonDeg: number): Geodetic => ({ latitudeRad: latDeg * DEG, longitudeRad: lonDeg * DEG, altitudeM: 0 });
const binary = (g: Geodetic): Waypoint => ({
  latitudeBam: toBinaryAngle(g.latitudeRad),
  longitudeBam: toBinaryAngle(g.longitudeRad),
  altitudeM: g.altitudeM,
});
const geodetic = (w: Waypoint): Geodetic => ({
  latitudeRad: w.latitudeBam * BINARY_ANGLE_RAD,
  longitudeRad: w.longitudeBam * BINARY_ANGLE_RAD,
  altitudeM: w.altitudeM,
});

it.each([
  ['45° N, 7.5° E', at(45, 7.5)],
  ['the equator and the prime meridian', at(0, 0)],
  ['33.9° S, 151.2° E', at(-33.86, 151.21)],
  ['52.2° N, 70.6° W', at(52.23, -70.6)],
  ['60° S, 179.99° W, beside the antimeridian', at(-60, -179.99)],
  ['17° S, 179.99° E, beside the antimeridian', at(-17, 179.99)],
])('matches the TS geodesy within 1 cm at 5 km around %s', (_, given) => {
  // Both start from home as a binary angle holds it.
  const home = binary(given);
  for (const [north, east] of [
    [5000, 0],
    [0, 5000],
    [-3535, 3535],
    [3535, -3535],
    [-5000, -1],
  ] as const) {
    const point = binary(geodeticFromNed(geodetic(home), { x: north, y: east, z: -12 }));
    const expected = nedFromGeodetic(geodetic(home), geodetic(point));
    const ned = core.nedFromHome(home, point);
    expect(ned?.x).toBeCloseTo(expected.x, 2);
    expect(ned?.y).toBeCloseTo(expected.y, 2);
    expect(ned?.z).toBe(-12);
  }
});

it.each(['home.latitudeBam', 'home.longitudeBam', 'point.latitudeBam', 'point.longitudeBam'])('rejects a %s that is no binary angle', (path) => {
  const [where, key] = path.split('.') as ['home' | 'point', 'latitudeBam' | 'longitudeBam'];
  const at = { latitudeBam: 0, longitudeBam: 0, altitudeM: 0 };
  for (const value of [Number.NaN, 0.5, 2 ** 31]) {
    const home = where === 'home' ? { ...at, [key]: value } : at;
    const point = where === 'point' ? { ...at, [key]: value } : at;
    expect(() => core.nedFromHome(home, point)).toThrow(`${path} must be a whole number in [-2^31, 2^31), got ${value}`);
  }
});

it('refuses a home whose latitude is out of range', () => {
  expect(core.nedFromHome({ latitudeBam: 2 ** 30 + 1, longitudeBam: 0 }, { latitudeBam: 0, longitudeBam: 0, altitudeM: 0 })).toBeNull();
});
