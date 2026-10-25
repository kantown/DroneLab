import { describe, expect, it } from 'vitest';

import { dipoleField } from '../src/index';

const DEG = Math.PI / 180;
// Where IGRF-13's 2020 dipole axis leaves the sphere in the north, from its degree-1 terms: the
// field there points straight down.
const G = { g10: -29404.8, g11: -1450.9, h11: 4652.5 };
const B0 = Math.hypot(G.g10, G.g11, G.h11);
const pole = { lat: Math.PI / 2 - Math.acos(-G.g10 / B0), lon: Math.atan2(-G.h11, -G.g11) };

// The initial great-circle bearing from a point to another, clockwise from north.
const bearing = (lat: number, lon: number, toLat: number, toLon: number) =>
  Math.atan2(Math.sin(toLon - lon) * Math.cos(toLat), Math.cos(lat) * Math.sin(toLat) - Math.sin(lat) * Math.cos(toLat) * Math.cos(toLon - lon));
// Angular distance between two points.
const arc = (lat: number, lon: number, toLat: number, toLon: number) =>
  Math.acos(Math.sin(lat) * Math.sin(toLat) + Math.cos(lat) * Math.cos(toLat) * Math.cos(toLon - lon));

describe('dipoleField', () => {
  it('has its northern pole at 80.6°N 72.7°W, where it points straight down at twice the equatorial strength', () => {
    expect(pole.lat / DEG).toBeCloseTo(80.59, 2);
    expect(pole.lon / DEG).toBeCloseTo(-72.68, 2);
    const at = dipoleField(pole.lat, pole.lon);
    expect(at.inclinationRad / DEG).toBeCloseTo(90, 6);
    expect(Math.hypot(at.fieldUT.x, at.fieldUT.y, at.fieldUT.z)).toBeCloseTo((2 * B0) / 1000, 6);
  });

  it('is horizontal on the geomagnetic equator, at the equatorial strength, pointing at the pole', () => {
    for (const k of [0, 1, 2, 3, 4, 5]) {
      // A quarter turn from the pole, along the meridian through it and then round the equator.
      const lon = pole.lon + (k * Math.PI) / 3;
      const lat = Math.atan(-Math.cos(lon - pole.lon) / Math.tan(pole.lat));
      expect(arc(lat, lon, pole.lat, pole.lon) / DEG).toBeCloseTo(90, 9);
      const at = dipoleField(lat, lon);
      expect(at.inclinationRad / DEG).toBeCloseTo(0, 6);
      expect(Math.hypot(at.fieldUT.x, at.fieldUT.y, at.fieldUT.z)).toBeCloseTo(B0 / 1000, 6);
    }
  });

  it.each([
    [52.23, 21.01],
    [-33.87, 151.21],
    [40.71, -74.01],
    [64.15, -21.94],
    [-54.8, -68.3],
    [1.35, 103.82],
  ])('points its declination along the great circle to the pole at %d°, %d°', (latDeg, lonDeg) => {
    const [lat, lon] = [latDeg * DEG, lonDeg * DEG];
    const at = dipoleField(lat, lon);
    expect(at.declinationRad).toBeCloseTo(bearing(lat, lon, pole.lat, pole.lon), 9);
    expect(at.declinationRad).toBeCloseTo(Math.atan2(at.fieldUT.y, at.fieldUT.x), 12);
    // Down in the north of the dipole, up in its south.
    expect(Math.sign(at.fieldUT.z)).toBe(Math.sign(Math.PI / 2 - arc(lat, lon, pole.lat, pole.lon)));
  });
});
