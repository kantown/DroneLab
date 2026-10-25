// Spec §8: the physics runs in local NED; latitude and longitude are derived from it, never fed back.

import type { Vec3 } from './rotation';

// WGS-84 (NIMA TR8350.2).
const SEMI_MAJOR_AXIS_M = 6378137;
const FLATTENING = 1 / 298.257223563;
const ECCENTRICITY_SQ = FLATTENING * (2 - FLATTENING);

// Altitude in metres, up.
export interface Geodetic {
  latitudeRad: number;
  longitudeRad: number;
  altitudeM: number;
}

// The meridian radius (along north) and the prime vertical radius (along east) at a latitude.
export function radiiOfCurvature(latitudeRad: number): { northM: number; eastM: number } {
  const s = Math.sin(latitudeRad);
  const w = Math.sqrt(1 - ECCENTRICITY_SQ * s * s);
  return { northM: (SEMI_MAJOR_AXIS_M * (1 - ECCENTRICITY_SQ)) / w ** 3, eastM: SEMI_MAJOR_AXIS_M / w };
}

// Into [-π, π).
export function wrapAngle(rad: number): number {
  return rad - 2 * Math.PI * Math.floor((rad + Math.PI) / (2 * Math.PI));
}

// Flat earth: the tangent plane at the reference, scaled by its radii of curvature. The error grows
// as d² tan φ / R, about 15 cm at 1 km at 45°, which stays harmless only while flight-core converts
// with these same formulas.
export function nedFromGeodetic(reference: Geodetic, point: Geodetic): Vec3 {
  const { northM, eastM } = radiiOfCurvature(reference.latitudeRad);
  return {
    x: (point.latitudeRad - reference.latitudeRad) * northM,
    y: wrapAngle(point.longitudeRad - reference.longitudeRad) * eastM * Math.cos(reference.latitudeRad),
    z: reference.altitudeM - point.altitudeM,
  };
}

export function geodeticFromNed(reference: Geodetic, positionM: Vec3): Geodetic {
  const { northM, eastM } = radiiOfCurvature(reference.latitudeRad);
  return {
    latitudeRad: reference.latitudeRad + positionM.x / northM,
    longitudeRad: wrapAngle(reference.longitudeRad + positionM.y / (eastM * Math.cos(reference.latitudeRad))),
    altitudeM: reference.altitudeM - positionM.z,
  };
}

// The form a latitude or longitude takes for flight-core, whose float32 resolves one only to tens of
// centimetres (CLAUDE.md MUST 2): an int32 with a full turn in 2^32 steps, about 9.3 mm a step on the
// equator.
export const BINARY_ANGLE_RAD = Math.PI / 2 ** 31;

// The nearest step, wrapped into the int32 range, so a whole turn more is the same angle.
export function toBinaryAngle(rad: number): number {
  if (!Number.isFinite(rad)) throw new Error(`angle must be finite, got ${rad}`);
  return Math.round(rad / BINARY_ANGLE_RAD) | 0;
}

export const fromBinaryAngle = (angle: number) => angle * BINARY_ANGLE_RAD;

// Past it the east scale, 1 / cos φ, runs away, and MapLibre's Web Mercator ends at about 85.05°.
export const MAX_ORIGIN_LATITUDE_RAD = (85 * Math.PI) / 180;

// Throws naming the first offending field, prefixed with `what`.
export function checkOrigin(origin: Geodetic, what = 'origin') {
  if (!(Math.abs(origin.latitudeRad) <= MAX_ORIGIN_LATITUDE_RAD)) {
    throw new Error(`${what}.latitudeRad must be within ±${MAX_ORIGIN_LATITUDE_RAD} (85°), got ${origin.latitudeRad}`);
  }
  if (!Number.isFinite(origin.longitudeRad)) throw new Error(`${what}.longitudeRad must be finite, got ${origin.longitudeRad}`);
  if (!Number.isFinite(origin.altitudeM)) throw new Error(`${what}.altitudeM must be finite, got ${origin.altitudeM}`);
}
