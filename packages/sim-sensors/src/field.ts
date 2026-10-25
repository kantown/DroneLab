import type { Vec3 } from '@dronelab/physics';

// IGRF-13 at epoch 2020.0, degree 1 (Alken et al., Earth Planets Space 73:49, 2021), in nT: the
// tilted dipole, about 30 µT at the equator and twice that at the poles.
const G10 = -29404.8;
const G11 = -1450.9;
const H11 = 4652.5;

export interface EarthField {
  // World NED.
  fieldUt: Vec3;
  // Of the field's horizontal part from true north, clockwise.
  declinationRad: number;
  // Of the field below the horizontal.
  inclinationRad: number;
}

// On the reference sphere, with the geodetic latitude standing in for the geocentric one (within
// 0.2°): both far inside how far a dipole is from the real field.
export function dipoleField(latitudeRad: number, longitudeRad: number): EarthField {
  const colatitude = Math.PI / 2 - latitudeRad;
  const [sinT, cosT] = [Math.sin(colatitude), Math.cos(colatitude)];
  const equatorial = G11 * Math.cos(longitudeRad) + H11 * Math.sin(longitudeRad);
  // B = -grad V for V = a (g10 cos θ + (g11 cos λ + h11 sin λ) sin θ) at r = a.
  const north = -G10 * sinT + equatorial * cosT;
  const east = G11 * Math.sin(longitudeRad) - H11 * Math.cos(longitudeRad);
  const down = -2 * (G10 * cosT + equatorial * sinT);
  return {
    fieldUt: { x: north / 1000, y: east / 1000, z: down / 1000 },
    declinationRad: Math.atan2(east, north),
    inclinationRad: Math.atan2(down, Math.hypot(north, east)),
  };
}
