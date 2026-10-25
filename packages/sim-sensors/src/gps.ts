import { geodeticFromNed, toBinaryAngle, type Geodetic, type Vec3 } from '@dronelab/physics';

import { checkPositive, checkSigma } from './checks';
import { createRng } from './rng';

// Each horizontal axis of a fix errs by white noise plus a slow wander, a first-order Gauss–Markov
// process; the velocity by white noise on each NED axis.
export interface GpsParams {
  positionSigmaM: number;
  driftSigmaM: number;
  driftTimeS: number;
  velocitySigmaMS: number;
  // No fixes while on (spec §7: "GPS: no data for 2 s").
  outage: boolean;
}

// True, in world NED from the origin.
export interface GpsInput {
  positionM: Vec3;
  velocityMS: Vec3;
}

// As the flight-core contract carries it: latitude and longitude as binary angles.
export interface GpsFix {
  latitude: number;
  longitude: number;
  velocityMS: Vec3;
}

export interface Gps {
  // Once per fix period. Null during an outage.
  sense(input: GpsInput, params: GpsParams): GpsFix | null;
}

export const idealGpsParams: GpsParams = Object.freeze({
  positionSigmaM: 0,
  driftSigmaM: 0,
  driftTimeS: 60,
  velocitySigmaMS: 0,
  outage: false,
});

// u-blox NEO-M8 data sheet: 2.5 m CEP horizontally, 0.05 m/s velocity. CEP is 1.1774 σ for a
// circular normal error, about 2.1 m per axis here. The data sheet neither splits it nor gives its
// correlation; the split and the minute it wanders over are chosen.
export const neoM8GpsParams: GpsParams = Object.freeze({
  positionSigmaM: 0.5,
  driftSigmaM: 2.06,
  driftTimeS: 60,
  velocitySigmaMS: 0.05,
  outage: false,
});

// A fix every periodS. Seven normals per fix, outage or not, so the stream does not depend on when
// one ran: drift north, east, white north, east, velocity north, east, down.
export function createGps(seed: number, origin: Geodetic, periodS: number): Gps {
  checkPositive(periodS, 'periodS');
  const rng = createRng(seed);
  let drift: { x: number; y: number } | undefined;

  return {
    sense(input, params) {
      checkGpsParams(params);
      const step = Math.exp(-periodS / params.driftTimeS);
      const innovation = params.driftSigmaM * Math.sqrt(1 - step * step);
      const [n, e] = [rng.normal(), rng.normal()];
      // The first fix draws from the stationary spread, so a run does not start on the truth.
      drift = drift
        ? { x: step * drift.x + innovation * n, y: step * drift.y + innovation * e }
        : { x: params.driftSigmaM * n, y: params.driftSigmaM * e };
      const p = input.positionM;
      const at = geodeticFromNed(origin, {
        x: p.x + drift.x + params.positionSigmaM * rng.normal(),
        y: p.y + drift.y + params.positionSigmaM * rng.normal(),
        z: p.z,
      });
      const v = input.velocityMS;
      const velocityMS = {
        x: v.x + params.velocitySigmaMS * rng.normal(),
        y: v.y + params.velocitySigmaMS * rng.normal(),
        z: v.z + params.velocitySigmaMS * rng.normal(),
      };
      if (params.outage) return null;
      return { latitude: toBinaryAngle(at.latitudeRad), longitude: toBinaryAngle(at.longitudeRad), velocityMS };
    },
  };
}

export function checkGpsParams(params: GpsParams, what = 'params') {
  checkSigma(params.positionSigmaM, `${what}.positionSigmaM`);
  checkSigma(params.driftSigmaM, `${what}.driftSigmaM`);
  checkPositive(params.driftTimeS, `${what}.driftTimeS`);
  checkSigma(params.velocitySigmaMS, `${what}.velocitySigmaMS`);
  if (typeof params.outage !== 'boolean') throw new Error(`${what}.outage must be a boolean, got ${String(params.outage)}`);
}
