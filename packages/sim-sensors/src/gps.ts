import { checkOrigin, geodeticFromNed, toBinaryAngle, type Geodetic, type Vec3 } from '@dronelab/physics';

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

// In the form flight-core takes it: latitude and longitude as binary angles.
export interface GpsFix {
  latitudeBam: number;
  longitudeBam: number;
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

// u-blox NEO-M8 data sheet: 2.5 m CEP horizontally and 0.05 m/s velocity, both 50% figures. A 50%
// radius is 1.1774 σ for a circular normal error, so about 2.1 m and 0.042 m/s per axis. The data
// sheet neither splits the position error nor gives its correlation; the split and the minute it
// wanders over are chosen.
export const neoM8GpsParams: GpsParams = Object.freeze({
  positionSigmaM: 0.5,
  driftSigmaM: 2.06,
  driftTimeS: 60,
  velocitySigmaMS: 0.05 / 1.1774,
  outage: false,
});

// A fix every periodS. Seven normals per fix, outage or not, so the stream does not depend on when
// one ran: drift north, east, white north, east, velocity north, east, down.
export function createGps(seed: number, origin: Geodetic, periodS: number): Gps {
  checkOrigin(origin);
  checkPositive(periodS, 'periodS');
  const rng = createRng(seed);
  // At unit variance, so a drift sigma changed mid-run scales it at once, as the other sigmas do.
  let wander: { x: number; y: number } | undefined;

  return {
    sense(input, params) {
      checkGpsParams(params);
      const step = Math.exp(-periodS / params.driftTimeS);
      const innovation = Math.sqrt(1 - step * step);
      const [n, e] = [rng.normal(), rng.normal()];
      // The first fix draws from the stationary spread, so a run does not start on the truth.
      wander = wander ? { x: step * wander.x + innovation * n, y: step * wander.y + innovation * e } : { x: n, y: e };
      const p = input.positionM;
      const at = geodeticFromNed(origin, {
        x: p.x + params.driftSigmaM * wander.x + params.positionSigmaM * rng.normal(),
        y: p.y + params.driftSigmaM * wander.y + params.positionSigmaM * rng.normal(),
        z: p.z,
      });
      const v = input.velocityMS;
      const velocityMS = {
        x: v.x + params.velocitySigmaMS * rng.normal(),
        y: v.y + params.velocitySigmaMS * rng.normal(),
        z: v.z + params.velocitySigmaMS * rng.normal(),
      };
      if (params.outage) return null;
      return { latitudeBam: toBinaryAngle(at.latitudeRad), longitudeBam: toBinaryAngle(at.longitudeRad), velocityMS };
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
