import { STANDARD_GRAVITY_MS2 } from '@dronelab/physics';

import { checkFinite, checkSigma } from './checks';
import { createRng } from './rng';

export interface BaroParams {
  sigmaPa: number;
  offsetPa: number;
}

export interface BaroInput {
  // Above mean sea level, up.
  altitudeM: number;
}

export interface BaroReading {
  pressurePa: number;
}

export interface Barometer {
  sense(input: BaroInput, params: BaroParams): BaroReading;
}

export const idealBaroParams: BaroParams = Object.freeze({ sigmaPa: 0, offsetPa: 0 });

// MS5611-01BA03 data sheet: 0.012 mbar RMS at OSR 4096, about 10 cm at sea level. No offset: that is
// a fault to inject, not part of the part.
export const ms5611BaroParams: BaroParams = Object.freeze({ sigmaPa: 1.2, offsetPa: 0 });

// ICAO standard atmosphere (Doc 7488), troposphere: up to 11 km.
const SEA_LEVEL_PA = 101325;
const SEA_LEVEL_K = 288.15;
const LAPSE_K_M = 0.0065;
const EXPONENT = (STANDARD_GRAVITY_MS2 * 0.0289644) / (8.31432 * LAPSE_K_M);

export function isaPressurePa(altitudeM: number): number {
  return SEA_LEVEL_PA * (1 - (LAPSE_K_M * altitudeM) / SEA_LEVEL_K) ** EXPONENT;
}

// One normal per reading.
export function createBarometer(seed: number): Barometer {
  const rng = createRng(seed);
  return {
    sense(input, params) {
      checkBaroParams(params);
      return { pressurePa: isaPressurePa(input.altitudeM) + params.offsetPa + params.sigmaPa * rng.normal() };
    },
  };
}

export function checkBaroParams(params: BaroParams, what = 'params') {
  checkSigma(params.sigmaPa, `${what}.sigmaPa`);
  checkFinite(params.offsetPa, `${what}.offsetPa`);
}
