// Spec §4 v3: a steady wind plus turbulence, a first-order Gauss–Markov process on each world axis
// standing in for a Dryden spectrum.

import { createRng } from './rng';
import type { Vec3 } from './rotation';

export interface WindParams {
  // World NED.
  meanMS: Vec3;
  turbulenceSigmaMS: number;
  turbulenceTimeS: number;
}

const ZERO: Vec3 = Object.freeze({ x: 0, y: 0, z: 0 });

export const stillAir: WindParams = Object.freeze({ meanMS: ZERO, turbulenceSigmaMS: 0, turbulenceTimeS: 1 });

export interface Wind {
  // The air's velocity at the quad over the next physics step, world NED. Params come with each
  // step so that they can change mid-run without reseeding.
  step(params: WindParams, dtS: number): Vec3;
}

// The turbulence starts at rest.
export function createWind(seed: number): Wind {
  const rng = createRng(seed);
  let gust = ZERO;
  return {
    step(params, dtS) {
      // Before any draw, so a rejected step leaves the stream where it was.
      checkWindParams(params);
      // Exact for any step: w ← a w + σ √(1 − a²) n keeps the variance at σ² and the correlation at
      // e^(−t/τ). Three normals even at sigma 0, so a change of sigma does not shift later draws.
      const a = Math.exp(-dtS / params.turbulenceTimeS);
      const s = params.turbulenceSigmaMS * Math.sqrt(1 - a * a);
      gust = { x: a * gust.x + s * rng.normal(), y: a * gust.y + s * rng.normal(), z: a * gust.z + s * rng.normal() };
      const { meanMS: mean } = params;
      return { x: mean.x + gust.x, y: mean.y + gust.y, z: mean.z + gust.z };
    },
  };
}

// Throws naming the first offending field, prefixed with `what`.
export function checkWindParams(params: WindParams, what = 'params') {
  for (const axis of ['x', 'y', 'z'] as const) {
    if (!Number.isFinite(params.meanMS[axis])) throw new Error(`${what}.meanMS.${axis} must be finite, got ${params.meanMS[axis]}`);
  }
  if (!(params.turbulenceSigmaMS >= 0 && Number.isFinite(params.turbulenceSigmaMS))) {
    throw new Error(`${what}.turbulenceSigmaMS must be >= 0 and finite, got ${params.turbulenceSigmaMS}`);
  }
  if (!(params.turbulenceTimeS > 0 && Number.isFinite(params.turbulenceTimeS))) {
    throw new Error(`${what}.turbulenceTimeS must be > 0 and finite, got ${params.turbulenceTimeS}`);
  }
}
