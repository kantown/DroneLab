import { rotateInverse, type Quat, type Vec3 } from '@dronelab/physics';

import { checkFinite3, checkSigma } from './checks';
import { createRng } from './rng';

// White noise on each axis and a hard-iron offset, constant in body FRD.
export interface MagParams {
  sigmaUt: number;
  offsetUt: Vec3;
}

export interface MagInput {
  attitude: Quat;
  // The Earth's field in world NED.
  fieldUt: Vec3;
}

// Body FRD.
export interface MagReading {
  fieldUt: Vec3;
}

export interface Magnetometer {
  sense(input: MagInput, params: MagParams): MagReading;
}

const ZERO: Vec3 = Object.freeze({ x: 0, y: 0, z: 0 });

export const idealMagParams: MagParams = Object.freeze({ sigmaUt: 0, offsetUt: ZERO });

// HMC5883L data sheet: a 2 milligauss noise floor. No offset: hard iron belongs to the airframe, a
// fault to inject.
export const hmc5883lMagParams: MagParams = Object.freeze({ sigmaUt: 0.2, offsetUt: ZERO });

// Three normals per reading: x, y, z.
export function createMagnetometer(seed: number): Magnetometer {
  const rng = createRng(seed);
  return {
    sense(input, params) {
      checkMagParams(params);
      const body = rotateInverse(input.attitude, input.fieldUt);
      const { offsetUt: offset, sigmaUt: sigma } = params;
      return {
        fieldUt: {
          x: body.x + offset.x + sigma * rng.normal(),
          y: body.y + offset.y + sigma * rng.normal(),
          z: body.z + offset.z + sigma * rng.normal(),
        },
      };
    },
  };
}

export function checkMagParams(params: MagParams, what = 'params') {
  checkSigma(params.sigmaUt, `${what}.sigmaUt`);
  checkFinite3(params.offsetUt, `${what}.offsetUt`);
}
