import { rotateInverse, type Quat, type Vec3 } from '@dronelab/physics';

import { checkFinite3, checkSigma } from './checks';
import { createRng } from './rng';

// White noise on each axis and a hard-iron offset, constant in body FRD.
export interface MagParams {
  sigmaUT: number;
  offsetUT: Vec3;
}

export interface MagInput {
  attitude: Quat;
  // The Earth's field in world NED.
  fieldUT: Vec3;
}

// Body FRD.
export interface MagReading {
  fieldUT: Vec3;
}

export interface Magnetometer {
  sense(input: MagInput, params: MagParams): MagReading;
}

const ZERO: Vec3 = Object.freeze({ x: 0, y: 0, z: 0 });

export const idealMagParams: MagParams = Object.freeze({ sigmaUT: 0, offsetUT: ZERO });

// HMC5883L data sheet: a 2 milligauss noise floor. No offset: hard iron belongs to the airframe, a
// fault to inject.
export const hmc5883lMagParams: MagParams = Object.freeze({ sigmaUT: 0.2, offsetUT: ZERO });

// Three normals per reading: x, y, z.
export function createMagnetometer(seed: number): Magnetometer {
  const rng = createRng(seed);
  return {
    sense(input, params) {
      checkMagParams(params);
      const body = rotateInverse(input.attitude, input.fieldUT);
      const { offsetUT: offset, sigmaUT: sigma } = params;
      return {
        fieldUT: {
          x: body.x + offset.x + sigma * rng.normal(),
          y: body.y + offset.y + sigma * rng.normal(),
          z: body.z + offset.z + sigma * rng.normal(),
        },
      };
    },
  };
}

export function checkMagParams(params: MagParams, what = 'params') {
  checkSigma(params.sigmaUT, `${what}.sigmaUT`);
  checkFinite3(params.offsetUT, `${what}.offsetUT`);
}
