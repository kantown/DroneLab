import { FLIGHT_FLAG_UNALIGNED } from '@dronelab/flight-wasm';
import type { Quat } from '@dronelab/physics';
import type { QuadSample } from '@dronelab/scenarios';

const RAD = Math.PI / 180;

// A rotation of `deg` about body x, y or z.
export const about = (axis: 'x' | 'y' | 'z', deg: number): Quat => ({
  w: Math.cos((deg * RAD) / 2),
  x: 0,
  y: 0,
  z: 0,
  [axis]: Math.sin((deg * RAD) / 2),
});

const PID = { p: 0, i: 0, d: 0, out: 0 };

// Level, still and held, aligned with no bias, at hover; `change` overrides any of it.
export function quadSample(tS: number, change: Partial<QuadSample> = {}): QuadSample {
  return {
    tS,
    held: true,
    positionM: { x: 0, y: 0, z: 0 },
    velocityMS: { x: 0, y: 0, z: 0 },
    attitude: { w: 1, x: 0, y: 0, z: 0 },
    bodyRateRadS: { x: 0, y: 0, z: 0 },
    thrustN: { motorFrontLeft: 4, motorFrontRight: 4, motorRearRight: 4, motorRearLeft: 4 },
    target: { rollRad: 0, pitchRad: 0, yawRateRadS: 0, throttle: 0.5 },
    imu: { gyroRadS: { x: 0, y: 0, z: 0 }, accelMS2: { x: 0, y: 0, z: -9.80665 } },
    output: {
      motorFrontLeft: 0.5,
      motorFrontRight: 0.5,
      motorRearRight: 0.5,
      motorRearLeft: 0.5,
      rateSetpointRadS: { x: 0, y: 0, z: 0 },
      rollRatePid: PID,
      pitchRatePid: PID,
      yawRatePid: PID,
      flags: 0,
      attitude: { w: 1, x: 0, y: 0, z: 0 },
      gyroBiasRadS: { x: 0, y: 0, z: 0 },
    },
    ...change,
  };
}

export const unaligned = (s: QuadSample): QuadSample => ({ ...s, output: { ...s.output, flags: FLIGHT_FLAG_UNALIGNED } });
