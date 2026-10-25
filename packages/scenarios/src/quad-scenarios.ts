import type { FlightParams } from '@dronelab/flight-wasm';
import { defaultQuadParams, hoverCommand } from '@dronelab/physics';
import { idealImuParams } from '@dronelab/sim-sensors';

import { angleFlightParams, angleTarget, type AngleFlightParams, type QuadScenario } from './quad';

const DEG = Math.PI / 180;

// For defaultQuadParams.
const m3Flight: AngleFlightParams = Object.freeze({
  // A quarter of the rate loops' crossover, so the cascade does not fight itself.
  angleKp: 6,
  tiltRateLimitRadS: 4,
  // A unit of roll command moves each motor by maxThrustN, a torque of 4 * 5 N * 0.2 m / sqrt(2) =
  // 2.83 N m, or 471 rad/s^2 on 0.006 kg m^2. kp = 0.06 crosses over at about 23 rad/s, below the
  // motors' 33 rad/s lag pole, with a phase margin of about 50 deg. The integrator winds up while
  // held, so its limit is small.
  rollRate: Object.freeze({ kp: 0.06, ki: 0.4, kd: 0.0006, iLimit: 0.05, outLimit: 0.3 }),
  pitchRate: Object.freeze({ kp: 0.06, ki: 0.4, kd: 0.0006, iLimit: 0.05, outLimit: 0.3 }),
  // A unit of yaw command gives 4 * 5 N * 0.016 m = 0.32 N m, or 29 rad/s^2 on 0.011 kg m^2: kp =
  // 0.3 crosses over at about 8.5 rad/s. Nothing in the physics resists a yaw rate, so P alone tracks
  // it; the integrator, there for the mismatches of a real frame, only overshoots after the wind-up
  // while held, so its limit is small.
  yawRate: Object.freeze({ kp: 0.3, ki: 0.3, kd: 0, iLimit: 0.02, outLimit: 0.2 }),
  dCutoffHz: 40,
  // In free flight the tilt error follows tau_d s^3 + s^2 + kp s + ki with tau_d = m / c = 3 s (M3
  // Decisions): poles at -0.15 +- 0.087j (zeta 0.87) and -0.033 1/s. Held still for the 0.5 s window,
  // an MPU6050 spreads accelerometer readings by up to 0.46 m/s^2 and the gyro by 0.01 rad/s (100
  // seeds). The timeout ends between two windows, so float rounding in the elapsed time cannot move
  // the alignment by a whole window.
  attitude: Object.freeze({
    kp: 0.12,
    ki: 0.003,
    biasLimitRadS: 10 * DEG,
    alignSamples: 250,
    alignAccelSpreadMS2: 0.6,
    alignGyroSpreadRadS: 0.05,
    alignTimeoutS: 0.9,
  }),
});

const deepFrozen = <T extends object>(value: T): T => {
  for (const part of Object.values(value)) if (typeof part === 'object') deepFrozen(part as object);
  return Object.freeze(value);
};

// In angle mode on the IMU alone, as M3 flew.
export const quadFlight: FlightParams = deepFrozen(angleFlightParams(m3Flight));

export const quadHover: QuadScenario = Object.freeze({
  name: 'hover',
  durationS: 10,
  physicsDtS: 0.0005,
  controlDtS: 0.002,
  initial: Object.freeze({ positionM: Object.freeze({ x: 0, y: 0, z: 0 }), attitude: Object.freeze({ w: 1, x: 0, y: 0, z: 0 }) }),
  // Almost seven motor time constants, so the thrust has caught up with its command by the release.
  releaseS: 0.2,
  target: Object.freeze(angleTarget({ rollRad: 0, pitchRad: 0, yawRateRadS: 0, throttle: hoverCommand(defaultQuadParams) })),
  vehicle: defaultQuadParams,
  flight: quadFlight,
  imu: Object.freeze({ seed: 0, params: idealImuParams }),
  criteria: Object.freeze({ settledFromS: 2, maxTiltErrorRad: 0.5 * DEG, maxYawRateErrorRadS: 0.5 * DEG }),
});

export const quadRollRecovery: QuadScenario = Object.freeze({
  ...quadHover,
  name: 'roll recovery',
  initial: Object.freeze({
    ...quadHover.initial,
    attitude: Object.freeze({ w: Math.cos(10 * DEG), x: Math.sin(10 * DEG), y: 0, z: 0 }),
  }),
});
