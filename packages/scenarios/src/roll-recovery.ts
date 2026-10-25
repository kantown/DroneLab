import { idealImuParams } from '@dronelab/sim-sensors';

import type { AxisScenario } from './axis';

const DEG = Math.PI / 180;

export const rollRecovery: AxisScenario = {
  name: 'roll recovery',
  durationS: 10,
  physicsDtS: 0.0005,
  controlDtS: 0.002,
  initial: { rollRad: 20 * DEG, rollRateRadS: 0 },
  targetRollRad: 0,
  axis: { maxThrustN: 8, armM: 0.12, inertiaKgM2: 0.005 },
  flight: {
    // Each unit of PID output gives 2 * 8 N * 0.12 m / 0.005 kg m^2 = 384 rad/s^2, so kp and kd
    // place the closed-loop poles at wn = 10 rad/s, zeta = 0.7: kp = wn^2 / 384, kd = 2 zeta wn / 384.
    // No integral term: the v0 model has no bias or disturbance to reject, and ki would only add a
    // slow third pole near -ki / kp.
    roll: { kp: 0.26, ki: 0, kd: 0.0365, iLimit: 0.1, outLimit: 0.5 },
    baseThrottle: 0.5,
    // The estimate error follows s^2 + kp s + ki: kp = 2, ki = 1 is wn = 1 rad/s, zeta = 1, so a gyro
    // bias is learned in seconds without overshoot. Over the 0.5 s window a 10 deg/s turn from 20 deg
    // spreads accelerometer y by 0.8 m/s^2, past the tolerance; MPU6050 noise (sigma 0.06 m/s^2)
    // stays well inside it. The timeout ends between two windows, so float rounding in the elapsed
    // time cannot move the alignment by a whole window.
    attitude: {
      kp: 2,
      ki: 1,
      biasLimitRadS: 10 * DEG,
      alignSamples: 250,
      alignAccelSpreadMS2: 0.6,
      alignGyroSpreadRadS: 0.05,
      alignTimeoutS: 0.8,
    },
  },
  imu: { seed: 0, params: idealImuParams },
  criteria: { settledFromS: 5, maxSettledErrorRad: 1 * DEG },
};
