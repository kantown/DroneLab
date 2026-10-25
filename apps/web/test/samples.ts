import type { AxisSample } from '@dronelab/scenarios';

// What an ideal IMU reads level and at rest.
export const levelImu: AxisSample['imu'] = { gyroRadS: { x: 0, y: 0, z: 0 }, accelMS2: { x: 0, y: 0, z: -9.80665 } };

// What the estimator outputs level and with no bias learned.
export const levelEstimate: Pick<AxisSample['output'], 'attitude' | 'gyroBiasRadS'> = {
  attitude: { w: 1, x: 0, y: 0, z: 0 },
  gyroBiasRadS: { x: 0, y: 0, z: 0 },
};
