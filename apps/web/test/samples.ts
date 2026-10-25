import type { AxisSample } from '@dronelab/scenarios';

// What an ideal IMU reads level and at rest.
export const levelImu: AxisSample['imu'] = { gyroRadS: { x: 0, y: 0, z: 0 }, accelMS2: { x: 0, y: 0, z: -9.80665 } };
