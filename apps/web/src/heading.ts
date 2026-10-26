import { rotate } from '@dronelab/physics';

import type { Pose } from './scene';

const DEG = 180 / Math.PI;

// Where the nose points, clockwise from north, in whole degrees from 0 to 359.
export function headingDeg(pose: Pose): number {
  const nose = rotate(pose.attitude, { x: 1, y: 0, z: 0 });
  return (Math.round(Math.atan2(nose.y, nose.x) * DEG) + 360) % 360;
}
