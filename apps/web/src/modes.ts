import {
  FLIGHT_FLAG_NO_ALTITUDE,
  FLIGHT_FLAG_NO_HEADING,
  FLIGHT_FLAG_NO_POSITION,
  FLIGHT_FLAG_UNALIGNED,
  FLIGHT_MODE_ANGLE,
  FLIGHT_MODE_POSITION,
  type FlightMode,
} from '@dronelab/flight-wasm';
import { geodeticFromNed, rotate } from '@dronelab/physics';
import type { Place, QuadOutput, QuadTarget } from '@dronelab/scenarios';

import { homeOf } from './map';

// From true north, clockwise seen from above.
const headingRad = (output: QuadOutput) => {
  const nose = rotate(output.attitude, { x: 1, y: 0, z: 0 });
  return Math.atan2(nose.y, nose.x);
};

// What the core estimates of the pose, where it has it: POSITION from another mode holds there rather
// than flying to wherever its fields were left.
function estimatedPose(output: QuadOutput): Partial<QuadTarget> {
  const { flags, positionM } = output;
  const home = homeOf(output);
  const pose: Partial<QuadTarget> = {};
  if (home && !(flags & FLIGHT_FLAG_NO_POSITION)) {
    const { latitudeRad, longitudeRad } = geodeticFromNed(home, positionM);
    Object.assign(pose, { latitudeRad, longitudeRad });
  }
  // Above the barometer's reference, the start, which the core has before any GPS home.
  if (!(flags & FLIGHT_FLAG_NO_ALTITUDE)) pose.altitudeM = -positionM.z;
  if (!(flags & (FLIGHT_FLAG_UNALIGNED | FLIGHT_FLAG_NO_HEADING))) pose.headingRad = headingRad(output);
  return pose;
}

// A target at 0° N, 0° E has no place set, as a fix there is no fix: POSITION entered before the
// core has a position holds over the origin, rather than flying off there once it has one.
function originIfUnplaced(target: QuadTarget, origin: Place | undefined): Partial<QuadTarget> {
  if (!origin || target.latitudeRad !== 0 || target.longitudeRad !== 0) return {};
  return { latitudeRad: origin.latitudeRad, longitudeRad: origin.longitudeRad };
}

// Entering a mode takes over what the core flies at the latest output, so the switch steps neither
// the motors nor the setpoint. ANGLE takes the last collective as its throttle, unless the core has
// not aligned: its motors are then off whatever the throttle, which has to stay on for when it does.
export function enterMode(target: QuadTarget, mode: FlightMode, output: QuadOutput | undefined, origin?: Place): QuadTarget {
  if (mode === target.mode) return { ...target, mode };
  if (mode === FLIGHT_MODE_ANGLE) {
    return !output || output.flags & FLIGHT_FLAG_UNALIGNED ? { ...target, mode } : { ...target, mode, throttle: output.collective };
  }
  if (mode === FLIGHT_MODE_POSITION) return { ...target, mode, ...originIfUnplaced(target, origin), ...(output && estimatedPose(output)) };
  return { ...target, mode };
}

// A POSITION target at the place, at the altitude and heading POSITION would hold on entry.
export const flyHere = (target: QuadTarget, place: Place, output: QuadOutput | undefined): QuadTarget => ({
  ...enterMode(target, FLIGHT_MODE_POSITION, output),
  ...place,
});
