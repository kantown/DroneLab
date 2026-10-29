import { SIM_TRUTH_FLAG_CONTACT, SIM_TRUTH_FLAG_HELD, type ControlTarget, type FlightMode, type FlightOutput, type SensorFrame, type SimTruth, type Vec3 } from '@dronelab/flight-wasm';
import { fromBinaryAngle, geodeticFromNed, nedFromGeodetic, type Geodetic, type Quat } from '@dronelab/physics';
import type { QuadOutput, QuadSample, QuadSensors, QuadTarget } from '@dronelab/scenarios';
import type { Fields, TickView } from '@dronelab/telemetry';

import { homeOf } from './map';

const NAN = Number.NaN;
export const NAN_VEC: Vec3 = Object.freeze({ x: NAN, y: NAN, z: NAN });
const NAN_QUAT: Quat = Object.freeze({ w: NAN, x: NAN, y: NAN, z: NAN });
const NAN_PID = Object.freeze({ p: NAN, i: NAN, d: NAN, out: NAN });

function compile(missing: object): (given: unknown) => unknown {
  const leaves: [string, unknown][] = [];
  const structs: [string, (given: unknown) => unknown][] = [];
  for (const [key, fallback] of Object.entries(missing)) {
    if (typeof fallback === 'object' && fallback !== null) structs.push([key, compile(fallback)]);
    else leaves.push([key, fallback]);
  }
  return (given) => {
    if (given === undefined) return missing;
    const fields = given as Record<string, unknown>;
    let copy: Record<string, unknown> | undefined;
    for (const [key, fallback] of leaves) if (fields[key] === undefined) (copy ??= { ...fields })[key] = fallback;
    for (const [key, fill] of structs) {
      const whole = fill(fields[key]);
      if (whole !== fields[key]) (copy ??= { ...fields })[key] = whole;
    }
    return copy ?? given;
  };
}

// Fills in each field a log's struct lacks, as one under another contract can lack any, from
// `missing`; a struct that lacks none comes back as itself. Built once, as it runs on every tick.
export const filler = <T extends object>(missing: T) => compile(missing) as (given: Fields<NoInfer<T>> | undefined) => T;

// What a view draws for a field its log lacks: nothing. No home, no GPS fix and no fresh reading,
// which the views already draw as nothing; a mode no loop flies.
const MISSING_CONTROL_TARGET: ControlTarget = Object.freeze({
  rollRad: NAN,
  pitchRad: NAN,
  yawRateRadS: NAN,
  throttle: NAN,
  mode: NAN as FlightMode,
  climbRateMS: NAN,
  latitudeBam: NAN,
  longitudeBam: NAN,
  altitudeM: NAN,
  headingRad: NAN,
});
const MISSING_SENSOR_FRAME: SensorFrame = Object.freeze({
  gyroRadS: NAN_VEC,
  accelMS2: NAN_VEC,
  magUt: NAN_VEC,
  pressurePa: 0,
  gps: Object.freeze({ latitudeBam: NAN, longitudeBam: NAN, velocityMS: NAN_VEC }),
  fresh: 0,
});
const MISSING_FLIGHT_OUTPUT: FlightOutput = Object.freeze({
  motorFrontLeft: NAN,
  motorFrontRight: NAN,
  motorRearRight: NAN,
  motorRearLeft: NAN,
  rateSetpointRadS: NAN_VEC,
  rollRatePid: NAN_PID,
  pitchRatePid: NAN_PID,
  yawRatePid: NAN_PID,
  flags: 0,
  attitude: NAN_QUAT,
  gyroBiasRadS: NAN_VEC,
  positionM: NAN_VEC,
  velocityMS: NAN_VEC,
  homeLatitudeBam: NAN,
  homeLongitudeBam: NAN,
  velocitySetpointMS: NAN_VEC,
  accelerationSetpointMS2: NAN_VEC,
  tiltTargetRollRad: NAN,
  tiltTargetPitchRad: NAN,
  headingTargetRad: NAN,
  collective: NAN,
  missionIndex: NAN,
});
// Its flags are left out: without them, the hold is the release marker's.
const MISSING_SIM_TRUTH: Omit<SimTruth, 'flags'> = Object.freeze({
  tick: NAN,
  positionM: NAN_VEC,
  velocityMS: NAN_VEC,
  attitude: NAN_QUAT,
  bodyRateRadS: NAN_VEC,
  thrustFrontLeftN: NAN,
  thrustFrontRightN: NAN,
  thrustRearRightN: NAN,
  thrustRearLeftN: NAN,
});

const fillTarget = filler(MISSING_CONTROL_TARGET);
const fillSensors = filler(MISSING_SENSOR_FRAME);
const fillOutput = filler(MISSING_FLIGHT_OUTPUT);
const fillTruth = filler(MISSING_SIM_TRUTH);

export const MISSING_TARGET: QuadTarget = Object.freeze(quadTarget(MISSING_CONTROL_TARGET));
const MISSING_SENSORS: QuadSensors = Object.freeze(quadSensors(MISSING_SENSOR_FRAME));
const MISSING_IMU: QuadSample['imu'] = Object.freeze({ gyroRadS: NAN_VEC, accelMS2: NAN_VEC });
const MISSING_OUTPUT: QuadOutput = Object.freeze(quadOutput(MISSING_FLIGHT_OUTPUT));
const MISSING_TRUTH: Pick<QuadSample, 'positionM' | 'velocityMS' | 'attitude' | 'bodyRateRadS' | 'thrustN'> = Object.freeze({
  positionM: NAN_VEC,
  velocityMS: NAN_VEC,
  attitude: NAN_QUAT,
  bodyRateRadS: NAN_VEC,
  thrustN: Object.freeze({ motorFrontLeft: NAN, motorFrontRight: NAN, motorRearRight: NAN, motorRearLeft: NAN }),
});

export function quadTarget(given: Fields<ControlTarget>): QuadTarget {
  const { latitudeBam, longitudeBam, ...rest } = fillTarget(given);
  return { ...rest, latitudeRad: fromBinaryAngle(latitudeBam), longitudeRad: fromBinaryAngle(longitudeBam) };
}

function quadOutput(given: Fields<FlightOutput>): QuadOutput {
  const { homeLatitudeBam, homeLongitudeBam, ...rest } = fillOutput(given);
  return { ...rest, homeLatitudeRad: fromBinaryAngle(homeLatitudeBam), homeLongitudeRad: fromBinaryAngle(homeLongitudeBam) };
}

function quadSensors(given: Fields<SensorFrame>): QuadSensors {
  const { magUt, pressurePa, gps, fresh } = fillSensors(given);
  return { magUt, pressurePa, gps: { latitudeRad: fromBinaryAngle(gps.latitudeBam), longitudeRad: fromBinaryAngle(gps.longitudeBam), velocityMS: gps.velocityMS }, fresh };
}

// The estimate is from home, and the views place a run from the origin. Before the core has a home,
// and in a log without an origin, it is drawn as the core gives it.
function estimatePositionM(output: QuadOutput, origin: Geodetic | undefined): Vec3 {
  const home = homeOf(output);
  if (!home || !origin) return output.positionM;
  return nedFromGeodetic(origin, geodeticFromNed({ ...home, altitudeM: origin.altitudeM }, output.positionM));
}

export interface LogPlace {
  // The log's start, which is t = 0.
  startUs: number;
  origin?: Geodetic;
  // Whether the log has sim truth; one from hardware has none.
  truth: boolean;
  // Of the log's release marker: what a log without truth says of the hold.
  releaseTick?: number;
}

// What the charts draw, with nothing for truth the log lacks; and what the map and the 3D view draw: in
// a log without truth the estimate for it, so the vehicle and its track still show where the core thinks
// it is. In one with truth, a tick that lost its truth has none, as the estimate is not where it was.
export interface TickSamples {
  chart: QuadSample;
  scene: QuadSample;
}

export function tickSamples(view: TickView, { startUs, origin, truth: logTruth, releaseTick }: LogPlace): TickSamples {
  const output = view.output ? quadOutput(view.output) : MISSING_OUTPUT;
  const sensors = view.sensors && fillSensors(view.sensors);
  const read: Omit<QuadSample, 'held' | 'contact' | keyof typeof MISSING_TRUTH> = {
    tS: (view.timeUs - startUs) / 1e6,
    target: view.target ? quadTarget(view.target) : MISSING_TARGET,
    imu: sensors ? { gyroRadS: sensors.gyroRadS, accelMS2: sensors.accelMS2 } : MISSING_IMU,
    sensors: sensors ? quadSensors(sensors) : MISSING_SENSORS,
    output,
    // A log does not hold the air.
    windMS: NAN_VEC,
  };
  const heldByMarker = releaseTick !== undefined && view.tick < releaseTick;
  if (view.truth) {
    const { flags } = view.truth;
    const truth = fillTruth(view.truth);
    const sample: QuadSample = {
      ...read,
      held: flags === undefined ? heldByMarker : (flags & SIM_TRUTH_FLAG_HELD) !== 0,
      contact: flags !== undefined && (flags & SIM_TRUTH_FLAG_CONTACT) !== 0,
      positionM: truth.positionM,
      velocityMS: truth.velocityMS,
      attitude: truth.attitude,
      bodyRateRadS: truth.bodyRateRadS,
      thrustN: { motorFrontLeft: truth.thrustFrontLeftN, motorFrontRight: truth.thrustFrontRightN, motorRearRight: truth.thrustRearRightN, motorRearLeft: truth.thrustRearLeftN },
    };
    return { chart: sample, scene: sample };
  }
  const chart: QuadSample = { ...read, ...MISSING_TRUTH, held: heldByMarker, contact: false };
  return {
    chart,
    scene: !logTruth && view.output ? { ...chart, positionM: estimatePositionM(output, origin), velocityMS: output.velocityMS, attitude: output.attitude } : chart,
  };
}
