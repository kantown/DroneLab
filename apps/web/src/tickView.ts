import {
  decodeMessage,
  encodeMessage,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SIM_TRUTH,
  SIM_TRUTH_FLAG_HELD,
  type ControlTarget,
  type FlightMode,
  type FlightOutput,
  type Message,
  type SensorFrame,
  type SimTruth,
  type Vec3,
} from '@dronelab/flight-wasm';
import { fromBinaryAngle, geodeticFromNed, nedFromGeodetic, toBinaryAngle, type Geodetic, type Quat } from '@dronelab/physics';
import type { QuadOutput, QuadSample, QuadSensors, QuadTarget } from '@dronelab/scenarios';
import type { TickView } from '@dronelab/telemetry';

import { homeOf } from './map';

// Through the log's own encoding, so every value is the one a log of the run holds.
const logged = <M extends Message>(message: M) => decodeMessage(message.type, encodeMessage(message)) as M;

function sensorFrame({ imu, sensors }: QuadSample): SensorFrame {
  const { gps } = sensors;
  return {
    gyroRadS: imu.gyroRadS,
    accelMS2: imu.accelMS2,
    magUt: sensors.magUt,
    pressurePa: sensors.pressurePa,
    gps: { latitudeBam: toBinaryAngle(gps.latitudeRad), longitudeBam: toBinaryAngle(gps.longitudeRad), velocityMS: gps.velocityMS },
    fresh: sensors.fresh,
  };
}

function controlTarget({ latitudeRad, longitudeRad, ...rest }: QuadTarget): ControlTarget {
  return { ...rest, latitudeBam: toBinaryAngle(latitudeRad), longitudeBam: toBinaryAngle(longitudeRad) };
}

function flightOutput({ homeLatitudeRad, homeLongitudeRad, ...rest }: QuadOutput): FlightOutput {
  return { ...rest, homeLatitudeBam: toBinaryAngle(homeLatitudeRad), homeLongitudeBam: toBinaryAngle(homeLongitudeRad) };
}

function simTruth(sample: QuadSample, tick: number): SimTruth {
  const { thrustN } = sample;
  return {
    tick,
    positionM: sample.positionM,
    velocityMS: sample.velocityMS,
    attitude: sample.attitude,
    bodyRateRadS: sample.bodyRateRadS,
    thrustFrontLeftN: thrustN.motorFrontLeft,
    thrustFrontRightN: thrustN.motorFrontRight,
    thrustRearRightN: thrustN.motorRearRight,
    thrustRearLeftN: thrustN.motorRearLeft,
    flags: sample.held ? SIM_TRUTH_FLAG_HELD : 0,
  };
}

// A sim sample as its log holds it: the time to whole µs, f32 values, binary angles for latitudes and
// longitudes (docs/milestones/m5.md, Playback). So a run and its log compare equal.
export function sampleTickView(sample: QuadSample, tick: number, controlDtS: number): TickView {
  const input = logged({ type: MESSAGE_TYPE_SENSOR_FRAME, payload: { tick, dtS: controlDtS, sensors: sensorFrame(sample) } }).payload;
  return {
    tick,
    timeUs: Math.round(tick * controlDtS * 1e6),
    dtS: input.dtS,
    sensors: input.sensors,
    target: logged({ type: MESSAGE_TYPE_CONTROL_TARGET, payload: controlTarget(sample.target) }).payload,
    output: logged({ type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload: { tick, output: flightOutput(sample.output) } }).payload.output,
    truth: logged({ type: MESSAGE_TYPE_SIM_TRUTH, payload: simTruth(sample, tick) }).payload,
  };
}

const NAN = Number.NaN;
const NAN_VEC: Vec3 = Object.freeze({ x: NAN, y: NAN, z: NAN });
const NAN_QUAT: Quat = Object.freeze({ w: NAN, x: NAN, y: NAN, z: NAN });
const NAN_PID = Object.freeze({ p: NAN, i: NAN, d: NAN, out: NAN });

// What a view draws for a field its log lacks: nothing. No home and no fresh reading, which the views
// already draw as nothing; a mode no loop flies.
export const MISSING_TARGET: QuadTarget = Object.freeze({
  rollRad: NAN,
  pitchRad: NAN,
  yawRateRadS: NAN,
  throttle: NAN,
  mode: NAN as FlightMode,
  climbRateMS: NAN,
  latitudeRad: NAN,
  longitudeRad: NAN,
  altitudeM: NAN,
  headingRad: NAN,
});
const MISSING_IMU: QuadSample['imu'] = Object.freeze({ gyroRadS: NAN_VEC, accelMS2: NAN_VEC });
const MISSING_SENSORS: QuadSensors = Object.freeze({
  magUt: NAN_VEC,
  pressurePa: 0,
  gps: Object.freeze({ latitudeRad: 0, longitudeRad: 0, velocityMS: NAN_VEC }),
  fresh: 0,
});
const MISSING_OUTPUT: QuadOutput = Object.freeze({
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
  velocitySetpointMS: NAN_VEC,
  accelerationSetpointMS2: NAN_VEC,
  tiltTargetRollRad: NAN,
  tiltTargetPitchRad: NAN,
  headingTargetRad: NAN,
  collective: NAN,
  missionIndex: NAN,
  homeLatitudeRad: 0,
  homeLongitudeRad: 0,
});
const MISSING_TRUTH: Pick<QuadSample, 'positionM' | 'velocityMS' | 'attitude' | 'bodyRateRadS' | 'thrustN'> = Object.freeze({
  positionM: NAN_VEC,
  velocityMS: NAN_VEC,
  attitude: NAN_QUAT,
  bodyRateRadS: NAN_VEC,
  thrustN: Object.freeze({ motorFrontLeft: NAN, motorFrontRight: NAN, motorRearRight: NAN, motorRearLeft: NAN }),
});

export function quadTarget({ latitudeBam, longitudeBam, ...rest }: ControlTarget): QuadTarget {
  return { ...rest, latitudeRad: fromBinaryAngle(latitudeBam), longitudeRad: fromBinaryAngle(longitudeBam) };
}

function quadOutput({ homeLatitudeBam, homeLongitudeBam, ...rest }: FlightOutput): QuadOutput {
  return { ...rest, homeLatitudeRad: fromBinaryAngle(homeLatitudeBam), homeLongitudeRad: fromBinaryAngle(homeLongitudeBam) };
}

function quadSensors({ magUt, pressurePa, gps, fresh }: SensorFrame): QuadSensors {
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
  const read: Omit<QuadSample, 'held' | keyof typeof MISSING_TRUTH> = {
    tS: (view.timeUs - startUs) / 1e6,
    target: view.target ? quadTarget(view.target) : MISSING_TARGET,
    imu: view.sensors ? { gyroRadS: view.sensors.gyroRadS, accelMS2: view.sensors.accelMS2 } : MISSING_IMU,
    sensors: view.sensors ? quadSensors(view.sensors) : MISSING_SENSORS,
    output,
  };
  const { truth } = view;
  if (truth) {
    const { thrustFrontLeftN, thrustFrontRightN, thrustRearRightN, thrustRearLeftN } = truth;
    const sample: QuadSample = {
      ...read,
      held: (truth.flags & SIM_TRUTH_FLAG_HELD) !== 0,
      positionM: truth.positionM,
      velocityMS: truth.velocityMS,
      attitude: truth.attitude,
      bodyRateRadS: truth.bodyRateRadS,
      thrustN: { motorFrontLeft: thrustFrontLeftN, motorFrontRight: thrustFrontRightN, motorRearRight: thrustRearRightN, motorRearLeft: thrustRearLeftN },
    };
    return { chart: sample, scene: sample };
  }
  const chart: QuadSample = { ...read, ...MISSING_TRUTH, held: releaseTick !== undefined && view.tick < releaseTick };
  return {
    chart,
    scene: !logTruth && view.output ? { ...chart, positionM: estimatePositionM(output, origin), velocityMS: output.velocityMS, attitude: output.attitude } : chart,
  };
}
