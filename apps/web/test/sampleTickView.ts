import {
  decodeMessage,
  encodeMessage,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SIM_TRUTH,
  SIM_TRUTH_FLAG_CONTACT,
  SIM_TRUTH_FLAG_HELD,
  type ControlTarget,
  type FlightOutput,
  type Message,
  type SensorFrame,
  type SimTruth,
} from '@dronelab/flight-wasm';
import { toBinaryAngle } from '@dronelab/physics';
import type { QuadOutput, QuadSample, QuadTarget } from '@dronelab/scenarios';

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
    flags: (sample.held ? SIM_TRUTH_FLAG_HELD : 0) | (sample.contact ? SIM_TRUTH_FLAG_CONTACT : 0),
  };
}

// A tick view of a log under this contract: every struct it has is whole.
export interface SimTickView {
  tick: number;
  timeUs: number;
  dtS?: number;
  sensors?: SensorFrame;
  target?: ControlTarget;
  output?: FlightOutput;
  truth?: SimTruth;
}

// A sim sample as its log holds it: the time to whole µs, f32 values, binary angles for latitudes and
// longitudes (docs/milestones/m5.md, Playback). So a run and its log compare equal.
export function sampleTickView(sample: QuadSample, tick: number, controlDtS: number): SimTickView {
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
