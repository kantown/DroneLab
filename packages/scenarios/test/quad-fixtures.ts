import {
  FLIGHT_FLAG_UNALIGNED,
  FLIGHT_MODE_POSITION,
  type ControlTarget,
  type FlightCore,
  type FlightOutput,
  type FlightParams,
  type SensorFrame,
  type Waypoint,
} from '@dronelab/flight-wasm';
import { fromBinaryAngle, toBinaryAngle } from '@dronelab/physics';
import { hmc5883lMagParams, idealImuParams, ms5611BaroParams, neoM8GpsParams, type ImuReading } from '@dronelab/sim-sensors';

import type { QuadOutput, QuadScenario, QuadTarget } from '../src/index';

// Ticks 0..10, released two ticks after the first aligned one, without the navigation sensors. Every
// vehicle and flight param differs from the defaults and from the others, so a sim that read the
// defaults, or one param for another, would show.
export const quadScenario: QuadScenario = {
  name: 'test',
  durationS: 0.02,
  physicsDtS: 0.0005,
  controlDtS: 0.002,
  initial: { positionM: { x: 1, y: -2, z: -3 }, attitude: { w: Math.cos(0.15), x: Math.sin(0.15), y: 0, z: 0 } },
  releaseS: 0.004,
  target: {
    rollRad: 0.1,
    pitchRad: -0.05,
    yawRateRadS: 0.2,
    throttle: 0.5,
    mode: FLIGHT_MODE_POSITION,
    climbRateMS: 0.3,
    latitudeRad: 0.6,
    longitudeRad: -2.5,
    altitudeM: 12,
    headingRad: 1.2,
  },
  vehicle: {
    massKg: 1.6,
    inertiaKgM2: { x: 0.007, y: 0.009, z: 0.015 },
    armM: 0.25,
    maxThrustN: 6,
    motorTimeConstantS: 0.04,
    yawTorquePerThrustM: 0.02,
    dragKgS: 0.4,
    // M8's keep their defaults until a recording holds them.
    motorThrustScale: { motorFrontLeft: 1, motorFrontRight: 1, motorRearRight: 1, motorRearLeft: 1 },
    gearHeightM: 0.1,
    gearStiffnessNM: 490,
    gearDampingNSM: 22,
    propRadiusM: 0.127,
  },
  flight: {
    angleKp: 1,
    tiltRateLimitRadS: 2,
    rollRate: { kp: 1, ki: 2, kd: 3, iLimit: 4, outLimit: 5 },
    pitchRate: { kp: 6, ki: 7, kd: 8, iLimit: 9, outLimit: 10 },
    yawRate: { kp: 11, ki: 12, kd: 13, iLimit: 14, outLimit: 15 },
    dCutoffHz: 16,
    attitude: {
      kp: 2,
      ki: 1,
      biasLimitRadS: 0.2,
      alignSamples: 2,
      alignAccelSpreadMS2: 0.5,
      alignGyroSpreadRadS: 0.05,
      alignTimeoutS: 1,
      magKp: 17,
      magMinHorizontalUt: 18,
      declinationRad: 0.19,
      magOffsetUt: { x: 20, y: 21, z: 22 },
      magTimeoutS: 23,
      compensatedKp: 24,
    },
    position: { horizontalTauS: 25, verticalTauS: 26, gpsTimeoutS: 27, baroTimeoutS: 28, accelerationCutoffHz: 29 },
    navigation: {
      positionKp: 30,
      velocity: { kp: 31, ki: 32, kd: 33, iLimit: 34, outLimit: 35 },
      altitudeKp: 36,
      climb: { kp: 37, ki: 38, kd: 39, iLimit: 40, outLimit: 41 },
      hoverThrottle: 0.42,
      minCollective: 0.043,
      maxSpeedMS: 44,
      maxClimbMS: 45,
      maxDescentMS: 46,
      maxDescentAccelerationMS2: 4.7,
      maxTiltRad: 0.48,
      headingKp: 49,
      maxYawRateRadS: 5,
      acceptanceRadiusM: 51,
    },
  },
  imu: { seed: 0, params: idealImuParams },
  criteria: { settledFromS: 0.01, maxTiltErrorRad: 1, maxYawRateErrorRadS: 1 },
};

// The fixture with every navigation sensor and a mission, over ticks 0..200: five GPS fixes, 21
// pressures and 41 fields.
export const navScenario: QuadScenario = {
  ...quadScenario,
  durationS: 0.4,
  origin: { latitudeRad: 0.9, longitudeRad: 0.3, altitudeM: 250 },
  gps: { seed: 1, params: neoM8GpsParams },
  baro: { seed: 2, params: ms5611BaroParams },
  mag: { seed: 3, params: hmc5883lMagParams },
  mission: [
    { latitudeRad: 0.9001, longitudeRad: 0.3, altitudeM: 10 },
    { latitudeRad: 0.9001, longitudeRad: 0.3002, altitudeM: 15 },
  ],
  criteria: {
    ...quadScenario.criteria,
    maxPositionErrorM: 47,
    maxAltitudeErrorM: 48,
    maxEstimateErrorRad: 0.49,
    maxClimbMS: 50,
    maxAltitudeOvershootM: 51,
    mission: { maxLegS: 52, maxOvershootM: 53 },
  },
};

const HOME = { latitudeBam: 123_456_789, longitudeBam: -987_654_321 };

// Unequal motors, so the free body turns and drifts.
export const coreOutput: FlightOutput = {
  motorFrontLeft: 0.9,
  motorFrontRight: 0.1,
  motorRearRight: 0.6,
  motorRearLeft: 0.3,
  rateSetpointRadS: { x: 0, y: 0, z: 0 },
  rollRatePid: { p: 0, i: 0, d: 0, out: 0 },
  pitchRatePid: { p: 0, i: 0, d: 0, out: 0 },
  yawRatePid: { p: 0, i: 0, d: 0, out: 0 },
  flags: 0,
  attitude: { w: 1, x: 0, y: 0, z: 0 },
  gyroBiasRadS: { x: 0, y: 0, z: 0 },
  positionM: { x: 1, y: 2, z: 3 },
  velocityMS: { x: 4, y: 5, z: 6 },
  homeLatitudeBam: HOME.latitudeBam,
  homeLongitudeBam: HOME.longitudeBam,
  velocitySetpointMS: { x: 9, y: 10, z: 11 },
  accelerationSetpointMS2: { x: 12, y: 13, z: 14 },
  tiltTargetRollRad: 0.15,
  tiltTargetPitchRad: 0.16,
  headingTargetRad: 0.17,
  collective: 0.18,
  missionIndex: 19,
};

// What the sim keeps of a core output: all of it, home in radians.
export const quadOutputOf = ({ homeLatitudeBam, homeLongitudeBam, ...kept }: FlightOutput): QuadOutput => ({
  ...kept,
  homeLatitudeRad: fromBinaryAngle(homeLatitudeBam),
  homeLongitudeRad: fromBinaryAngle(homeLongitudeBam),
});
export const quadOutput = quadOutputOf(coreOutput);

const ZERO = { x: 0, y: 0, z: 0 };

// What the core is given for a target: the latitude and longitude as binary angles.
export const coreTarget = ({ latitudeRad, longitudeRad, ...rest }: QuadTarget): ControlTarget => ({
  ...rest,
  latitudeBam: toBinaryAngle(latitudeRad),
  longitudeBam: toBinaryAngle(longitudeRad),
});
// What the core is given without the navigation sensors.
export const imuFrame = (reading: ImuReading): SensorFrame => ({
  ...reading,
  magUt: ZERO,
  pressurePa: 0,
  gps: { latitudeBam: 0, longitudeBam: 0, velocityMS: ZERO },
  fresh: 0,
});

// A core that reports unaligned before tick `alignedFrom` and coreOutput from then on, and accepts
// the missions it is given unless told otherwise.
export function quadRecordingCore(alignedFrom = 0, acceptsMissions = true) {
  const log: string[] = [];
  const calls: { sensors: SensorFrame; target: ControlTarget; dt: number }[] = [];
  // `tick` is the update the load came before.
  const missions: { tick: number; waypoints: Waypoint[]; current: number }[] = [];
  let params: FlightParams | undefined;
  const core: FlightCore = {
    setParams(p) {
      log.push('setParams');
      params = p;
    },
    reset() {
      log.push('reset');
    },
    update(sensors, target, dt) {
      log.push('update');
      const aligned = calls.length >= alignedFrom;
      calls.push({ sensors: structuredClone(sensors), target: { ...target }, dt });
      return aligned ? coreOutput : { ...coreOutput, flags: FLIGHT_FLAG_UNALIGNED };
    },
    loadMission(waypoints, current) {
      log.push('loadMission');
      missions.push({ tick: calls.length, waypoints: structuredClone([...waypoints]), current });
      return acceptsMissions;
    },
    mission: () => [],
    nedFromHome: () => null,
    layout: () => [],
    values: () => [],
    messages: () => [],
    schema: () => new Uint8Array(0),
    contractHash: () => 0,
    coreId: 0,
    sourceId: 0,
    platform: 0,
  };
  return { core, log, calls, missions, params: () => params };
}
