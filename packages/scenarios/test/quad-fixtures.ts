import {
  FLIGHT_FLAG_UNALIGNED,
  type ControlTarget,
  type FlightCore,
  type FlightOutput,
  type FlightParams,
  type SensorFrame,
} from '@dronelab/flight-wasm';
import { idealImuParams } from '@dronelab/sim-sensors';

import type { QuadScenario } from '../src/index';

// Ticks 0..10, released two ticks after the first aligned one. Every vehicle param differs from the
// defaults, so a sim that read the defaults instead would show.
export const quadScenario: QuadScenario = {
  name: 'test',
  durationS: 0.02,
  physicsDtS: 0.0005,
  controlDtS: 0.002,
  initial: { positionM: { x: 1, y: -2, z: -3 }, attitude: { w: Math.cos(0.15), x: Math.sin(0.15), y: 0, z: 0 } },
  releaseS: 0.004,
  target: { rollRad: 0.1, pitchRad: -0.05, yawRateRadS: 0.2, throttle: 0.5 },
  vehicle: {
    massKg: 1.6,
    inertiaKgM2: { x: 0.007, y: 0.009, z: 0.015 },
    armM: 0.25,
    maxThrustN: 6,
    motorTimeConstantS: 0.04,
    yawTorquePerThrustM: 0.02,
    dragKgS: 0.4,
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
    },
  },
  imu: { seed: 0, params: idealImuParams },
  criteria: { settledFromS: 0.01, maxTiltErrorRad: 1, maxYawRateErrorRadS: 1 },
};

// Unequal, so the free body turns and drifts.
export const quadOutput: FlightOutput = {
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
};

// A core that reports unaligned before tick `alignedFrom` and quadOutput from then on.
export function quadRecordingCore(alignedFrom = 0) {
  const log: string[] = [];
  const calls: { sensors: SensorFrame; target: ControlTarget; dt: number }[] = [];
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
      return aligned ? quadOutput : { ...quadOutput, flags: FLIGHT_FLAG_UNALIGNED };
    },
    layout: () => [],
  };
  return { core, log, calls, params: () => params };
}
