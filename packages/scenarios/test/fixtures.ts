import type { EstimatorParams } from '@dronelab/flight-wasm';
import { idealImuParams, STANDARD_GRAVITY_MS2, type ImuReading } from '@dronelab/sim-sensors';

import type { AxisEventAt, AxisFlightOutput, AxisRecording, AxisSample, AxisScenario } from '../src/index';

export const scenario: AxisScenario = {
  name: 'test',
  durationS: 0.01,
  physicsDtS: 0.0005,
  controlDtS: 0.002,
  initial: { rollRad: 0.1, rollRateRadS: 0 },
  targetRollRad: 0.05,
  axis: { maxThrustN: 8, armM: 0.12, inertiaKgM2: 0.005 },
  flight: {
    roll: { kp: 1, ki: 2, kd: 3, iLimit: 4, outLimit: 5 },
    baseThrottle: 0.5,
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
  criteria: { settledFromS: 0.005, maxSettledErrorRad: 1 },
};

// What an ideal IMU reads level and at rest.
export const levelImu: ImuReading = { gyroRadS: { x: 0, y: 0, z: 0 }, accelMS2: { x: 0, y: 0, z: -STANDARD_GRAVITY_MS2 } };

export const fixedOutput: AxisFlightOutput = {
  motorLeft: 1,
  motorRight: 0,
  rollPid: { p: 0, i: 0, d: 0, out: 0 },
  flags: 0,
  attitude: { w: 1, x: 0, y: 0, z: 0 },
  gyroBiasRadS: { x: 0, y: 0, z: 0 },
};

// Six ticks of the scenario, kicked at tick 1 and retuned at tick 2, as a version 3 file holds them:
// each sample at its tick's time, with what an ideal IMU read of its state there. Through JSON, so
// that no two paths share an object, as none do in a file.
export function axisRecording(): AxisRecording {
  const events: AxisEventAt[] = [
    { tick: 1, event: { kind: 'disturb', deltaRollRateRadS: 0.1 } },
    { tick: 2, event: { kind: 'params', flight: { ...scenario.flight, roll: { ...scenario.flight.roll, kp: 9 } } } },
  ];
  const samples = Array.from({ length: 6 }, (_, tick): AxisSample => {
    const rollRad = 0.1 - 0.01 * tick;
    const rollRateRadS = -0.5 + 0.2 * tick;
    const g = STANDARD_GRAVITY_MS2;
    return {
      tS: tick * scenario.controlDtS,
      rollRad,
      rollRateRadS,
      targetRollRad: scenario.targetRollRad,
      imu: { gyroRadS: { x: rollRateRadS, y: 0, z: 0 }, accelMS2: { x: 0, y: -g * Math.sin(rollRad), z: -g * Math.cos(rollRad) } },
      output: { ...fixedOutput, rollPid: { p: -0.1 * (tick + 1), i: 0.01 * tick, d: 0.5, out: 0.2 } },
    };
  });
  return JSON.parse(JSON.stringify({ format: 'dronelab.axis-run', version: 3, scenario, events, samples }));
}

export const badEstimatorParams: [string, Partial<EstimatorParams>, RegExp][] = [
  ['window of 0', { alignSamples: 0 }, /alignSamples must be a whole number in \[1, 4294967295\], got 0$/],
  ['fractional window', { alignSamples: 2.5 }, /alignSamples must be a whole number in \[1, 4294967295\], got 2\.5$/],
  ['window past uint32', { alignSamples: 2 ** 32 }, /alignSamples must be a whole number in \[1, 4294967295\], got 4294967296$/],
  ['NaN window', { alignSamples: Number.NaN }, /alignSamples must be a whole number/],
  ['negative kp', { kp: -1 }, /kp must be >= 0 and finite as float32, got -1$/],
  ['negative ki', { ki: -0.5 }, /ki must be >= 0 and finite as float32, got -0\.5$/],
  ['ki past float32', { ki: 1e39 }, /ki must be >= 0 and finite as float32, got 1e\+39$/],
  ['negative bias limit', { biasLimitRadS: -0.1 }, /biasLimitRadS must be >= 0 and finite as float32/],
  ['negative accel spread', { alignAccelSpreadMS2: -1 }, /alignAccelSpreadMS2 must be >= 0 and finite as float32/],
  ['negative gyro spread', { alignGyroSpreadRadS: -1 }, /alignGyroSpreadRadS must be >= 0 and finite as float32/],
  ['negative timeout', { alignTimeoutS: -1 }, /alignTimeoutS must be >= 0 and finite as float32/],
  ['NaN timeout', { alignTimeoutS: Number.NaN }, /alignTimeoutS must be >= 0 and finite as float32, got NaN$/],
];
