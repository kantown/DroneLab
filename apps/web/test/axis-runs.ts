import { FLIGHT_FLAG_UNALIGNED } from '@dronelab/flight-wasm';
import type { AxisEventAt, AxisFlightOutput, AxisRecording, AxisScenario } from '@dronelab/scenarios';
import { idealImuParams, STANDARD_GRAVITY_MS2 } from '@dronelab/sim-sensors';

const DEG = Math.PI / 180;

// The single-axis scenario the page ran before the quad.
export const rollRecovery: AxisScenario = {
  name: 'roll recovery',
  durationS: 10,
  physicsDtS: 0.0005,
  controlDtS: 0.002,
  initial: { rollRad: 20 * DEG, rollRateRadS: 0 },
  targetRollRad: 0,
  axis: { maxThrustN: 8, armM: 0.12, inertiaKgM2: 0.005 },
  flight: {
    roll: { kp: 0.26, ki: 0, kd: 0.0365, iLimit: 0.1, outLimit: 0.5 },
    baseThrottle: 0.5,
    attitude: {
      kp: 2,
      ki: 1,
      biasLimitRadS: 10 * DEG,
      alignSamples: 250,
      alignAccelSpreadMS2: 0.6,
      alignGyroSpreadRadS: 0.05,
      alignTimeoutS: 0.8,
    },
  },
  imu: { seed: 0, params: idealImuParams },
  criteria: { settledFromS: 5, maxSettledErrorRad: 1 * DEG },
};

const UNALIGNED: AxisFlightOutput = {
  motorLeft: 0,
  motorRight: 0,
  rollPid: { p: 0, i: 0, d: 0, out: 0 },
  flags: FLIGHT_FLAG_UNALIGNED,
  attitude: { w: 1, x: 0, y: 0, z: 0 },
  gyroBiasRadS: { x: 0, y: 0, z: 0 },
};

// A version 3 file as the page wrote one, for viewing only: nothing runs the pivot any more, so the
// roll decays to the target over 0.4 s, read by an ideal IMU and estimated exactly from the end of
// the alignment window, and the events are only logged. Through JSON, as a file is read.
export function axisRecording(events: AxisEventAt[] = [], scenario: AxisScenario = rollRecovery): AxisRecording {
  const { controlDtS, targetRollRad, flight } = scenario;
  const g = STANDARD_GRAVITY_MS2;
  const samples = Array.from({ length: Math.round(scenario.durationS / controlDtS) + 1 }, (_, tick) => {
    const tS = tick * controlDtS;
    const error = (scenario.initial.rollRad - targetRollRad) * Math.exp(-tS / 0.4);
    const rollRad = targetRollRad + error;
    const rollRateRadS = -error / 0.4;
    const p = -flight.roll.kp * error;
    const output: AxisFlightOutput =
      tick + 1 < flight.attitude.alignSamples
        ? UNALIGNED
        : {
            motorLeft: flight.baseThrottle + p,
            motorRight: flight.baseThrottle - p,
            rollPid: { p, i: 0, d: 0, out: p },
            flags: 0,
            attitude: { w: Math.cos(rollRad / 2), x: Math.sin(rollRad / 2), y: 0, z: 0 },
            gyroBiasRadS: { x: 0, y: 0, z: 0 },
          };
    return {
      tS,
      rollRad,
      rollRateRadS,
      targetRollRad,
      imu: { gyroRadS: { x: rollRateRadS, y: 0, z: 0 }, accelMS2: { x: 0, y: -g * Math.sin(rollRad), z: -g * Math.cos(rollRad) } },
      output,
    };
  });
  return JSON.parse(JSON.stringify({ format: 'dronelab.axis-run', version: 3, scenario, events, samples }));
}
