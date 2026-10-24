import type { ControlTarget, FlightCore, FlightOutput, FlightParams, SensorFrame } from '@dronelab/flight-wasm';

import type { AxisScenario } from '../src/index';

export const scenario: AxisScenario = {
  name: 'test',
  durationS: 0.01,
  physicsDtS: 0.0005,
  controlDtS: 0.002,
  initial: { rollRad: 0.1, rollRateRadS: 0 },
  targetRollRad: 0.05,
  axis: { maxThrustN: 8, armM: 0.12, inertiaKgM2: 0.005 },
  flight: { roll: { kp: 1, ki: 2, kd: 3, iLimit: 4, outLimit: 5 }, baseThrottle: 0.5 },
  criteria: { settledFromS: 0.005, maxSettledErrorRad: 1 },
};

export const fixedOutput: FlightOutput = {
  motorLeft: 1,
  motorRight: 0,
  rollPid: { p: 0, i: 0, d: 0, out: 0 },
  flags: 0,
};

export function recordingCore() {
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
      calls.push({ sensors: { ...sensors }, target: { ...target }, dt });
      return fixedOutput;
    },
    layout: () => [],
  };
  return { core, log, calls, params: () => params };
}
