import type { ControlTarget, FlightCore, FlightOutput, FlightParams, SensorFrame } from '@dronelab/flight-wasm';
import { stepAxis } from '@dronelab/physics';
import { describe, expect, it } from 'vitest';

import { evaluateAxisRun, runAxisScenario, type AxisSample, type AxisScenario } from '../src/index';

const scenario: AxisScenario = {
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

const fixedOutput: FlightOutput = {
  motorLeft: 1,
  motorRight: 0,
  rollPid: { p: 0, i: 0, d: 0, out: 0 },
  flags: 0,
};

function recordingCore() {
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

describe('runAxisScenario', () => {
  it('sets params and resets before the first update', () => {
    const rec = recordingCore();
    runAxisScenario(scenario, rec.core);
    expect(rec.log.slice(0, 3)).toEqual(['setParams', 'reset', 'update']);
    expect(rec.params()).toEqual(scenario.flight);
  });

  it('ticks the controller once per controlDtS with that dt and the target', () => {
    const rec = recordingCore();
    runAxisScenario(scenario, rec.core);
    expect(rec.calls).toHaveLength(6);
    expect(rec.calls.every((c) => c.dt === scenario.controlDtS)).toBe(true);
    expect(rec.calls.every((c) => c.target.rollRad === scenario.targetRollRad)).toBe(true);
  });

  it('holds the command over the physics steps between ticks', () => {
    const rec = recordingCore();
    runAxisScenario(scenario, rec.core);

    let expected = scenario.initial;
    for (let i = 0; i < 4; i++) {
      expected = stepAxis(expected, fixedOutput, scenario.axis, scenario.physicsDtS);
    }
    expect(rec.calls[0]?.sensors).toEqual(scenario.initial);
    expect(rec.calls[1]?.sensors).toEqual(expected);
  });

  it('records one sample per tick at k * controlDtS, including t = durationS', () => {
    const samples = runAxisScenario(scenario, recordingCore().core);
    expect(samples.map((s) => s.tS)).toEqual([0, 1, 2, 3, 4, 5].map((k) => k * scenario.controlDtS));
    expect(samples[0]).toMatchObject({ ...scenario.initial, targetRollRad: scenario.targetRollRad, output: fixedOutput });
  });

  it.each([
    ['not a whole number of physics steps', { controlDtS: 0.0021 }, /controlDtS/],
    ['shorter than the physics step', { controlDtS: 0.0001 }, /controlDtS/],
    ['zero', { controlDtS: 0 }, /controlDtS/],
    ['NaN', { controlDtS: Number.NaN }, /controlDtS/],
  ])('rejects a control step that is %s', (_, override, message) => {
    expect(() => runAxisScenario({ ...scenario, ...override }, recordingCore().core)).toThrow(message);
  });

  it.each([
    ['zero', { physicsDtS: 0 }],
    ['NaN', { physicsDtS: Number.NaN }],
    ['infinite', { physicsDtS: Number.POSITIVE_INFINITY }],
    ['negative', { physicsDtS: -0.0005 }],
    ['so small the ratio overflows', { physicsDtS: 1e-320 }],
  ])('rejects a physics step that is %s', (_, override) => {
    expect(() => runAxisScenario({ ...scenario, ...override }, recordingCore().core)).toThrow(/controlDtS/);
  });

  it.each([
    ['not a whole number of control steps', { durationS: 0.011 }],
    ['zero', { durationS: 0 }],
    ['infinite', { durationS: Number.POSITIVE_INFINITY }],
  ])('rejects a duration that is %s', (_, override) => {
    expect(() => runAxisScenario({ ...scenario, ...override }, recordingCore().core)).toThrow(/durationS/);
  });
});

describe('evaluateAxisRun', () => {
  const criteria = { settledFromS: 1, maxSettledErrorRad: 0.1 };
  const sample = (tS: number, rollRad: number, more: Partial<AxisSample> = {}, output: Partial<FlightOutput> = {}): AxisSample => ({
    tS,
    rollRad,
    rollRateRadS: 0,
    targetRollRad: 0,
    ...more,
    output: { ...fixedOutput, motorLeft: 0.5, motorRight: 0.5, ...output },
  });

  it('passes a clean run and ignores large roll before settling', () => {
    expect(evaluateAxisRun([sample(0, 1), sample(1, 0.05)], criteria)).toEqual({ passed: true, failures: [] });
  });

  it('fails on roll outside the limit after settling', () => {
    expect(evaluateAxisRun([sample(1, 0.1)], criteria).failures).toEqual(['settled |roll - target| violated at t=1.000 s']);
  });

  it('measures the settled error against the target', () => {
    expect(evaluateAxisRun([sample(1, 0.5, { targetRollRad: 0.45 })], criteria).passed).toBe(true);
    expect(evaluateAxisRun([sample(1, 0, { targetRollRad: 0.45 })], criteria).passed).toBe(false);
  });

  it.each([
    ['rollRad', { rollRad: Number.NaN }, {}],
    ['rollRateRadS', { rollRateRadS: Number.POSITIVE_INFINITY }, {}],
    ['motorLeft', {}, { motorLeft: Number.NaN }],
    ['motorRight', {}, { motorRight: Number.NaN }],
  ])('fails on a non-finite %s', (_, more, output) => {
    const verdict = evaluateAxisRun([sample(0, 0, more, output), sample(1, 0)], criteria);
    expect(verdict.failures).toContain('finite values violated at t=0.000 s');
  });

  it.each([
    ['left above 1', { motorLeft: 1.01 }],
    ['left below 0', { motorLeft: -0.01 }],
    ['right above 1', { motorRight: 1.01 }],
    ['right below 0', { motorRight: -0.01 }],
  ])('fails on a motor %s', (_, output) => {
    const verdict = evaluateAxisRun([sample(1, 0, {}, output)], criteria);
    expect(verdict.failures).toEqual(['motors in [0, 1] violated at t=1.000 s']);
  });

  it('fails on a failsafe flag', () => {
    expect(evaluateAxisRun([sample(1, 0, {}, { flags: 1 })], criteria).failures).toEqual(['no failsafe violated at t=1.000 s']);
  });

  it('fails when no sample reaches the settled window', () => {
    expect(evaluateAxisRun([sample(0.5, 0)], criteria).failures).toEqual(['no samples at or after t=1 s']);
  });
});
