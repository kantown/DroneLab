import { FLIGHT_FLAG_FAILSAFE, FLIGHT_FLAG_UNALIGNED, type AxisFlightOutput } from '@dronelab/flight-wasm';
import { stepAxis } from '@dronelab/physics';
import { describe, expect, it } from 'vitest';

import { attitudeRollRad, evaluateAxisRun, runAxisScenario, wrapRad, type AxisSample } from '../src/index';
import { fixedOutput, levelImu, recordingCore, scenario } from './fixtures';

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
    const samples = runAxisScenario(scenario, recordingCore().core);

    let expected = scenario.initial;
    for (let i = 0; i < 4; i++) {
      expected = stepAxis(expected, fixedOutput, scenario.axis, scenario.physicsDtS);
    }
    expect(samples[0]).toMatchObject(scenario.initial);
    expect(samples[1]).toMatchObject(expected);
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
  const sample = (tS: number, rollRad: number, more: Partial<AxisSample> = {}, output: Partial<AxisFlightOutput> = {}): AxisSample => ({
    tS,
    rollRad,
    rollRateRadS: 0,
    targetRollRad: 0,
    imu: levelImu,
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

  it('measures the settled error the short way round, so a flip can settle level at 360 deg', () => {
    expect(evaluateAxisRun([sample(1, 2 * Math.PI + 0.05), sample(2, -2 * Math.PI - 0.05)], criteria).passed).toBe(true);
    expect(evaluateAxisRun([sample(1, 3, { targetRollRad: -3 })], criteria).passed).toBe(false);
    expect(evaluateAxisRun([sample(1, 3.1, { targetRollRad: -3.1 })], criteria).passed).toBe(true);
    expect(evaluateAxisRun([sample(1, 2 * Math.PI + 0.11)], criteria).passed).toBe(false);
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

  it('fails on a failsafe flag at any tick', () => {
    const failsafe = { flags: FLIGHT_FLAG_FAILSAFE };
    expect(evaluateAxisRun([sample(0, 0, {}, failsafe), sample(1, 0)], criteria).failures).toEqual(['no failsafe violated at t=0.000 s']);
    expect(evaluateAxisRun([sample(1, 0, {}, { flags: FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_UNALIGNED })], criteria).failures).toEqual([
      'no failsafe violated at t=1.000 s',
      'aligned when settled violated at t=1.000 s',
    ]);
  });

  it('fails a run still unaligned from settledFromS on, even sitting at the target', () => {
    const unaligned = { flags: FLIGHT_FLAG_UNALIGNED };
    expect(evaluateAxisRun([sample(0.998, 0, {}, unaligned), sample(1, 0)], criteria)).toEqual({ passed: true, failures: [] });
    expect(evaluateAxisRun([sample(0, 0, {}, unaligned), sample(1, 0, {}, unaligned)], criteria).failures).toEqual([
      'aligned when settled violated at t=1.000 s',
    ]);
  });

  it('fails when no sample reaches the settled window', () => {
    expect(evaluateAxisRun([sample(0.5, 0)], criteria).failures).toEqual(['no samples at or after t=1 s']);
  });
});

describe('attitudeRollRad', () => {
  const aboutX = (rad: number) => ({ w: Math.cos(rad / 2), x: Math.sin(rad / 2), y: 0, z: 0 });

  it.each([0, 0.3, -1.2, 3])('reads %s rad from a turn about x', (rad) => {
    expect(attitudeRollRad(aboutX(rad))).toBeCloseTo(rad, 12);
  });

  it('ignores a yaw before the roll', () => {
    // Yaw 0.5 rad about z, then roll 0.3 rad about the new x: q = qz * qx.
    const [cz, sz, cx, sx] = [Math.cos(0.25), Math.sin(0.25), Math.cos(0.15), Math.sin(0.15)];
    expect(attitudeRollRad({ w: cz * cx, x: cz * sx, y: sz * sx, z: sz * cx })).toBeCloseTo(0.3, 12);
  });
});

describe('wrapRad', () => {
  it.each([
    [0, 0],
    [0.5, 0.5],
    [-3, -3],
    [2 * Math.PI + 0.25, 0.25],
    [-2 * Math.PI - 0.25, -0.25],
    [6.2, 6.2 - 2 * Math.PI],
    [7 * Math.PI - 0.5, Math.PI - 0.5],
  ])('takes %s rad to %s rad', (rad, wrapped) => {
    expect(wrapRad(rad)).toBeCloseTo(wrapped, 12);
  });
});
