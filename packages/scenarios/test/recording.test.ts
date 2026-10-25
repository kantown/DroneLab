import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createAxisFlightCore, type AxisFlightCore, type AxisFlightParams } from '@dronelab/flight-wasm';
import { idealImuParams, mpu6050ImuParams, type ImuParams } from '@dronelab/sim-sensors';
import { describe, expect, expectTypeOf, it } from 'vitest';

import {
  compareAxisSamples,
  createAxisRecording,
  createAxisSim,
  isReplayable,
  parseAxisRecording,
  rollRecovery,
  runAxisScenario,
  type AxisEvent,
  type AxisRecording,
  type AxisSample,
  type LegacyAxisFlightParams,
} from '../src/index';
import { fixedOutput, levelImu, recordingCore, scenario } from './fixtures';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const DEG = Math.PI / 180;

const kick = (deltaRollRateRadS: number): AxisEvent => ({ kind: 'disturb', deltaRollRateRadS });
const withKp = (kp: number): AxisEvent => ({ kind: 'params', flight: { ...scenario.flight, roll: { ...scenario.flight.roll, kp } } });

// The fixture runs ticks 0..5; kicked at tick 1 and retuned at tick 2.
function fixtureRun() {
  const sim = createAxisSim(scenario, recordingCore().core);
  sim.step();
  sim.apply(kick(0.1));
  sim.step();
  sim.apply(withKp(9));
  while (!sim.done) sim.step();
  return sim;
}

const json = (recording: AxisRecording): unknown => JSON.parse(JSON.stringify(recording));

// What the app does with an import: run the recorded scenario and events, compare with the samples.
const replay = (recording: AxisRecording, core: AxisFlightCore) =>
  compareAxisSamples(recording.samples, runAxisScenario(recording.scenario, core, recording.events));

function parseReplayable(input: unknown): AxisRecording {
  const recording = parseAxisRecording(input);
  if (!isReplayable(recording)) throw new Error(`version ${recording.version} is not replayable`);
  return recording;
}

// A live WASM session kicked at 3 s and retuned at 3.5 s, saved as a file.
const core = await createAxisFlightCore(wasm);
const tickAt = (tS: number) => Math.round(tS / rollRecovery.controlDtS);
const live = createAxisSim(rollRecovery, core);
while (live.tick < tickAt(3)) live.step();
live.apply({ kind: 'disturb', deltaRollRateRadS: 100 * DEG });
while (live.tick < tickAt(3.5)) live.step();
live.apply({ kind: 'params', flight: { ...rollRecovery.flight, roll: { ...rollRecovery.flight.roll, ki: 0.5 } } });
while (!live.done) live.step();
const file = JSON.stringify(createAxisRecording(rollRecovery, live));

// A copy with `a.b[0].c` set to `value`; undefined deletes the key.
function edit(source: unknown, path: string, value: unknown): unknown {
  const copy = structuredClone(source);
  const keys = path.match(/[^.[\]]+/g) ?? [];
  const last = keys.pop()!;
  let target = copy as Record<string, unknown>;
  for (const key of keys) target = target[key] as Record<string, unknown>;
  if (value === undefined) delete target[last];
  else target[last] = value;
  return copy;
}

// The run as version 2 (M1) wrote it, before the estimator: none of its params or output, and a kick
// that could also step the roll. Version 1 (M0.1) had no IMU either.
function legacyFile(source: AxisRecording, version: 1 | 2): unknown {
  const flight = ({ roll, baseThrottle }: AxisFlightParams) => ({ roll, baseThrottle });
  const v2 = {
    format: source.format,
    version: 2,
    scenario: { ...source.scenario, flight: flight(source.scenario.flight) },
    events: source.events.map(({ tick, event }) => ({
      tick,
      event:
        event.kind === 'params'
          ? { kind: 'params', flight: flight(event.flight) }
          : event.kind === 'disturb'
            ? { ...event, deltaRollRad: 0.05 }
            : event,
    })),
    samples: source.samples.map(({ tS, rollRad, rollRateRadS, targetRollRad, imu, output }) => ({
      tS,
      rollRad,
      rollRateRadS,
      targetRollRad,
      imu,
      output: { motorLeft: output.motorLeft, motorRight: output.motorRight, rollPid: output.rollPid, flags: output.flags },
    })),
  };
  if (version === 2) return structuredClone(v2);
  let v1 = edit({ ...v2, version: 1 }, 'scenario.imu', undefined);
  for (const i of v2.samples.keys()) v1 = edit(v1, `samples[${i}].imu`, undefined);
  return v1;
}

describe('createAxisRecording', () => {
  it('holds the scenario, every applied event and every sample, tagged with the format', () => {
    const sim = fixtureRun();
    expect(createAxisRecording(scenario, sim)).toEqual({
      format: 'dronelab.axis-run',
      version: 3,
      scenario,
      events: [
        { tick: 1, event: kick(0.1) },
        { tick: 2, event: withKp(9) },
      ],
      samples: sim.samples,
    });
  });

  it('is a copy that later edits to the scenario and the run do not reach', () => {
    const source = structuredClone(scenario);
    const sim = createAxisSim(source, recordingCore().core);
    while (!sim.done) sim.step();
    const samples = structuredClone([...sim.samples]);
    const recording = createAxisRecording(source, { events: sim.events, samples });

    samples[0]!.rollRad = 7;
    samples.pop();
    source.flight.roll.kp = 7;
    source.initial.rollRad = 7;
    expect(recording.samples).toEqual(sim.samples);
    expect(recording.scenario).toEqual(scenario);
  });

  it('refuses a run holding a value JSON would write as null', () => {
    const sample: AxisSample = {
      tS: 0,
      rollRad: 0,
      rollRateRadS: 0,
      targetRollRad: 0,
      imu: levelImu,
      output: { ...fixedOutput, rollPid: { ...fixedOutput.rollPid, d: Number.NEGATIVE_INFINITY } },
    };
    expect(() => createAxisRecording(scenario, { events: [], samples: [sample] })).toThrow(
      new Error('samples[0].output.rollPid.d must be a finite number, got -Infinity'),
    );
  });
});

// Each one tampers with one path of a valid recording.
const PATH_ERRORS: [string, unknown, string][] = [
  ['format', undefined, 'format must be "dronelab.axis-run", got nothing'],
  ['format', 'dronelab.run', 'format must be "dronelab.axis-run", got "dronelab.run"'],
  ['version', 4, 'version must be 1, 2 or 3, got 4'],
  ['version', '2', 'version must be 1, 2 or 3, got "2"'],
  ['version', undefined, 'version must be 1, 2 or 3, got nothing'],

  ['scenario', [], 'scenario must be an object, got an array'],
  ['scenario.name', 5, 'scenario.name must be a string, got 5'],
  ...[
    'durationS',
    'physicsDtS',
    'controlDtS',
    'targetRollRad',
    'initial.rollRad',
    'initial.rollRateRadS',
    'axis.maxThrustN',
    'axis.armM',
    'axis.inertiaKgM2',
    'flight.roll.kp',
    'flight.roll.ki',
    'flight.roll.kd',
    'flight.roll.iLimit',
    'flight.roll.outLimit',
    'flight.baseThrottle',
    'flight.attitude.kp',
    'flight.attitude.ki',
    'flight.attitude.biasLimitRadS',
    'flight.attitude.alignSamples',
    'flight.attitude.alignAccelSpreadMS2',
    'flight.attitude.alignGyroSpreadRadS',
    'flight.attitude.alignTimeoutS',
    'criteria.settledFromS',
    'criteria.maxSettledErrorRad',
  ].map((field): [string, unknown, string] => [`scenario.${field}`, '1', `scenario.${field} must be a finite number, got "1"`]),
  ['scenario.durationS', null, 'scenario.durationS must be a finite number, got null'],
  ['scenario.axis.armM', undefined, 'scenario.axis.armM must be a finite number, got nothing'],
  ['scenario.flight.roll.kp', Number.POSITIVE_INFINITY, 'scenario.flight.roll.kp must be a finite number, got Infinity'],
  ['scenario.initial', 0.1, 'scenario.initial must be an object, got 0.1'],
  ['scenario.flight.roll', undefined, 'scenario.flight.roll must be an object, got nothing'],
  ['scenario.flight.attitude', undefined, 'scenario.flight.attitude must be an object, got nothing'],
  ['scenario.criteria', null, 'scenario.criteria must be an object, got null'],
  ['scenario.imu', undefined, 'scenario.imu must be an object, got nothing'],
  ['scenario.imu.seed', '1', 'scenario.imu.seed must be a finite number, got "1"'],
  ['scenario.imu.params', null, 'scenario.imu.params must be an object, got null'],
  ...['gyroSigmaRadS', 'accelSigmaMS2', 'gyroBiasRadS.x', 'gyroBiasRadS.y', 'gyroBiasRadS.z', 'accelBiasMS2.x', 'accelBiasMS2.y', 'accelBiasMS2.z'].map(
    (field): [string, unknown, string] => [`scenario.imu.params.${field}`, null, `scenario.imu.params.${field} must be a finite number, got null`],
  ),
  ['scenario.imu.params.accelBiasMS2', [], 'scenario.imu.params.accelBiasMS2 must be an object, got an array'],

  ['events', {}, 'events must be an array, got an object'],
  ['events[0]', 1, 'events[0] must be an object, got 1'],
  ['events[0].tick', undefined, 'events[0].tick must be a finite number, got nothing'],
  ['events[0].tick', '1', 'events[0].tick must be a finite number, got "1"'],
  ['events[0].tick', 1.5, 'events[0].tick must be a whole tick in [0, 5], got 1.5'],
  ['events[0].tick', -1, 'events[0].tick must be a whole tick in [0, 5], got -1'],
  ['events[1].tick', 0, 'events[1].tick must be a whole tick in [1, 5], got 0'],
  ['events[1].tick', 6, 'events[1].tick must be a whole tick in [1, 5], got 6'],
  ['events[0].event', undefined, 'events[0].event must be an object, got nothing'],
  ['events[0].event.kind', 'gust', 'events[0].event.kind must be "params", "imu" or "disturb", got "gust"'],
  ['events[0].event.kind', undefined, 'events[0].event.kind must be "params", "imu" or "disturb", got nothing'],
  ['events[0].event.deltaRollRateRadS', '0', 'events[0].event.deltaRollRateRadS must be a finite number, got "0"'],
  ['events[0].event.deltaRollRateRadS', undefined, 'events[0].event.deltaRollRateRadS must be a finite number, got nothing'],
  ['events[1].event.flight', undefined, 'events[1].event.flight must be an object, got nothing'],
  ['events[1].event.flight.roll.kd', null, 'events[1].event.flight.roll.kd must be a finite number, got null'],
  ['events[1].event.flight.baseThrottle', true, 'events[1].event.flight.baseThrottle must be a finite number, got true'],
  ['events[1].event.flight.attitude', [], 'events[1].event.flight.attitude must be an object, got an array'],
  ['events[1].event.flight.attitude.alignSamples', null, 'events[1].event.flight.attitude.alignSamples must be a finite number, got null'],

  ['samples', 'many', 'samples must be an array, got "many"'],
  ['samples[2]', null, 'samples[2] must be an object, got null'],
  ...['tS', 'rollRad', 'rollRateRadS', 'targetRollRad'].map((field): [string, unknown, string] => [
    `samples[2].${field}`,
    null,
    `samples[2].${field} must be a finite number, got null`,
  ]),
  ['samples[2].imu', undefined, 'samples[2].imu must be an object, got nothing'],
  ['samples[2].imu.accelMS2', 1, 'samples[2].imu.accelMS2 must be an object, got 1'],
  ...['gyroRadS.x', 'gyroRadS.y', 'gyroRadS.z', 'accelMS2.x', 'accelMS2.y', 'accelMS2.z'].map((field): [string, unknown, string] => [
    `samples[2].imu.${field}`,
    null,
    `samples[2].imu.${field} must be a finite number, got null`,
  ]),
  ['samples[2].output', undefined, 'samples[2].output must be an object, got nothing'],
  ['samples[2].output.motorLeft', '0.5', 'samples[2].output.motorLeft must be a finite number, got "0.5"'],
  ['samples[2].output.motorRight', null, 'samples[2].output.motorRight must be a finite number, got null'],
  ['samples[2].output.rollPid', [], 'samples[2].output.rollPid must be an object, got an array'],
  ...['p', 'i', 'd', 'out'].map((field): [string, unknown, string] => [
    `samples[2].output.rollPid.${field}`,
    null,
    `samples[2].output.rollPid.${field} must be a finite number, got null`,
  ]),
  ['samples[2].output.flags', 0.5, 'samples[2].output.flags must be a whole number in [0, 4294967295], got 0.5'],
  ['samples[2].output.flags', -1, 'samples[2].output.flags must be a whole number in [0, 4294967295], got -1'],
  ['samples[2].output.flags', 2 ** 32, 'samples[2].output.flags must be a whole number in [0, 4294967295], got 4294967296'],
  ['samples[2].output.flags', undefined, 'samples[2].output.flags must be a whole number in [0, 4294967295], got nothing'],
  ['samples[2].output.attitude', undefined, 'samples[2].output.attitude must be an object, got nothing'],
  ['samples[2].output.gyroBiasRadS', 0, 'samples[2].output.gyroBiasRadS must be an object, got 0'],
  ...['attitude.w', 'attitude.x', 'attitude.y', 'attitude.z', 'gyroBiasRadS.x', 'gyroBiasRadS.y', 'gyroBiasRadS.z'].map(
    (field): [string, unknown, string] => [`samples[2].output.${field}`, '0', `samples[2].output.${field} must be a finite number, got "0"`],
  ),
];

describe('parseAxisRecording', () => {
  const recording = createAxisRecording(scenario, fixtureRun());
  const tampered = (path: string, value: unknown) => edit(json(recording), path, value);

  it('reads back exactly what was written', () => {
    expect(parseAxisRecording(json(recording))).toEqual(recording);
  });

  it('marks a version 3 file replayable', () => {
    expect(isReplayable(parseAxisRecording(json(recording)))).toBe(true);
  });

  it('keeps only the known fields', () => {
    const input = [
      ['note', 'hello'],
      ['scenario.wind', 3],
      ['events[0].event.gust', 1],
      ['samples[0].output.extra', 2],
      ['scenario.imu.params.driftRadS', 3],
      ['samples[0].imu.gyroRadS.w', 4],
    ].reduce((value, [path, extra]) => edit(value, String(path), extra), json(recording));
    const parsed = parseAxisRecording(input);
    expect(parsed).toEqual(recording);
    expect(parsed).not.toHaveProperty('note');
    expect(parsed.scenario).not.toHaveProperty('wind');
    expect(parsed.events[0]?.event).not.toHaveProperty('gust');
    expect(parsed.samples[0]?.output).not.toHaveProperty('extra');
  });

  it.each([
    ['null', null, 'recording must be an object, got null'],
    ['an array', [], 'recording must be an object, got an array'],
    ['a string', 'dronelab.axis-run', 'recording must be an object, got "dronelab.axis-run"'],
  ])('rejects %s as the recording', (_, input, message) => {
    expect(() => parseAxisRecording(input)).toThrow(new Error(message));
  });

  it.each(PATH_ERRORS)('rejects %s = %s', (path, value, message) => {
    expect(() => parseAxisRecording(tampered(path, value))).toThrow(new Error(message));
  });

  it.each([
    ['durationS', 0.011, /^scenario: durationS \/ controlDtS must be a whole number/],
    ['controlDtS', 0.0021, /^scenario: controlDtS \/ physicsDtS must be a whole number/],
  ])('rejects a scenario whose %s the sim would refuse', (field, value, message) => {
    expect(() => parseAxisRecording(tampered(`scenario.${field}`, value))).toThrow(message);
  });

  it.each([
    ['50 million ticks', 'scenario.durationS', 1e5, 'scenario.durationS / scenario.controlDtS must be at most 300000, got 50000000'],
    ['one tick past the cap', 'scenario.durationS', 600.002, 'scenario.durationS / scenario.controlDtS must be at most 300000, got 300001'],
    [
      'a billion physics steps per tick',
      'scenario.physicsDtS',
      2e-12,
      'scenario.controlDtS / scenario.physicsDtS must be at most 100, got 1000000000',
    ],
    [
      'one physics step per tick past the cap',
      'scenario.physicsDtS',
      0.002 / 101,
      'scenario.controlDtS / scenario.physicsDtS must be at most 100, got 101',
    ],
  ])('rejects a scenario asking for %s, so a small file cannot freeze the app', (_, path, value, message) => {
    expect(() => parseAxisRecording(tampered(path, value))).toThrow(new Error(message));
  });

  const imuEvent = (params: Record<string, unknown>) => edit(json(recording), 'events[1].event', { kind: 'imu', params });

  it.each<[string, Record<string, unknown>, string]>([
    ['no params', { gyroSigmaRadS: 0 }, 'events[1].event.params.accelSigmaMS2 must be a finite number, got nothing'],
    ['a string sigma', { ...idealImuParams, gyroSigmaRadS: '0' }, 'events[1].event.params.gyroSigmaRadS must be a finite number, got "0"'],
    ['a missing bias axis', { ...idealImuParams, gyroBiasRadS: { x: 0, y: 0 } }, 'events[1].event.params.gyroBiasRadS.z must be a finite number, got nothing'],
  ])('rejects an imu event with %s', (_, params, message) => {
    expect(() => parseAxisRecording(imuEvent(params))).toThrow(new Error(message));
  });

  it('reads an imu event back', () => {
    const params: ImuParams = { ...mpu6050ImuParams, gyroBiasRadS: { x: 0.1, y: -0.2, z: 0.3 } };
    expect(parseAxisRecording(imuEvent({ ...params })).events[1]).toEqual({ tick: 2, event: { kind: 'imu', params } });
  });

  it.each([
    ['a fractional IMU seed', 'scenario.imu.seed', 1.5, 'scenario: scenario.imu.seed must be a whole number in [0, 4294967295], got 1.5'],
    [
      'a negative noise',
      'scenario.imu.params.gyroSigmaRadS',
      -1,
      'scenario: scenario.imu.params.gyroSigmaRadS must be >= 0 and finite as float32, got -1',
    ],
    ['a bias past float32', 'scenario.imu.params.accelBiasMS2.y', 1e39, 'scenario: scenario.imu.params.accelBiasMS2.y must be finite as float32, got 1e+39'],
  ])('rejects a scenario with %s, which the sim would refuse', (_, path, value, message) => {
    expect(() => parseAxisRecording(tampered(path, value))).toThrow(new Error(message));
  });

  it.each([
    ['a window of 0', 'alignSamples', 0, 'alignSamples must be a whole number in [1, 4294967295], got 0'],
    ['a fractional window', 'alignSamples', 1.5, 'alignSamples must be a whole number in [1, 4294967295], got 1.5'],
    ['a negative gain', 'ki', -1, 'ki must be >= 0 and finite as float32, got -1'],
    ['a negative tolerance', 'alignGyroSpreadRadS', -0.5, 'alignGyroSpreadRadS must be >= 0 and finite as float32, got -0.5'],
    ['a negative limit', 'biasLimitRadS', -0.1, 'biasLimitRadS must be >= 0 and finite as float32, got -0.1'],
    ['a negative timeout', 'alignTimeoutS', -1, 'alignTimeoutS must be >= 0 and finite as float32, got -1'],
  ])('rejects estimator params with %s, in the scenario or an event, at their path', (_, key, value, message) => {
    expect(() => parseAxisRecording(tampered(`scenario.flight.attitude.${key}`, value))).toThrow(
      new Error(`scenario: scenario.flight.attitude.${message}`),
    );
    expect(() => parseAxisRecording(tampered(`events[1].event.flight.attitude.${key}`, value))).toThrow(
      new Error(`events[1].flight.attitude.${message}`),
    );
  });

  it('rejects an imu event the sim would refuse on replay', () => {
    expect(() => parseAxisRecording(imuEvent({ ...idealImuParams, accelSigmaMS2: -1 }))).toThrow(
      new Error('events[1].params.accelSigmaMS2 must be >= 0 and finite as float32, got -1'),
    );
  });

  it('rejects an event the sim would refuse on replay, such as a gain that overflows float32', () => {
    expect(() => parseAxisRecording(tampered('events[1].event.flight.roll.kp', 1e39))).toThrow(
      new Error('events[1].flight must be finite as float32'),
    );
  });

  it('accepts a recording at both caps, with an event on its last tick', () => {
    let input = tampered('scenario.durationS', 600);
    input = edit(input, 'scenario.physicsDtS', 0.002 / 100);
    input = edit(input, 'events[1].tick', 300_000);
    const [first] = recording.samples;
    input = edit(input, 'samples', Array.from({ length: 300_001 }, (_, tick) => ({ ...first, tS: tick * 0.002 })));
    expect(parseAxisRecording(input)).toMatchObject({
      scenario: { durationS: 600, physicsDtS: 0.002 / 100, controlDtS: 0.002 },
      events: [{ tick: 1 }, { tick: 300_000 }],
    });
  });

  it('shortens long strings in messages', () => {
    expect(() => parseAxisRecording(tampered('format', 'x'.repeat(100)))).toThrow(
      new Error(`format must be "dronelab.axis-run", got "${'x'.repeat(40)}…"`),
    );
  });
});

describe('a version 1 or 2 recording', () => {
  const recording = createAxisRecording(scenario, fixtureRun());
  const v2 = legacyFile(recording, 2);
  const v1 = legacyFile(recording, 1);

  it('reads back exactly what version 2 wrote, not replayable', () => {
    const parsed = parseAxisRecording(v2);
    expect(parsed).toEqual(v2);
    expect(isReplayable(parsed)).toBe(false);
  });

  it('reads version 1 as the same run with the ideal IMU it had, not replayable', () => {
    expect(scenario.imu).toEqual({ seed: 0, params: idealImuParams });
    const parsed = parseAxisRecording(v1);
    expect(parsed).toEqual({ ...(v2 as object), version: 1 });
    expect(isReplayable(parsed)).toBe(false);
  });

  it('gives every version 1 parse a scenario IMU of its own', () => {
    expect(parseAxisRecording(v1).scenario.imu).not.toBe(parseAxisRecording(v1).scenario.imu);
  });

  it('holds nothing of the estimator, even from a file that has it', () => {
    const parsed = parseAxisRecording(
      [
        ['scenario.flight.attitude', scenario.flight.attitude],
        ['events[1].event.flight.attitude', scenario.flight.attitude],
        ['samples[0].output.attitude', { w: 1, x: 0, y: 0, z: 0 }],
        ['samples[0].output.gyroBiasRadS', { x: 0, y: 0, z: 0 }],
      ].reduce((value, [path, extra]) => edit(value, String(path), extra), v2),
    );
    expect(parsed).toEqual(v2);
    if (isReplayable(parsed)) throw new Error('a version 2 file is not replayable');
    expectTypeOf(parsed.scenario.flight).not.toHaveProperty('attitude');
    expectTypeOf(parsed.events[0]!.event).extract<{ kind: 'params' }>().toEqualTypeOf<{ kind: 'params'; flight: LegacyAxisFlightParams }>();
    expectTypeOf(parsed.samples[0]!.output).not.toHaveProperty('attitude');
    expectTypeOf(parsed.samples[0]!.output).not.toHaveProperty('gyroBiasRadS');
  });

  it('reads an imu event back from version 2', () => {
    const event = { kind: 'imu', params: mpu6050ImuParams };
    expect(parseAxisRecording(edit(v2, 'events[1].event', event)).events[1]).toEqual({ tick: 2, event });
  });

  it.each(
    ([2, 1] as const).flatMap((version) =>
      PATH_ERRORS.filter(([path]) => !/\.attitude|output\.gyroBiasRadS/.test(path) && (version === 2 || !/\.imu\b/.test(path))).map(
        ([path, value, message]) => [version, path, value, message] as const,
      ),
    ),
  )('rejects version %s with %s = %s at the same path as version 3', (version, path, value, message) => {
    expect(() => parseAxisRecording(edit(version === 2 ? v2 : v1, path, value))).toThrow(new Error(message));
  });

  it.each([
    [undefined, 'events[0].event.deltaRollRad must be a finite number, got nothing'],
    ['0', 'events[0].event.deltaRollRad must be a finite number, got "0"'],
  ])('rejects a kick whose roll step is %s', (value, message) => {
    expect(() => parseAxisRecording(edit(v2, 'events[0].event.deltaRollRad', value))).toThrow(new Error(message));
  });

  it.each<[string, unknown, string | RegExp]>([
    ['scenario.controlDtS', 0.0021, /^scenario: controlDtS \/ physicsDtS must be a whole number/],
    ['scenario.durationS', 1e5, 'scenario.durationS / scenario.controlDtS must be at most 300000, got 50000000'],
    ['scenario.flight.roll.kp', 1e39, 'scenario: scenario.flight must be finite as float32'],
    ['scenario.imu.params.gyroSigmaRadS', -1, 'scenario: scenario.imu.params.gyroSigmaRadS must be >= 0 and finite as float32, got -1'],
    ['events[1].tick', 6, 'events[1].tick must be a whole tick in [1, 5], got 6'],
    ['events[1].event.flight.roll.kp', 1e39, 'events[1].flight must be finite as float32'],
  ])('rejects what the sim would refuse: %s = %s', (path, value, message) => {
    expect(() => parseAxisRecording(edit(v2, path, value))).toThrow(typeof message === 'string' ? new Error(message) : message);
  });

  it.each([
    ['cut short', recording.samples.length - 1],
    ['with one sample too many', recording.samples.length + 1],
  ])('rejects samples %s in every version, as no replay catches it now', (_, count) => {
    for (const file of [json(recording), v2, v1]) {
      const { samples } = file as { samples: unknown[] };
      const resized = Array.from({ length: count }, (_, i) => samples[Math.min(i, samples.length - 1)]);
      expect(() => parseAxisRecording(edit(file, 'samples', resized))).toThrow(
        new Error(`samples must hold one sample per controller tick, 6, got ${count}`),
      );
    }
  });

  it('rejects a sample away from its tick in every version', () => {
    for (const file of [json(recording), v2, v1]) {
      expect(() => parseAxisRecording(edit(file, 'samples[3].tS', 0.0061))).toThrow(
        new Error(`samples[3].tS must be ${3 * scenario.controlDtS}, got 0.0061`),
      );
    }
  });

  it('rejects an imu event in version 1, which had no IMU', () => {
    expect(() => parseAxisRecording(edit(v1, 'events[1].event', { kind: 'imu', params: mpu6050ImuParams }))).toThrow(
      new Error('events[1].event.kind cannot be "imu" in version 1, which had no IMU'),
    );
  });

  it('ignores an IMU a version 1 file cannot have had', () => {
    const stray = { gyroRadS: { x: 9, y: 9, z: 9 }, accelMS2: { x: 9, y: 9, z: 9 } };
    let input = edit(v1, 'scenario.imu', { seed: 3, params: mpu6050ImuParams });
    input = edit(input, 'samples[0].imu', stray);
    expect(parseAxisRecording(input)).toEqual(parseAxisRecording(v1));
  });
});

describe('compareAxisSamples', () => {
  const samples = fixtureRun().samples;
  const edited = (tick: number, edit: (s: AxisSample) => void) => {
    const copy: AxisSample[] = JSON.parse(JSON.stringify(samples));
    const sample = copy[tick];
    if (sample) edit(sample);
    return copy;
  };

  it('matches identical runs', () => {
    expect(compareAxisSamples(samples, structuredClone([...samples]))).toEqual({ matches: true });
  });

  it.each<[string, (s: AxisSample) => void]>([
    ['tS', (s) => (s.tS += 1)],
    ['rollRad', (s) => (s.rollRad += 1e-12)],
    ['rollRateRadS', (s) => (s.rollRateRadS += 1)],
    ['targetRollRad', (s) => (s.targetRollRad += 1)],
    ['imu.gyroRadS.x', (s) => (s.imu.gyroRadS.x += 1)],
    ['imu.gyroRadS.y', (s) => (s.imu.gyroRadS.y += 1)],
    ['imu.gyroRadS.z', (s) => (s.imu.gyroRadS.z += 1)],
    ['imu.accelMS2.x', (s) => (s.imu.accelMS2.x += 1)],
    ['imu.accelMS2.y', (s) => (s.imu.accelMS2.y += 1)],
    ['imu.accelMS2.z', (s) => (s.imu.accelMS2.z += 1)],
    ['output.motorLeft', (s) => (s.output.motorLeft += 1)],
    ['output.motorRight', (s) => (s.output.motorRight += 1)],
    ['output.rollPid.p', (s) => (s.output.rollPid.p += 1)],
    ['output.rollPid.i', (s) => (s.output.rollPid.i += 1)],
    ['output.rollPid.d', (s) => (s.output.rollPid.d += 1)],
    ['output.rollPid.out', (s) => (s.output.rollPid.out += 1)],
    ['output.flags', (s) => (s.output.flags = 1)],
    ['output.attitude.w', (s) => (s.output.attitude.w += 1)],
    ['output.attitude.x', (s) => (s.output.attitude.x += 1)],
    ['output.attitude.y', (s) => (s.output.attitude.y += 1)],
    ['output.attitude.z', (s) => (s.output.attitude.z += 1)],
    ['output.gyroBiasRadS.x', (s) => (s.output.gyroBiasRadS.x += 1)],
    ['output.gyroBiasRadS.y', (s) => (s.output.gyroBiasRadS.y += 1)],
    ['output.gyroBiasRadS.z', (s) => (s.output.gyroBiasRadS.z += 1)],
  ])('reports a different %s at its tick', (field, edit) => {
    expect(compareAxisSamples(edited(3, edit), samples)).toMatchObject({
      matches: false,
      tick: 3,
      reason: expect.stringMatching(new RegExp(`^${field.replace(/\./g, '\\.')} differs at tick 3: `)),
    });
  });

  it('reports the first differing tick with both values', () => {
    const recorded = edited(4, (s) => (s.output.motorRight = 0.25));
    recorded[2]!.rollRad = 0.5;
    expect(compareAxisSamples(recorded, samples)).toEqual({
      matches: false,
      tick: 2,
      reason: `rollRad differs at tick 2: 0.5 recorded, ${samples[2]?.rollRad} replayed`,
    });
  });

  it('reports a length mismatch at the end of the shorter run', () => {
    expect(compareAxisSamples(samples.slice(0, 4), samples)).toEqual({
      matches: false,
      tick: 4,
      reason: 'the recording has 4 samples, the replay 6',
    });
    expect(compareAxisSamples(samples, samples.slice(0, 5))).toEqual({
      matches: false,
      tick: 5,
      reason: 'the recording has 6 samples, the replay 5',
    });
  });

  it('takes the 0 that JSON writes for -0 as equal', () => {
    const negativeZero = edited(1, (s) => (s.output.rollPid.d = -0));
    const zero = edited(1, (s) => (s.output.rollPid.d = 0));
    expect(compareAxisSamples(zero, negativeZero)).toEqual({ matches: true });
  });
});

describe('replaying a recording', () => {
  it('runs the recorded scenario and events and compares the samples', () => {
    const recording = createAxisRecording(scenario, fixtureRun());
    expect(replay(recording, recordingCore().core)).toEqual({ matches: true });
    expect(replay({ ...recording, events: [] }, recordingCore().core)).toMatchObject({ matches: false, tick: 1 });
  });

  describe('on the WASM flight core', () => {
    it('replays a live session, kicked and retuned, from its JSON file', async () => {
      // -0 from the core comes back from the file as 0.
      expect(live.samples.some((s) => Object.is(s.output.rollPid.d, -0))).toBe(true);

      const recording = parseReplayable(JSON.parse(file));
      expect(replay(recording, await createAxisFlightCore(wasm))).toEqual({ matches: true });
      expect(replay({ ...recording, events: [] }, core)).toMatchObject({ matches: false, tick: tickAt(3) });
    });

    it('replays a noisy session, kicked and with a gyro bias switched on mid-run, from its JSON file', async () => {
      const noisy = { ...rollRecovery, imu: { seed: 7, params: mpu6050ImuParams } };
      const session = createAxisSim(noisy, await createAxisFlightCore(wasm));
      session.apply(kick(30 * DEG));
      while (session.tick < tickAt(3)) session.step();
      session.apply({ kind: 'imu', params: { ...mpu6050ImuParams, gyroBiasRadS: { x: 2 * DEG, y: 0, z: 0 } } });
      while (session.tick < tickAt(4)) session.step();
      session.apply(kick(-150 * DEG));
      while (!session.done) session.step();
      // The run keeps what the estimator learned, so the replay compares it too.
      expect(session.samples.at(-1)?.output.gyroBiasRadS.x).toBeCloseTo(2 * DEG, 3);

      const recording = parseReplayable(JSON.parse(JSON.stringify(createAxisRecording(noisy, session))));
      expect(replay(recording, await createAxisFlightCore(wasm))).toEqual({ matches: true });
      expect(replay({ ...recording, events: recording.events.slice(0, 1) }, core)).toMatchObject({ matches: false, tick: tickAt(3) });
      expect(replay({ ...recording, events: recording.events.slice(0, 2) }, core)).toMatchObject({ matches: false, tick: tickAt(4) });
      expect(replay({ ...recording, scenario: { ...noisy, imu: { ...noisy.imu, seed: 8 } } }, core)).toMatchObject({ matches: false, tick: 0 });
    });

    it('replays a version 3 file exported before the axis contract took its Axis prefix', async () => {
      // Noisy, aligned at tick 24, then kicked, retuned and given a gyro bias, as the build of
      // 9f0d1ed saved it.
      const exported = JSON.parse(await readFile(new URL('./axis-run-v3.json', import.meta.url), 'utf8'));
      const recording = parseReplayable(exported);
      expect(recording.events.map((e) => e.event.kind)).toEqual(['disturb', 'params', 'imu']);
      expect(replay(recording, await createAxisFlightCore(wasm))).toEqual({ matches: true });
    });

    it('catches a tampered sample at its tick', () => {
      const edited = JSON.parse(file);
      edited.samples[tickAt(5)].output.motorLeft += 1e-6;
      expect(replay(parseReplayable(edited), core)).toMatchObject({
        matches: false,
        tick: tickAt(5),
        reason: expect.stringMatching(/^output\.motorLeft differs at tick 2500: /),
      });
    });

    it('refuses a recording cut short before it is replayed', () => {
      const edited = JSON.parse(file);
      edited.samples.pop();
      expect(() => parseAxisRecording(edited)).toThrow(new Error('samples must hold one sample per controller tick, 5001, got 5000'));
    });
  });
});
