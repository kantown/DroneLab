import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore, type FlightCore } from '@dronelab/flight-wasm';
import { idealImuParams, mpu6050ImuParams, type ImuParams } from '@dronelab/sim-sensors';
import { describe, expect, it } from 'vitest';

import {
  compareAxisSamples,
  createAxisRecording,
  createAxisSim,
  parseAxisRecording,
  rollRecovery,
  runAxisScenario,
  type AxisEvent,
  type AxisRecording,
  type AxisSample,
} from '../src/index';
import { fixedOutput, levelImu, recordingCore, scenario } from './fixtures';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const DEG = Math.PI / 180;

const kick = (deltaRollRad: number): AxisEvent => ({ kind: 'disturb', deltaRollRad, deltaRollRateRadS: 0 });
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
const replay = (recording: AxisRecording, core: FlightCore) =>
  compareAxisSamples(recording.samples, runAxisScenario(recording.scenario, core, recording.events));

// A live WASM session kicked at 3 s and retuned at 3.5 s, saved as a file.
const core = await createFlightCore(wasm);
const tickAt = (tS: number) => Math.round(tS / rollRecovery.controlDtS);
const live = createAxisSim(rollRecovery, core);
while (live.tick < tickAt(3)) live.step();
live.apply({ kind: 'disturb', deltaRollRad: 10 * DEG, deltaRollRateRadS: 0 });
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

describe('createAxisRecording', () => {
  it('holds the scenario, every applied event and every sample, tagged with the format', () => {
    const sim = fixtureRun();
    expect(createAxisRecording(scenario, sim)).toEqual({
      format: 'dronelab.axis-run',
      version: 2,
      scenario,
      events: [
        { tick: 1, event: kick(0.1) },
        { tick: 2, event: withKp(9) },
      ],
      samples: sim.samples,
    });
  });

  it('is a copy that later steps and edits to the scenario do not reach', () => {
    const source = structuredClone(scenario);
    const sim = createAxisSim(source, recordingCore().core);
    sim.step();
    const recording = createAxisRecording(source, sim);

    sim.step();
    source.flight.roll.kp = 7;
    source.initial.rollRad = 7;
    expect(recording.samples).toHaveLength(1);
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

describe('parseAxisRecording', () => {
  const recording = createAxisRecording(scenario, fixtureRun());
  const tampered = (path: string, value: unknown) => edit(json(recording), path, value);

  it('reads back exactly what was written', () => {
    expect(parseAxisRecording(json(recording))).toEqual(recording);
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

  it.each<[string, unknown, string]>([
    ['format', undefined, 'format must be "dronelab.axis-run", got nothing'],
    ['format', 'dronelab.run', 'format must be "dronelab.axis-run", got "dronelab.run"'],
    ['version', 3, 'version must be 1 or 2, got 3'],
    ['version', '2', 'version must be 1 or 2, got "2"'],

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
      'criteria.settledFromS',
      'criteria.maxSettledErrorRad',
    ].map((field): [string, unknown, string] => [`scenario.${field}`, '1', `scenario.${field} must be a finite number, got "1"`]),
    ['scenario.durationS', null, 'scenario.durationS must be a finite number, got null'],
    ['scenario.axis.armM', undefined, 'scenario.axis.armM must be a finite number, got nothing'],
    ['scenario.flight.roll.kp', Number.POSITIVE_INFINITY, 'scenario.flight.roll.kp must be a finite number, got Infinity'],
    ['scenario.initial', 0.1, 'scenario.initial must be an object, got 0.1'],
    ['scenario.flight.roll', undefined, 'scenario.flight.roll must be an object, got nothing'],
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
    ['events[0].event.deltaRollRad', null, 'events[0].event.deltaRollRad must be a finite number, got null'],
    ['events[0].event.deltaRollRateRadS', '0', 'events[0].event.deltaRollRateRadS must be a finite number, got "0"'],
    ['events[1].event.flight', undefined, 'events[1].event.flight must be an object, got nothing'],
    ['events[1].event.flight.roll.kd', null, 'events[1].event.flight.roll.kd must be a finite number, got null'],
    ['events[1].event.flight.baseThrottle', true, 'events[1].event.flight.baseThrottle must be a finite number, got true'],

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
  ])('rejects %s = %s', (path, value, message) => {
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

describe('a version 1 recording', () => {
  // As M0.1 wrote it: no IMU in the scenario or in the samples.
  const v1 = () => {
    const recording = JSON.parse(file);
    recording.version = 1;
    delete recording.scenario.imu;
    for (const sample of recording.samples) delete sample.imu;
    return recording;
  };

  it('imports as version 2 of the same run, with the ideal IMU it had', () => {
    expect(rollRecovery.imu.params).toBe(idealImuParams);
    expect(parseAxisRecording(v1())).toEqual(parseAxisRecording(JSON.parse(file)));
  });

  it('replays as before', async () => {
    expect(replay(parseAxisRecording(v1()), await createFlightCore(wasm))).toEqual({ matches: true });
  });

  it('rejects an imu event, which a version 1 file cannot have had', () => {
    const recording = v1();
    recording.events[1].event = { kind: 'imu', params: mpu6050ImuParams };
    expect(() => parseAxisRecording(recording)).toThrow(new Error('events[1].event.kind cannot be "imu" in version 1, which had no IMU'));
  });

  it('ignores an imu a version 1 file cannot have had', () => {
    const recording = v1();
    recording.scenario.imu = { seed: 3, params: mpu6050ImuParams };
    expect(parseAxisRecording(recording).scenario.imu).toEqual({ seed: 0, params: idealImuParams });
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

      const recording = parseAxisRecording(JSON.parse(file));
      expect(replay(recording, await createFlightCore(wasm))).toEqual({ matches: true });
      expect(replay({ ...recording, events: [] }, core)).toMatchObject({ matches: false, tick: tickAt(3) });
    });

    it('replays a noisy session with a gyro bias switched on mid-run from its JSON file', async () => {
      const noisy = { ...rollRecovery, imu: { seed: 7, params: mpu6050ImuParams } };
      const session = createAxisSim(noisy, await createFlightCore(wasm));
      while (session.tick < tickAt(3)) session.step();
      session.apply({ kind: 'imu', params: { ...mpu6050ImuParams, gyroBiasRadS: { x: 2 * DEG, y: 0, z: 0 } } });
      while (!session.done) session.step();

      const recording = parseAxisRecording(JSON.parse(JSON.stringify(createAxisRecording(noisy, session))));
      expect(replay(recording, await createFlightCore(wasm))).toEqual({ matches: true });
      expect(replay({ ...recording, events: [] }, core)).toMatchObject({ matches: false, tick: tickAt(3) });
      expect(replay({ ...recording, scenario: { ...noisy, imu: { ...noisy.imu, seed: 8 } } }, core)).toMatchObject({ matches: false, tick: 0 });
    });

    it('catches a tampered sample at its tick', () => {
      const edited = JSON.parse(file);
      edited.samples[tickAt(5)].output.motorLeft += 1e-6;
      expect(replay(parseAxisRecording(edited), core)).toMatchObject({
        matches: false,
        tick: tickAt(5),
        reason: expect.stringMatching(/^output\.motorLeft differs at tick 2500: /),
      });
    });

    it('catches a recording cut short', () => {
      const edited = JSON.parse(file);
      edited.samples.pop();
      expect(replay(parseAxisRecording(edited), core)).toEqual({
        matches: false,
        tick: 5000,
        reason: 'the recording has 5000 samples, the replay 5001',
      });
    });
  });
});
