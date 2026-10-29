import { readFile } from 'node:fs/promises';

import { idealImuParams, mpu6050ImuParams, type ImuParams } from '@dronelab/sim-sensors';
import { describe, expect, expectTypeOf, it } from 'vitest';

import { parseAxisRecording, type AxisFlightParams, type AxisRecording, type ImuEstimatorParams, type LegacyAxisFlightParams } from '../src/index';
import { axisRecording, badEstimatorParams, scenario } from './fixtures';

const json = (recording: AxisRecording): unknown => JSON.parse(JSON.stringify(recording));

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
  const recording = axisRecording();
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

  it.each(PATH_ERRORS)('rejects %s = %s', (path, value, message) => {
    expect(() => parseAxisRecording(tampered(path, value))).toThrow(new Error(message));
  });

  it.each([
    ['durationS', 0.011, 'scenario: durationS / controlDtS must be a whole number, got 5.5'],
    ['durationS', 0, 'scenario: durationS / controlDtS must be a whole number, got 0'],
    ['durationS', -0.01, 'scenario: durationS / controlDtS must be a whole number, got -5'],
    ['controlDtS', 0.0021, `scenario: controlDtS / physicsDtS must be a whole number, got ${0.0021 / 0.0005}`],
    ['physicsDtS', 0, 'scenario: controlDtS / physicsDtS must be a whole number, got Infinity'],
  ])('rejects a scenario whose %s = %s the sim refused', (field, value, message) => {
    expect(() => parseAxisRecording(tampered(`scenario.${field}`, value))).toThrow(new Error(message));
  });

  it.each(['roll.kp', 'roll.ki', 'roll.kd', 'roll.iLimit', 'roll.outLimit', 'baseThrottle'])(
    'rejects a %s past float32, which the core held, in the scenario or an event',
    (field) => {
      expect(() => parseAxisRecording(tampered(`scenario.flight.${field}`, 1e39))).toThrow(new Error('scenario: scenario.flight must be finite as float32'));
      expect(() => parseAxisRecording(tampered(`events[1].event.flight.${field}`, -1e39))).toThrow(new Error('events[1].flight must be finite as float32'));
    },
  );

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
  ])('rejects a scenario with %s, which the sim refused', (_, path, value, message) => {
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

  it.each(badEstimatorParams.filter(([, attitude]) => Object.values(attitude).every(Number.isFinite)))(
    'rejects estimator params with a %s, in the scenario or an event',
    (_, attitude, message) => {
      const bad = { ...scenario.flight.attitude, ...attitude };
      expect(() => parseAxisRecording(tampered('scenario.flight.attitude', bad))).toThrow(
        new RegExp(`^scenario: scenario\\.flight\\.attitude\\.${message.source}`),
      );
      expect(() => parseAxisRecording(tampered('events[1].event.flight.attitude', bad))).toThrow(
        new RegExp(`^events\\[1\\]\\.flight\\.attitude\\.${message.source}`),
      );
    },
  );

  it('accepts estimator params at their bounds', () => {
    const edge: ImuEstimatorParams = {
      kp: 0,
      ki: 0,
      biasLimitRadS: 0,
      alignSamples: 1,
      alignAccelSpreadMS2: 0,
      alignGyroSpreadRadS: 0,
      alignTimeoutS: 0,
    };
    expect(parseAxisRecording(tampered('scenario.flight.attitude', edge)).scenario.flight).toEqual({ ...scenario.flight, attitude: edge });
    expect(() => parseAxisRecording(tampered('events[1].event.flight.attitude.alignSamples', 2 ** 32 - 1))).not.toThrow();
  });

  it('rejects an imu event a replay would have refused', () => {
    expect(() => parseAxisRecording(imuEvent({ ...idealImuParams, accelSigmaMS2: -1 }))).toThrow(
      new Error('events[1].params.accelSigmaMS2 must be >= 0 and finite as float32, got -1'),
    );
  });

  it('rejects an event a replay would have refused, such as a gain that overflows float32', () => {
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
  const recording = axisRecording();
  const v2 = legacyFile(recording, 2);
  const v1 = legacyFile(recording, 1);

  it('reads back exactly what version 2 wrote', () => {
    expect(parseAxisRecording(v2)).toEqual(v2);
  });

  it('reads version 1 as the same run with the ideal IMU it had, on the pivot', () => {
    expect(scenario.imu).toEqual({ seed: 0, params: idealImuParams });
    expect(parseAxisRecording(v1)).toEqual({ ...(v2 as object), version: 1 });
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
    if (parsed.version === 3) throw new Error('a version 2 file reads as version 2');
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
  ])('rejects what the sim refused: %s = %s', (path, value, message) => {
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

describe('a file the page exported', () => {
  it('reads back as it was saved', async () => {
    // Noisy, aligned at tick 24, then kicked, retuned and given a gyro bias, as the build of 9f0d1ed
    // saved it.
    const exported = JSON.parse(await readFile(new URL('./axis-run-v3.json', import.meta.url), 'utf8'));
    const recording = parseAxisRecording(exported);
    // Saved before M8, without an IMU's frozen, which reads as false.
    const unfrozen = (params: object) => ({ ...params, frozen: false });
    expect(recording).toEqual({
      ...exported,
      scenario: { ...exported.scenario, imu: { ...exported.scenario.imu, params: unfrozen(exported.scenario.imu.params) } },
      events: exported.events.map((at: { event: { kind: string; params: object } }) =>
        at.event.kind === 'imu' ? { ...at, event: { ...at.event, params: unfrozen(at.event.params) } } : at,
      ),
    });
    expect(recording.events.map((e) => e.event.kind)).toEqual(['disturb', 'params', 'imu']);
  });
});
