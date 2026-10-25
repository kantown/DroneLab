import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore, type FlightCore } from '@dronelab/flight-wasm';
import { idealImuParams, mpu6050ImuParams } from '@dronelab/sim-sensors';
import { describe, expect, it } from 'vitest';

import {
  compareQuadSamples,
  createQuadRecording,
  createQuadSim,
  parseQuadRecording,
  QUAD_SAMPLE_FIELDS,
  quadHover,
  runQuadScenario,
  type QuadEvent,
  type QuadRecording,
  type QuadSample,
} from '../src/index';
import { quadRecordingCore, quadScenario as scenario } from './quad-fixtures';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const DEG = Math.PI / 180;

const kick: QuadEvent = { kind: 'kick', deltaBodyRateRadS: { x: 0.1, y: -0.2, z: 0.3 } };
const setpoint: QuadEvent = { kind: 'setpoint', target: { ...scenario.target, pitchRad: 0.2 } };
const retune: QuadEvent = { kind: 'params', flight: { ...scenario.flight, angleKp: 3 } };
const noisy: QuadEvent = { kind: 'imu', params: { ...idealImuParams, gyroSigmaRadS: 0.1 } };

// The fixture runs ticks 0..10 and releases at tick 2; kicked at 3, given a setpoint at 4, retuned
// at 5 and given a noisy IMU at 6.
function fixtureRun() {
  const sim = createQuadSim(scenario, quadRecordingCore().core);
  for (const event of [kick, setpoint, retune, noisy]) {
    while (sim.tick < 3 + sim.events.length) sim.step();
    sim.apply(event);
  }
  while (!sim.done) sim.step();
  return sim;
}

const json = (recording: QuadRecording): unknown => JSON.parse(JSON.stringify(recording));

// What the app does with an import: run the recorded scenario and events, compare with the samples.
const replay = (recording: QuadRecording, core: FlightCore) =>
  compareQuadSamples(recording.samples, runQuadScenario(recording.scenario, core, recording.events));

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

describe('createQuadRecording', () => {
  it('holds the scenario, every applied event and every sample, tagged with the format', () => {
    const sim = fixtureRun();
    expect(createQuadRecording(scenario, sim)).toEqual({
      format: 'dronelab.quad-run',
      version: 1,
      scenario,
      events: [
        { tick: 3, event: kick },
        { tick: 4, event: setpoint },
        { tick: 5, event: retune },
        { tick: 6, event: noisy },
      ],
      samples: sim.samples,
    });
  });

  it('is a copy that later steps and edits to the scenario do not reach', () => {
    const source = structuredClone(scenario);
    const sim = createQuadSim(source, quadRecordingCore().core);
    sim.step();
    const recording = createQuadRecording(source, sim);

    sim.step();
    source.flight.yawRate.kp = 7;
    source.initial.positionM.x = 7;
    expect(recording.samples).toHaveLength(1);
    expect(recording.scenario).toEqual(scenario);
  });

  it('refuses a run holding a value JSON would write as null', () => {
    const [first] = fixtureRun().samples;
    const sample: QuadSample = { ...first!, output: { ...first!.output, yawRatePid: { ...first!.output.yawRatePid, d: Number.NEGATIVE_INFINITY } } };
    expect(() => createQuadRecording(scenario, { events: [], samples: [sample] })).toThrow(
      new Error('samples[0].output.yawRatePid.d must be a finite number, got -Infinity'),
    );
  });
});

const finiteNumber = (path: string, value: unknown = '1'): [string, unknown, string] => [
  path,
  value,
  `${path} must be a finite number, got ${value === null ? 'null' : value === undefined ? 'nothing' : JSON.stringify(value)}`,
];
const XYZ = ['x', 'y', 'z'];
const at = (prefix: string, keys: readonly string[]) => keys.map((key) => `${prefix}.${key}`);

// Each one tampers with one path of a valid recording.
const PATH_ERRORS: [string, unknown, string][] = [
  ['format', undefined, 'format must be "dronelab.quad-run", got nothing'],
  ['format', 'dronelab.axis-run', 'format must be "dronelab.quad-run", got "dronelab.axis-run"'],
  ['version', 2, 'version must be 1, got 2'],
  ['version', '1', 'version must be 1, got "1"'],
  ['version', undefined, 'version must be 1, got nothing'],

  ['scenario', [], 'scenario must be an object, got an array'],
  ['scenario.name', 5, 'scenario.name must be a string, got 5'],
  ...[
    'durationS',
    'physicsDtS',
    'controlDtS',
    'releaseS',
    ...at('initial.positionM', XYZ),
    ...at('initial.attitude', ['w', ...XYZ]),
    ...at('target', ['rollRad', 'pitchRad', 'yawRateRadS', 'throttle']),
    ...at('vehicle', ['massKg', 'armM', 'maxThrustN', 'motorTimeConstantS', 'yawTorquePerThrustM', 'dragKgS']),
    ...at('vehicle.inertiaKgM2', XYZ),
    ...at('flight', ['angleKp', 'tiltRateLimitRadS', 'dCutoffHz']),
    ...['rollRate', 'pitchRate', 'yawRate'].flatMap((loop) => at(`flight.${loop}`, ['kp', 'ki', 'kd', 'iLimit', 'outLimit'])),
    ...at('flight.attitude', ['kp', 'ki', 'biasLimitRadS', 'alignSamples', 'alignAccelSpreadMS2', 'alignGyroSpreadRadS', 'alignTimeoutS']),
    ...at('criteria', ['settledFromS', 'maxTiltErrorRad', 'maxYawRateErrorRadS']),
    'imu.seed',
    ...at('imu.params', ['gyroSigmaRadS', 'accelSigmaMS2', ...at('gyroBiasRadS', XYZ), ...at('accelBiasMS2', XYZ)]),
  ].map((field) => finiteNumber(`scenario.${field}`)),
  finiteNumber('scenario.durationS', null),
  finiteNumber('scenario.vehicle.massKg', undefined),
  ['scenario.initial', 0.1, 'scenario.initial must be an object, got 0.1'],
  ['scenario.initial.positionM', undefined, 'scenario.initial.positionM must be an object, got nothing'],
  ['scenario.initial.attitude', [], 'scenario.initial.attitude must be an object, got an array'],
  ['scenario.target', null, 'scenario.target must be an object, got null'],
  ['scenario.vehicle', undefined, 'scenario.vehicle must be an object, got nothing'],
  ['scenario.vehicle.inertiaKgM2', 1, 'scenario.vehicle.inertiaKgM2 must be an object, got 1'],
  ['scenario.flight', undefined, 'scenario.flight must be an object, got nothing'],
  ['scenario.flight.yawRate', [], 'scenario.flight.yawRate must be an object, got an array'],
  ['scenario.flight.attitude', null, 'scenario.flight.attitude must be an object, got null'],
  ['scenario.imu', undefined, 'scenario.imu must be an object, got nothing'],
  ['scenario.imu.params', null, 'scenario.imu.params must be an object, got null'],
  ['scenario.criteria', null, 'scenario.criteria must be an object, got null'],

  ['events', {}, 'events must be an array, got an object'],
  ['events[0]', 1, 'events[0] must be an object, got 1'],
  finiteNumber('events[0].tick', undefined),
  finiteNumber('events[0].tick'),
  ['events[0].tick', 1.5, 'events[0].tick must be a whole tick in [0, 10], got 1.5'],
  ['events[1].tick', 2, 'events[1].tick must be a whole tick in [3, 10], got 2'],
  ['events[3].tick', 11, 'events[3].tick must be a whole tick in [5, 10], got 11'],
  ['events[0].event', undefined, 'events[0].event must be an object, got nothing'],
  ['events[0].event.kind', 'gust', 'events[0].event.kind must be "params", "imu", "setpoint" or "kick", got "gust"'],
  ['events[0].event.kind', undefined, 'events[0].event.kind must be "params", "imu", "setpoint" or "kick", got nothing'],
  ['events[0].event.deltaBodyRateRadS', undefined, 'events[0].event.deltaBodyRateRadS must be an object, got nothing'],
  ...at('events[0].event.deltaBodyRateRadS', XYZ).map((path) => finiteNumber(path, null)),
  ['events[1].event.target', null, 'events[1].event.target must be an object, got null'],
  ...at('events[1].event.target', ['rollRad', 'pitchRad', 'yawRateRadS', 'throttle']).map((path) => finiteNumber(path, undefined)),
  ['events[2].event.flight', undefined, 'events[2].event.flight must be an object, got nothing'],
  finiteNumber('events[2].event.flight.angleKp', true),
  finiteNumber('events[2].event.flight.rollRate.kd', null),
  ['events[2].event.flight.attitude', [], 'events[2].event.flight.attitude must be an object, got an array'],
  finiteNumber('events[2].event.flight.attitude.alignSamples', null),
  ['events[3].event.params', null, 'events[3].event.params must be an object, got null'],
  finiteNumber('events[3].event.params.gyroBiasRadS.z', undefined),

  ['samples', 'many', 'samples must be an array, got "many"'],
  ['samples[2]', null, 'samples[2] must be an object, got null'],
  ['samples[2].held', 'yes', 'samples[2].held must be true or false, got "yes"'],
  ['samples[2].held', undefined, 'samples[2].held must be true or false, got nothing'],
  ...QUAD_SAMPLE_FIELDS.map(([path]) => path)
    .filter((path) => path !== 'output.flags')
    .map((path) => finiteNumber(`samples[2].${path}`, null)),
  ['samples[2].positionM', undefined, 'samples[2].positionM must be an object, got nothing'],
  ['samples[2].thrustN', [], 'samples[2].thrustN must be an object, got an array'],
  ['samples[2].target', 0, 'samples[2].target must be an object, got 0'],
  ['samples[2].imu', 1, 'samples[2].imu must be an object, got 1'],
  ['samples[2].output', undefined, 'samples[2].output must be an object, got nothing'],
  ['samples[2].output.rateSetpointRadS', null, 'samples[2].output.rateSetpointRadS must be an object, got null'],
  ['samples[2].output.yawRatePid', [], 'samples[2].output.yawRatePid must be an object, got an array'],
  ['samples[2].output.flags', 0.5, 'samples[2].output.flags must be a whole number in [0, 4294967295], got 0.5'],
  ['samples[2].output.flags', -1, 'samples[2].output.flags must be a whole number in [0, 4294967295], got -1'],
  ['samples[2].output.flags', 2 ** 32, 'samples[2].output.flags must be a whole number in [0, 4294967295], got 4294967296'],
  ['samples[2].output.flags', undefined, 'samples[2].output.flags must be a whole number in [0, 4294967295], got nothing'],
];

describe('parseQuadRecording', () => {
  const recording = createQuadRecording(scenario, fixtureRun());
  const tampered = (path: string, value: unknown) => edit(json(recording), path, value);

  it('reads back exactly what was written', () => {
    expect(parseQuadRecording(json(recording))).toEqual(recording);
  });

  it('keeps only the known fields', () => {
    const input = [
      ['note', 'hello'],
      ['scenario.wind', 3],
      ['scenario.vehicle.batteryV', 12],
      ['events[0].event.gust', 1],
      ['samples[0].output.extra', 2],
      ['samples[0].thrustN.motorCentre', 1],
      ['samples[0].imu.gyroRadS.w', 4],
    ].reduce((value, [path, extra]) => edit(value, String(path), extra), json(recording));
    const parsed = parseQuadRecording(input);
    expect(parsed).toEqual(recording);
    expect(parsed).not.toHaveProperty('note');
    expect(parsed.scenario).not.toHaveProperty('wind');
    expect(parsed.scenario.vehicle).not.toHaveProperty('batteryV');
    expect(parsed.events[0]?.event).not.toHaveProperty('gust');
    expect(parsed.samples[0]?.output).not.toHaveProperty('extra');
  });

  it.each([
    ['null', null, 'recording must be an object, got null'],
    ['an array', [], 'recording must be an object, got an array'],
    ['a string', 'dronelab.quad-run', 'recording must be an object, got "dronelab.quad-run"'],
  ])('rejects %s as the recording', (_, input, message) => {
    expect(() => parseQuadRecording(input)).toThrow(new Error(message));
  });

  it.each(PATH_ERRORS)('rejects %s = %s', (path, value, message) => {
    expect(() => parseQuadRecording(tampered(path, value))).toThrow(new Error(message));
  });

  it.each<[string, unknown, string | RegExp]>([
    ['scenario.durationS', 0.021, /^scenario\.durationS \/ scenario\.controlDtS must be a whole number/],
    ['scenario.controlDtS', 0.0021, /^scenario\.controlDtS \/ scenario\.physicsDtS must be a whole number/],
    ['scenario.releaseS', 0, 'scenario.releaseS must be > 0, got 0'],
    ['scenario.initial.attitude.x', 0.5, /^scenario\.initial\.attitude must be a unit quaternion/],
    ['scenario.target.throttle', 1e39, 'scenario.target.throttle must be finite as float32, got 1e+39'],
    ['scenario.vehicle.massKg', 0, 'scenario.vehicle.massKg must be > 0 and finite, got 0'],
    ['scenario.vehicle.inertiaKgM2.z', -1, 'scenario.vehicle.inertiaKgM2.z must be > 0 and finite, got -1'],
    ['scenario.flight.dCutoffHz', -1, 'scenario.flight.dCutoffHz must be >= 0 and finite as float32, got -1'],
    ['scenario.flight.attitude.alignSamples', 0.5, /^scenario\.flight\.attitude\.alignSamples must be a whole number/],
    ['scenario.imu.seed', -1, /^scenario\.imu\.seed must be a whole number/],
    ['scenario.imu.params.gyroSigmaRadS', -1, /^scenario\.imu\.params\.gyroSigmaRadS must be >= 0/],
    ['events[1].event.target.rollRad', 1e39, 'events[1].event.target.rollRad must be finite as float32, got 1e+39'],
    ['events[2].event.flight.tiltRateLimitRadS', -1, 'events[2].event.flight.tiltRateLimitRadS must be >= 0 and finite as float32, got -1'],
    ['events[2].event.flight.pitchRate.kp', 1e39, 'events[2].event.flight.pitchRate.kp must be finite as float32, got 1e+39'],
    ['events[3].event.params.accelSigmaMS2', -1, /^events\[3\]\.event\.params\.accelSigmaMS2 must be >= 0/],
  ])('rejects %s = %s, which the sim would refuse, with its path', (path, value, message) => {
    expect(() => parseQuadRecording(tampered(path, value))).toThrow(typeof message === 'string' ? new Error(message) : message);
  });

  it.each([
    ['50 million ticks', 'scenario.durationS', 1e5, 'scenario.durationS / scenario.controlDtS must be at most 150000, got 50000000'],
    ['one tick past the cap', 'scenario.durationS', 300.002, 'scenario.durationS / scenario.controlDtS must be at most 150000, got 150001'],
    ['a billion physics steps per tick', 'scenario.physicsDtS', 2e-12, 'scenario.controlDtS / scenario.physicsDtS must be at most 100, got 1000000000'],
    ['one physics step per tick past the cap', 'scenario.physicsDtS', 0.002 / 101, 'scenario.controlDtS / scenario.physicsDtS must be at most 100, got 101'],
  ])('rejects a scenario asking for %s, so a small file cannot freeze the app', (_, path, value, message) => {
    expect(() => parseQuadRecording(tampered(path, value))).toThrow(new Error(message));
  });

  it('accepts a scenario at the caps', () => {
    const atCaps = edit(edit(json(recording), 'scenario.durationS', 300), 'scenario.physicsDtS', 0.002 / 100);
    expect(() => parseQuadRecording(atCaps)).not.toThrow();
  });
});

describe('compareQuadSamples', () => {
  const samples = fixtureRun().samples;
  const changed = (tick: number, change: (s: QuadSample) => QuadSample) => samples.map((s, k) => (k === tick ? change(s) : s));

  it('matches a run with itself, and with a JSON copy of it', () => {
    expect(compareQuadSamples(samples, samples)).toEqual({ matches: true });
    expect(compareQuadSamples(samples, JSON.parse(JSON.stringify(samples)) as QuadSample[])).toEqual({ matches: true });
  });

  it('names the first tick and field that differ', () => {
    const replayed = changed(4, (s) => ({ ...s, output: { ...s.output, pitchRatePid: { ...s.output.pitchRatePid, i: 0.5 } } }));
    expect(compareQuadSamples(samples, replayed)).toEqual({
      matches: false,
      tick: 4,
      reason: 'output.pitchRatePid.i differs at tick 4: 0 recorded, 0.5 replayed',
    });
    expect(compareQuadSamples(samples, changed(7, (s) => ({ ...s, thrustN: { ...s.thrustN, motorRearLeft: 9 } })))).toMatchObject({ matches: false, tick: 7 });
  });

  it('tells a held sample from a free one', () => {
    expect(compareQuadSamples(samples, changed(1, (s) => ({ ...s, held: false })))).toEqual({
      matches: false,
      tick: 1,
      reason: 'held differs at tick 1: true recorded, false replayed',
    });
  });

  it('reports runs of different lengths at the end of the shorter', () => {
    expect(compareQuadSamples(samples, samples.slice(0, 8))).toEqual({
      matches: false,
      tick: 8,
      reason: 'the recording has 11 samples, the replay 8',
    });
    expect(compareQuadSamples(samples.slice(0, 8), samples)).toMatchObject({ matches: false, tick: 8 });
  });
});

describe('a recorded WASM session', () => {
  const tickAt = (tS: number) => Math.round(tS / quadHover.controlDtS);

  it('replays exactly from its file, setpoints, retunes, IMU changes and kicks included', async () => {
    const scenario = { ...quadHover, imu: { seed: 1, params: mpu6050ImuParams } };
    const live = createQuadSim(scenario, await createFlightCore(wasm));
    const schedule: [number, QuadEvent][] = [
      [0.5, { kind: 'kick', deltaBodyRateRadS: { x: 0, y: 5, z: 0 } }],
      [1, { kind: 'setpoint', target: { ...quadHover.target, rollRad: 10 * DEG, yawRateRadS: -45 * DEG } }],
      [2, { kind: 'kick', deltaBodyRateRadS: { x: 3, y: 0, z: -1 } }],
      [3, { kind: 'params', flight: { ...quadHover.flight, yawRate: { ...quadHover.flight.yawRate, kp: 0.5 } } }],
      [4, { kind: 'imu', params: { ...mpu6050ImuParams, accelBiasMS2: { x: 0.2, y: 0, z: 0 } } }],
    ];
    for (const [tS, event] of schedule) {
      while (live.tick < tickAt(tS)) live.step();
      live.apply(event);
    }
    while (!live.done) live.step();

    const file = JSON.stringify(createQuadRecording(scenario, live));
    const recording = parseQuadRecording(JSON.parse(file));
    expect(recording.events).toEqual(live.events);
    expect(replay(recording, await createFlightCore(wasm))).toEqual({ matches: true });

    const forged = parseQuadRecording(edit(JSON.parse(file), 'samples[3000].output.motorFrontLeft', 0.123));
    expect(replay(forged, await createFlightCore(wasm))).toMatchObject({ matches: false, tick: 3000 });
  });
});

describe('a file the M3 core recorded', () => {
  // Noisy, aligned at tick 24 and released at 34, given a setpoint while held, then kicked, retuned
  // and given a gyro bias, as the build of 904a38a saved it.
  const file = async () => JSON.parse(await readFile(new URL('./quad-run-v1.json', import.meta.url), 'utf8')) as unknown;

  it('reads back as it was saved', async () => {
    const exported = await file();
    const recording = parseQuadRecording(exported);
    expect(recording).toEqual(exported);
    expect(recording.events.map((e) => e.event.kind)).toEqual(['setpoint', 'kick', 'params', 'imu']);
  });

  it('replays to a match through this core', async () => {
    const recording = parseQuadRecording(await file());
    expect(replay(recording, await createFlightCore(wasm))).toEqual({ matches: true });
  });
});
