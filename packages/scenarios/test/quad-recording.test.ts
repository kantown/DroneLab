import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import {
  createFlightCore,
  FLIGHT_FLAG_FAILSAFE,
  FLIGHT_FLAG_NO_HEADING,
  FLIGHT_FLAG_NO_POSITION,
  FLIGHT_FLAG_UNALIGNED,
  FLIGHT_MODE_ALTITUDE,
  FLIGHT_MODE_ANGLE,
  FLIGHT_MODE_MISSION,
  FLIGHT_MODE_POSITION,
  type FlightCore,
} from '@dronelab/flight-wasm';
import { defaultQuadParams, stillAir } from '@dronelab/physics';
import { hmc5883lMagParams, idealImuParams, mpu6050ImuParams, ms5611BaroParams, neoM8GpsParams } from '@dronelab/sim-sensors';
import { describe, expect, it } from 'vitest';

import {
  angleFlightParams,
  angleTarget,
  compareQuadSamples,
  createQuadRecording,
  createQuadSim,
  parseQuadRecording,
  QUAD_SAMPLE_FIELDS,
  QUAD_V1_SAMPLE_FIELDS,
  QUAD_V2_SAMPLE_FIELDS,
  quadHover,
  runQuadScenario,
  type QuadEvent,
  type QuadRecording,
  type QuadSample,
  type QuadScenario,
} from '../src/index';
import { groundEvents, groundScenario, navScenario, quadRecordingCore, quadScenario as scenario } from './quad-fixtures';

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

// The navigation fixture given new params for each sensor at 3, 4 and 5, a mission edit at 6 and a
// position target at 7.
const navEvents: QuadEvent[] = [
  { kind: 'gps', params: { ...neoM8GpsParams, outage: true } },
  { kind: 'baro', params: { ...ms5611BaroParams, offsetPa: 30 } },
  { kind: 'mag', params: { ...hmc5883lMagParams, offsetUt: { x: 1, y: 2, z: 3 } } },
  { kind: 'mission', waypoints: [navScenario.mission![1]!, navScenario.mission![0]!], current: 1 },
  { kind: 'setpoint', target: { ...navScenario.target, mode: FLIGHT_MODE_POSITION, latitudeRad: 0.90001 } },
];
function navRun() {
  const sim = createQuadSim(navScenario, quadRecordingCore().core);
  for (const event of navEvents) {
    while (sim.tick < 3 + sim.events.length) sim.step();
    sim.apply(event);
  }
  while (!sim.done) sim.step();
  return sim;
}

const json = (recording: QuadRecording): unknown => JSON.parse(JSON.stringify(recording));

// What the app does with an import: run the recorded scenario and events, compare with the samples.
const replay = (recording: QuadRecording, core: FlightCore) =>
  compareQuadSamples(recording.samples, runQuadScenario(recording.scenario, core, recording.events), recording.version);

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
      version: 3,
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

  it('holds the origin, the sensors, the mission, their events and every reading', () => {
    const sim = navRun();
    const recording = createQuadRecording(navScenario, sim);
    expect(recording.scenario).toEqual(navScenario);
    expect(recording.events).toEqual(navEvents.map((event, i) => ({ tick: 3 + i, event })));
    expect(recording.samples).toEqual(sim.samples);
    expect(recording.samples.some((s) => s.sensors.fresh !== 0 && s.sensors.pressurePa !== 0)).toBe(true);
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
const PID_KEYS = ['kp', 'ki', 'kd', 'iLimit', 'outLimit'];
const TARGET_KEYS = ['rollRad', 'pitchRad', 'yawRateRadS', 'throttle', 'climbRateMS', 'latitudeRad', 'longitudeRad', 'altitudeM', 'headingRad'];
const NAVIGATION_KEYS = [
  'positionKp',
  'altitudeKp',
  'hoverThrottle',
  'minCollective',
  'maxSpeedMS',
  'maxClimbMS',
  'maxDescentMS',
  'maxDescentAccelerationMS2',
  'maxTiltRad',
  'headingKp',
  'maxYawRateRadS',
  'acceptanceRadiusM',
];
const at = (prefix: string, keys: readonly string[]) => keys.map((key) => `${prefix}.${key}`);
const MODE = 'must be 0 (ANGLE), 1 (ALTITUDE), 2 (POSITION) or 3 (MISSION), got';
const KINDS = '"params", "imu", "setpoint", "kick", "gps", "baro", "mag", "mission", "wind" or "motors"';
// Flight params as version 2 holds them, by path.
const FLIGHT_KEYS = [
  'angleKp',
  'tiltRateLimitRadS',
  'dCutoffHz',
  ...['rollRate', 'pitchRate', 'yawRate'].flatMap((loop) => at(loop, PID_KEYS)),
  ...at('attitude', ['kp', 'ki', 'biasLimitRadS', 'alignSamples', 'alignAccelSpreadMS2', 'alignGyroSpreadRadS', 'alignTimeoutS']),
  ...at('attitude', ['magKp', 'magMinHorizontalUt', 'declinationRad', 'magTimeoutS', 'compensatedKp', ...at('magOffsetUt', XYZ)]),
  ...at('position', ['horizontalTauS', 'verticalTauS', 'gpsTimeoutS', 'baroTimeoutS', 'accelerationCutoffHz']),
  ...at('navigation', [...NAVIGATION_KEYS, ...at('velocity', PID_KEYS), ...at('climb', PID_KEYS)]),
];

// Each one tampers with one path of a valid recording.
const PATH_ERRORS: [string, unknown, string][] = [
  ['format', undefined, 'format must be "dronelab.quad-run", got nothing'],
  ['format', 'dronelab.axis-run', 'format must be "dronelab.quad-run", got "dronelab.axis-run"'],
  ['version', 4, 'version must be 1, 2 or 3, got 4'],
  ['version', '3', 'version must be 1, 2 or 3, got "3"'],
  ['version', undefined, 'version must be 1, 2 or 3, got nothing'],

  ['scenario', [], 'scenario must be an object, got an array'],
  ['scenario.name', 5, 'scenario.name must be a string, got 5'],
  ...[
    'durationS',
    'physicsDtS',
    'controlDtS',
    'releaseS',
    ...at('initial.positionM', XYZ),
    ...at('initial.attitude', ['w', ...XYZ]),
    ...at('target', TARGET_KEYS),
    ...at('vehicle', ['massKg', 'armM', 'maxThrustN', 'motorTimeConstantS', 'yawTorquePerThrustM', 'dragKgS']),
    ...at('vehicle.inertiaKgM2', XYZ),
    ...at('flight', FLIGHT_KEYS),
    ...at('criteria', ['settledFromS', 'maxTiltErrorRad', 'maxYawRateErrorRadS']),
    'imu.seed',
    ...at('imu.params', ['gyroSigmaRadS', 'accelSigmaMS2', ...at('gyroBiasRadS', XYZ), ...at('accelBiasMS2', XYZ)]),
  ].map((field) => finiteNumber(`scenario.${field}`)),
  finiteNumber('scenario.durationS', null),
  finiteNumber('scenario.vehicle.massKg', undefined),
  // Optional before version 3.
  finiteNumber('scenario.vehicle.gearHeightM', undefined),
  ['scenario.vehicle.motorThrustScale', undefined, 'scenario.vehicle.motorThrustScale must be an object, got nothing'],
  ['scenario.imu.params.frozen', undefined, 'scenario.imu.params.frozen must be true or false, got nothing'],
  ['events[3].event.params.frozen', undefined, 'events[3].event.params.frozen must be true or false, got nothing'],
  ['scenario.initial', 0.1, 'scenario.initial must be an object, got 0.1'],
  ['scenario.initial.positionM', undefined, 'scenario.initial.positionM must be an object, got nothing'],
  ['scenario.initial.attitude', [], 'scenario.initial.attitude must be an object, got an array'],
  ['scenario.target', null, 'scenario.target must be an object, got null'],
  ['scenario.target.mode', undefined, `scenario.target.mode ${MODE} nothing`],
  ['scenario.target.mode', '0', `scenario.target.mode ${MODE} "0"`],
  ['scenario.target.mode', 4, `scenario.target.mode ${MODE} 4`],
  ['scenario.vehicle', undefined, 'scenario.vehicle must be an object, got nothing'],
  ['scenario.vehicle.inertiaKgM2', 1, 'scenario.vehicle.inertiaKgM2 must be an object, got 1'],
  ['scenario.flight', undefined, 'scenario.flight must be an object, got nothing'],
  ['scenario.flight.yawRate', [], 'scenario.flight.yawRate must be an object, got an array'],
  ['scenario.flight.attitude', null, 'scenario.flight.attitude must be an object, got null'],
  ['scenario.flight.attitude.magOffsetUt', 1, 'scenario.flight.attitude.magOffsetUt must be an object, got 1'],
  ['scenario.flight.position', undefined, 'scenario.flight.position must be an object, got nothing'],
  ['scenario.flight.navigation', [], 'scenario.flight.navigation must be an object, got an array'],
  ['scenario.flight.navigation.velocity', null, 'scenario.flight.navigation.velocity must be an object, got null'],
  ['scenario.flight.navigation.climb', undefined, 'scenario.flight.navigation.climb must be an object, got nothing'],
  ['scenario.origin', null, 'scenario.origin must be an object, got null'],
  ['scenario.gps', 1, 'scenario.gps must be an object, got 1'],
  ['scenario.baro', [], 'scenario.baro must be an object, got an array'],
  ['scenario.mag', 'yes', 'scenario.mag must be an object, got "yes"'],
  ['scenario.mission', {}, 'scenario.mission must be an array, got an object'],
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
  ['events[0].event.kind', 'gust', `events[0].event.kind must be ${KINDS}, got "gust"`],
  ['events[0].event.kind', undefined, `events[0].event.kind must be ${KINDS}, got nothing`],
  ['events[0].event.deltaBodyRateRadS', undefined, 'events[0].event.deltaBodyRateRadS must be an object, got nothing'],
  ...at('events[0].event.deltaBodyRateRadS', XYZ).map((path) => finiteNumber(path, null)),
  ['events[1].event.target', null, 'events[1].event.target must be an object, got null'],
  ...at('events[1].event.target', TARGET_KEYS).map((path) => finiteNumber(path, undefined)),
  ['events[1].event.target.mode', null, `events[1].event.target.mode ${MODE} null`],
  ['events[2].event.flight', undefined, 'events[2].event.flight must be an object, got nothing'],
  finiteNumber('events[2].event.flight.angleKp', true),
  finiteNumber('events[2].event.flight.rollRate.kd', null),
  ['events[2].event.flight.attitude', [], 'events[2].event.flight.attitude must be an object, got an array'],
  finiteNumber('events[2].event.flight.attitude.alignSamples', null),
  ...at('events[2].event.flight', FLIGHT_KEYS.filter((_, i) => i % 7 === 0)).map((path) => finiteNumber(path, '2')),
  ['events[3].event.params', null, 'events[3].event.params must be an object, got null'],
  finiteNumber('events[3].event.params.gyroBiasRadS.z', undefined),

  ['samples', 'many', 'samples must be an array, got "many"'],
  ['samples[2]', null, 'samples[2] must be an object, got null'],
  ['samples[2].held', 'yes', 'samples[2].held must be true or false, got "yes"'],
  ['samples[2].held', undefined, 'samples[2].held must be true or false, got nothing'],
  ['samples[2].contact', undefined, 'samples[2].contact must be true or false, got nothing'],
  ...QUAD_SAMPLE_FIELDS.map(([path]) => path)
    .filter((path) => !['target.mode', 'sensors.fresh', 'output.flags', 'output.missionIndex'].includes(path))
    .map((path) => finiteNumber(`samples[2].${path}`, null)),
  ['samples[2].target.mode', 1.5, `samples[2].target.mode ${MODE} 1.5`],
  ['samples[2].sensors', undefined, 'samples[2].sensors must be an object, got nothing'],
  ['samples[2].sensors.magUt', null, 'samples[2].sensors.magUt must be an object, got null'],
  ['samples[2].sensors.gps', 0, 'samples[2].sensors.gps must be an object, got 0'],
  ['samples[2].sensors.gps.velocityMS', [], 'samples[2].sensors.gps.velocityMS must be an object, got an array'],
  ['samples[2].sensors.fresh', -1, 'samples[2].sensors.fresh must be a whole number in [0, 4294967295], got -1'],
  ['samples[2].sensors.fresh', null, 'samples[2].sensors.fresh must be a whole number in [0, 4294967295], got null'],
  ['samples[2].output.missionIndex', 0.5, 'samples[2].output.missionIndex must be a whole number in [0, 4294967295], got 0.5'],
  ['samples[2].output.positionM', null, 'samples[2].output.positionM must be an object, got null'],
  ['samples[2].output.accelerationSetpointMS2', 1, 'samples[2].output.accelerationSetpointMS2 must be an object, got 1'],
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
      ['scenario.weather', 3],
      ['scenario.vehicle.batteryV', 12],
      ['events[0].event.gust', 1],
      ['samples[0].output.extra', 2],
      ['samples[0].thrustN.motorCentre', 1],
      ['samples[0].imu.gyroRadS.w', 4],
    ].reduce((value, [path, extra]) => edit(value, String(path), extra), json(recording));
    const parsed = parseQuadRecording(input);
    expect(parsed).toEqual(recording);
    expect(parsed).not.toHaveProperty('note');
    expect(parsed.scenario).not.toHaveProperty('weather');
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

  it('keeps the control jitter, and a jittered run replays as a match', () => {
    const jittered: QuadScenario = { ...scenario, durationS: 0.2, controlJitter: { seed: 1, minS: 0.0018, maxS: 0.0035 } };
    const sim = createQuadSim(jittered, quadRecordingCore().core);
    while (!sim.done) sim.step();
    const read = parseQuadRecording(json(createQuadRecording(jittered, sim)));
    expect(read.scenario.controlJitter).toEqual(jittered.controlJitter);
    expect(replay(read, quadRecordingCore().core)).toEqual({ matches: true });
  });

  it('refuses a jitter whose shortest ticks run past the cap, and takes one below a physics step that stays within it', () => {
    // 300 s is the cap at 2 ms; ticks of three 0.5 ms steps make 200000 of them.
    const long = edit(json(recording), 'scenario.durationS', 300);
    expect(() => parseQuadRecording(edit(long, 'scenario.controlJitter', { seed: 0, minS: 0.0015, maxS: 0.0015 }))).toThrow(
      new Error('scenario.durationS over the shortest jittered tick (3 physics steps) must be at most 150000 ticks, got 200000'),
    );
    // Rounded up to one 0.5 ms step: 2000 ticks in 1 s, not 1e6.
    expect(() => parseQuadRecording(edit(edit(json(recording), 'scenario.durationS', 1), 'scenario.controlJitter', { seed: 0, minS: 1e-6, maxS: 0.0005 }))).not.toThrow();
  });

  it('accepts a scenario at the caps', () => {
    const atCaps = edit(edit(json(recording), 'scenario.durationS', 300), 'scenario.physicsDtS', 0.002 / 100);
    expect(() => parseQuadRecording(atCaps)).not.toThrow();
  });
});

const boolean = (path: string, value: unknown) => [path, value, `${path} must be true or false, got ${value === undefined ? 'nothing' : JSON.stringify(value)}`] as const;

// Each one tampers with one path of a valid recording of navRun: events 0 to 4 are the gps, baro,
// mag, mission and setpoint events.
const NAVIGATION_CRITERIA = ['maxPositionErrorM', 'maxAltitudeErrorM', 'maxEstimateErrorRad', 'maxClimbMS', 'maxAltitudeOvershootM'];
const NAVIGATION_PATH_ERRORS: (readonly [string, unknown, string | RegExp])[] = [
  ...at('scenario.criteria', NAVIGATION_CRITERIA).map((path) => finiteNumber(path, null)),
  ['scenario.criteria.mission', 1, 'scenario.criteria.mission must be an object, got 1'],
  ...at('scenario.criteria.mission', ['maxLegS', 'maxOvershootM']).map((path) => finiteNumber(path, undefined)),
  ...at('scenario.origin', ['latitudeRad', 'longitudeRad', 'altitudeM']).map((path) => finiteNumber(path, null)),
  finiteNumber('scenario.gps.seed', undefined),
  ['scenario.gps.params', null, 'scenario.gps.params must be an object, got null'],
  ...at('scenario.gps.params', ['positionSigmaM', 'driftSigmaM', 'driftTimeS', 'velocitySigmaMS']).map((path) => finiteNumber(path)),
  boolean('scenario.gps.params.outage', 'false'),
  boolean('scenario.gps.params.outage', undefined),
  finiteNumber('scenario.baro.seed'),
  ...at('scenario.baro.params', ['sigmaPa', 'offsetPa']).map((path) => finiteNumber(path, null)),
  boolean('scenario.baro.params.outage', 0),
  finiteNumber('scenario.mag.seed', null),
  finiteNumber('scenario.mag.params.sigmaUt'),
  ['scenario.mag.params.offsetUt', undefined, 'scenario.mag.params.offsetUt must be an object, got nothing'],
  ...at('scenario.mag.params.offsetUt', XYZ).map((path) => finiteNumber(path, undefined)),
  boolean('scenario.mag.params.outage', null),
  ['scenario.mission[1]', 5, 'scenario.mission[1] must be an object, got 5'],
  ...at('scenario.mission[1]', ['latitudeRad', 'longitudeRad', 'altitudeM']).map((path) => finiteNumber(path)),
  ['events[0].event.params', undefined, 'events[0].event.params must be an object, got nothing'],
  finiteNumber('events[0].event.params.driftSigmaM', null),
  boolean('events[0].event.params.outage', 1),
  finiteNumber('events[1].event.params.offsetPa'),
  boolean('events[1].event.params.outage', undefined),
  finiteNumber('events[2].event.params.offsetUt.y', null),
  boolean('events[2].event.params.outage', 'true'),
  ['events[3].event.waypoints', null, 'events[3].event.waypoints must be an array, got null'],
  ['events[3].event.waypoints[0]', [], 'events[3].event.waypoints[0] must be an object, got an array'],
  finiteNumber('events[3].event.waypoints[1].altitudeM', undefined),
  finiteNumber('events[3].event.current', undefined),
  finiteNumber('events[3].event.current', '1'),

  // The sim's own checks, with their paths.
  ['scenario.origin', undefined, 'scenario.origin must be given with a GPS, a barometer or a magnetometer, got nothing'],
  ['scenario.origin.latitudeRad', 1.5, /^scenario\.origin\.latitudeRad must be within ±1\.48/],
  ['scenario.gps.seed', -1, 'scenario.gps.seed must be a whole number in [0, 4294967295], got -1'],
  ['scenario.gps.params.driftTimeS', 0, 'scenario.gps.params.driftTimeS must be > 0 and finite as float32, got 0'],
  ['scenario.baro.params.sigmaPa', -1, 'scenario.baro.params.sigmaPa must be >= 0 and finite as float32, got -1'],
  ['scenario.mag.params.offsetUt.x', 1e39, 'scenario.mag.params.offsetUt.x must be finite as float32, got 1e+39'],
  ['scenario.mission[0].latitudeRad', -2, 'scenario.mission[0].latitudeRad must be within ±π/2, got -2'],
  ['scenario.target.latitudeRad', 2, 'scenario.target.latitudeRad must be within ±π/2, got 2'],
  ['scenario.flight.navigation.maxTiltRad', -1, 'scenario.flight.navigation.maxTiltRad must be >= 0 and finite as float32, got -1'],
  ['scenario.gps', undefined, 'events[0].event.kind is "gps", but the scenario has no GPS'],
  ['scenario.baro', undefined, 'events[1].event.kind is "baro", but the scenario has no barometer'],
  ['scenario.mag', undefined, 'events[2].event.kind is "mag", but the scenario has no magnetometer'],
  ['events[0].event.params.velocitySigmaMS', -1, 'events[0].event.params.velocitySigmaMS must be >= 0 and finite as float32, got -1'],
  ['events[3].event.current', 2, 'events[3].event.current must be a whole number in [0, 1], got 2'],
  ['events[3].event.waypoints[1].longitudeRad', Number.POSITIVE_INFINITY, 'events[3].event.waypoints[1].longitudeRad must be a finite number, got Infinity'],
  ['events[4].event.target.mode', 7, `events[4].event.target.mode ${MODE} 7`],
  ['events[4].event.target.longitudeRad', Number.NEGATIVE_INFINITY, 'events[4].event.target.longitudeRad must be a finite number, got -Infinity'],
];

describe('parseQuadRecording of a navigation run', () => {
  const recording = createQuadRecording(navScenario, navRun());

  it('reads back exactly what was written', () => {
    expect(parseQuadRecording(json(recording))).toEqual(recording);
  });

  it('keeps only the known fields', () => {
    const input = [
      ['scenario.origin.datum', 'WGS84'],
      ['scenario.gps.params.fixType', 3],
      ['scenario.mission[0].speed', 5],
      ['events[3].event.loop', true],
      ['samples[0].sensors.temperatureC', 20],
      ['samples[0].sensors.gps.satellites', 9],
    ].reduce((value, [path, extra]) => edit(value, String(path), extra), json(recording));
    expect(parseQuadRecording(input)).toEqual(recording);
  });

  it('takes a scenario without the sensors or the mission', () => {
    const bare = ['scenario.origin', 'scenario.gps', 'scenario.baro', 'scenario.mag', 'scenario.mission'].reduce(
      (value, path) => edit(value, path, undefined),
      edit(json(recording), 'events', []),
    );
    const parsed = parseQuadRecording(bare).scenario;
    expect(Object.keys(parsed).filter((key) => ['origin', 'gps', 'baro', 'mag', 'mission'].includes(key))).toEqual([]);
  });

  it('takes criteria without the navigation checks', () => {
    const bare = [...NAVIGATION_CRITERIA, 'mission'].reduce((value, key) => edit(value, `scenario.criteria.${key}`, undefined), json(recording));
    expect(parseQuadRecording(bare).scenario.criteria).toEqual(scenario.criteria);
  });

  it.each(NAVIGATION_PATH_ERRORS)('rejects %s = %s', (path, value, message) => {
    expect(() => parseQuadRecording(edit(json(recording), path, value))).toThrow(typeof message === 'string' ? new Error(message) : message);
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

  it('compares the contact and the air from version 3 on', () => {
    const touching = changed(3, (s) => ({ ...s, contact: true }));
    const windy = changed(3, (s) => ({ ...s, windMS: { ...s.windMS, y: 1 } }));
    expect(compareQuadSamples(samples, touching)).toEqual({ matches: false, tick: 3, reason: 'contact differs at tick 3: false recorded, true replayed' });
    expect(compareQuadSamples(samples, windy)).toEqual({ matches: false, tick: 3, reason: 'windMS.y differs at tick 3: 0 recorded, 1 replayed' });
    expect(compareQuadSamples(samples, touching, 2)).toEqual({ matches: true });
    expect(compareQuadSamples(samples, windy, 2)).toEqual({ matches: true });
  });

  it('compares a version 2 run on every field, the navigation and the new flags included', () => {
    const withFlags = changed(5, (s) => ({ ...s, output: { ...s.output, flags: s.output.flags | FLIGHT_FLAG_NO_HEADING } }));
    expect(compareQuadSamples(samples, withFlags, 2)).toEqual({ matches: false, tick: 5, reason: 'output.flags differs at tick 5: 0 recorded, 4 replayed' });
    expect(compareQuadSamples(samples, withFlags)).toEqual(compareQuadSamples(samples, withFlags, 2));
    const navigation: [string, (s: QuadSample) => QuadSample][] = [
      ['target.mode', (s) => ({ ...s, target: { ...s.target, mode: FLIGHT_MODE_MISSION } })],
      ['sensors.pressurePa', (s) => ({ ...s, sensors: { ...s.sensors, pressurePa: 1 } })],
      ['sensors.fresh', (s) => ({ ...s, sensors: { ...s.sensors, fresh: 7 } })],
      ['output.collective', (s) => ({ ...s, output: { ...s.output, collective: 0.5 } })],
      ['output.homeLatitudeRad', (s) => ({ ...s, output: { ...s.output, homeLatitudeRad: 0.5 } })],
    ];
    for (const [path, change] of navigation) {
      expect(compareQuadSamples(samples, changed(6, change), 2)).toMatchObject({ matches: false, tick: 6, reason: expect.stringMatching(`^${path} differs`) });
      expect(compareQuadSamples(samples, changed(6, change), 1)).toEqual({ matches: true });
    }
  });

  it('compares a version 1 run only on what version 1 recorded, its flags as M3 knew them', () => {
    expect(QUAD_V1_SAMPLE_FIELDS.map(([path]) => path)).toEqual(
      QUAD_V2_SAMPLE_FIELDS.map(([path]) => path).filter(
        (path) => !/^sensors\.|^target\.(mode|climbRateMS|latitudeRad|longitudeRad|altitudeM|headingRad)$|^output\.(positionM|velocityMS|velocitySetpointMS|accelerationSetpointMS2)\.|^output\.(tilt|heading|collective|mission|home)/.test(path),
      ),
    );
    const newFlags = FLIGHT_FLAG_NO_HEADING | FLIGHT_FLAG_NO_POSITION | 2 ** 31;
    expect(compareQuadSamples(samples, changed(5, (s) => ({ ...s, output: { ...s.output, flags: s.output.flags | newFlags } })), 1)).toEqual({ matches: true });
    for (const flag of [FLIGHT_FLAG_FAILSAFE, FLIGHT_FLAG_UNALIGNED]) {
      const replayed = changed(5, (s) => ({ ...s, output: { ...s.output, flags: s.output.flags | flag | FLIGHT_FLAG_NO_HEADING } }));
      expect(compareQuadSamples(samples, replayed, 1)).toEqual({ matches: false, tick: 5, reason: `output.flags differs at tick 5: 0 recorded, ${flag} replayed` });
    }
    expect(compareQuadSamples(samples, changed(4, (s) => ({ ...s, target: { ...s.target, throttle: 0.9 } })), 1)).toMatchObject({ matches: false, tick: 4 });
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

  it('replays exactly from its file, setpoints, retunes, IMU changes and kicks included, on a weak motor', async () => {
    const vehicle = { ...quadHover.vehicle, motorThrustScale: { ...quadHover.vehicle.motorThrustScale, motorRearRight: 0.8 } };
    const scenario = { ...quadHover, vehicle, imu: { seed: 1, params: mpu6050ImuParams } };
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

  it('replays exactly from its file, mode changes, mission edits, sensor params and outages included', async () => {
    const square = [
      { latitudeRad: 0.7, longitudeRad: 0.2, altitudeM: 5 },
      { latitudeRad: 0.70001, longitudeRad: 0.2, altitudeM: 5 },
      { latitudeRad: 0.70001, longitudeRad: 0.20001, altitudeM: 8 },
    ];
    const scenario: QuadScenario = {
      ...quadHover,
      durationS: 3,
      imu: { seed: 1, params: mpu6050ImuParams },
      origin: { latitudeRad: 0.7, longitudeRad: 0.2, altitudeM: 120 },
      gps: { seed: 2, params: neoM8GpsParams },
      baro: { seed: 3, params: ms5611BaroParams },
      mag: { seed: 4, params: hmc5883lMagParams },
      mission: square,
    };
    const live = createQuadSim(scenario, await createFlightCore(wasm));
    const target = (mode: QuadScenario['target']['mode'], change: Partial<QuadScenario['target']> = {}): QuadEvent => ({
      kind: 'setpoint',
      target: { ...quadHover.target, mode, ...change },
    });
    const schedule: [number, QuadEvent][] = [
      [0.3, { kind: 'mission', waypoints: [square[0]!, { latitudeRad: 0.700005, longitudeRad: 0.2, altitudeM: 6 }, ...square.slice(1)], current: 1 }],
      [0.6, target(FLIGHT_MODE_ALTITUDE, { climbRateMS: 0.5 })],
      [0.8, { kind: 'gps', params: { ...neoM8GpsParams, outage: true } }],
      [1, { kind: 'baro', params: { ...ms5611BaroParams, offsetPa: 30 } }],
      [1.1, { kind: 'baro', params: { ...ms5611BaroParams, offsetPa: 30, outage: true } }],
      [1.2, { kind: 'mag', params: { ...hmc5883lMagParams, outage: true } }],
      [1.3, { kind: 'baro', params: { ...ms5611BaroParams, offsetPa: 30 } }],
      [1.4, { kind: 'gps', params: neoM8GpsParams }],
      [1.5, { kind: 'mag', params: { ...hmc5883lMagParams, offsetUt: { x: 3, y: -1, z: 0 } } }],
      [1.8, target(FLIGHT_MODE_POSITION, { latitudeRad: 0.700008, longitudeRad: 0.200004, altitudeM: 4, headingRad: 1 })],
      [2, { kind: 'mission', waypoints: square.slice(1), current: 0 }],
      [2.2, target(FLIGHT_MODE_MISSION)],
      [2.5, target(FLIGHT_MODE_ANGLE, { rollRad: 5 * DEG })],
      [2.6, { kind: 'kick', deltaBodyRateRadS: { x: 1, y: 0, z: 0 } }],
    ];
    for (const [tS, event] of schedule) {
      while (live.tick < tickAt(tS)) live.step();
      live.apply(event);
    }
    while (!live.done) live.step();
    expect(new Set(live.samples.map((s) => s.sensors.fresh)).size).toBeGreaterThan(4);

    const file = JSON.stringify(createQuadRecording(scenario, live));
    const recording = parseQuadRecording(JSON.parse(file));
    expect(recording.events).toEqual(live.events);
    expect(replay(recording, await createFlightCore(wasm))).toEqual({ matches: true });

    const forged = parseQuadRecording(edit(JSON.parse(file), 'samples[700].sensors.pressurePa', 1));
    expect(replay(forged, await createFlightCore(wasm))).toMatchObject({ matches: false, tick: 700, reason: expect.stringMatching(/^sensors\.pressurePa/) });
  });
});

describe('a file the M3 core recorded', () => {
  // Noisy, aligned at tick 24 and released at 34, given a setpoint while held, then kicked, retuned
  // at tick 70 and given a gyro bias, as the build of 904a38a saved it.
  const file = async () => JSON.parse(await readFile(new URL('./quad-run-v1.json', import.meta.url), 'utf8')) as unknown;

  it('reads as a version 2 run without the navigation sensors or an origin, in angle mode', async () => {
    const saved = await file();
    const recording = parseQuadRecording(saved);
    const { scenario: v1, events, samples } = saved as unknown as { scenario: QuadScenario; events: { tick: number; event: QuadEvent }[]; samples: QuadSample[] };
    expect(recording.version).toBe(1);
    // With M8's vehicle fields from the defaults: four equal motors.
    expect(recording.scenario).toEqual({
      ...v1,
      target: angleTarget(v1.target),
      vehicle: { ...defaultQuadParams, ...v1.vehicle },
      flight: angleFlightParams(v1.flight),
      imu: { ...v1.imu, params: { ...v1.imu.params, frozen: false } },
    });
    expect(Object.keys(recording.scenario)).not.toContain('origin');
    expect(recording.events.map((e) => e.event.kind)).toEqual(['setpoint', 'kick', 'params', 'imu']);
    expect(recording.events[0]).toEqual({ ...events[0], event: { kind: 'setpoint', target: angleTarget((events[0]!.event as { target: QuadSample['target'] }).target) } });
    expect(recording.events[2]?.event).toEqual({ kind: 'params', flight: angleFlightParams((events[2]!.event as { flight: QuadScenario['flight'] }).flight) });
    expect(recording.samples).toHaveLength(samples.length);
    const zero = { x: 0, y: 0, z: 0 };
    const none = { magUt: zero, pressurePa: 0, gps: { latitudeRad: 0, longitudeRad: 0, velocityMS: zero }, fresh: 0 };
    const unrecorded = {
      positionM: zero,
      velocityMS: zero,
      velocitySetpointMS: zero,
      accelerationSetpointMS2: zero,
      tiltTargetRollRad: 0,
      tiltTargetPitchRad: 0,
      headingTargetRad: 0,
      collective: 0,
      missionIndex: 0,
      homeLatitudeRad: 0,
      homeLongitudeRad: 0,
    };
    for (const [tick, sample] of recording.samples.entries()) {
      expect(QUAD_V1_SAMPLE_FIELDS.map(([, get]) => get(sample))).toEqual(QUAD_V1_SAMPLE_FIELDS.map(([, get]) => get(samples[tick]!)));
      expect([sample.held, sample.target, sample.sensors]).toEqual([samples[tick]!.held, angleTarget(samples[tick]!.target), none]);
      expect(sample.output).toMatchObject(unrecorded);
    }
  });

  it('ignores what version 2 added, which version 1 could not hold', async () => {
    const additions = [
      ['scenario.origin', { latitudeRad: 0.5, longitudeRad: 0, altitudeM: 0 }],
      ['scenario.gps', { seed: 1, params: neoM8GpsParams }],
      ['scenario.mission', []],
      ['scenario.criteria.maxPositionErrorM', 1],
      ['scenario.criteria.mission', { maxLegS: 1, maxOvershootM: 1 }],
      ['scenario.target.mode', FLIGHT_MODE_POSITION],
      ['scenario.flight.position', { horizontalTauS: 1 }],
      ['samples[0].sensors', { fresh: 7 }],
      ['samples[0].output.collective', 0.5],
    ] as const;
    const saved = await file();
    const added = additions.reduce((value, [path, extra]) => edit(value, path, extra), saved);
    expect(parseQuadRecording(added)).toEqual(parseQuadRecording(saved));
  });

  it('replays to a match through this core, its flags compared as version 1 knew them', async () => {
    const recording = parseQuadRecording(await file());
    expect(replay(recording, await createFlightCore(wasm))).toEqual({ matches: true });
    // Compared in full, what version 1 never recorded differs.
    const replayed = runQuadScenario(recording.scenario, await createFlightCore(wasm), recording.events);
    expect(compareQuadSamples(recording.samples, replayed, 2)).toMatchObject({ matches: false });
  });

  it('names the first sample a changed gain moves', async () => {
    const saved = await file();
    // The retune at tick 70 set the roll rate kp; tick 70 is the first its change can reach.
    const changed = parseQuadRecording(edit(saved, 'events[2].event.flight.rollRate.kp', 0.09));
    expect(replay(changed, await createFlightCore(wasm))).toEqual({ matches: false, tick: 70, reason: expect.stringMatching(/^output\.motor\w+ differs at tick 70: /) });
  });

  it('refuses the navigation events, which version 1 did not have', async () => {
    const withMission = edit(await file(), 'events[1].event', { kind: 'mission', waypoints: [], current: 0 });
    expect(() => parseQuadRecording(withMission)).toThrow(new Error('events[1].event.kind must be "params", "imu", "setpoint" or "kick", got "mission"'));
  });
});

describe('a version 3 recording', () => {
  it('reads back the wind, the ground, the touchdown limit, their events and the contact, and replays to a match', () => {
    const sim = createQuadSim(groundScenario, quadRecordingCore().core, groundEvents);
    while (!sim.done) sim.step();
    const recording = createQuadRecording(groundScenario, sim);
    expect(recording.events).toEqual(groundEvents);
    expect(recording.samples.some((s) => s.contact)).toBe(true);
    // Calm from the tick of the wind event, with no gust left over.
    expect(recording.samples[3]!.windMS).not.toEqual(stillAir.meanMS);
    expect(recording.samples.slice(4).map((s) => s.windMS)).toEqual(recording.samples.slice(4).map(() => stillAir.meanMS));
    const parsed = parseQuadRecording(json(recording));
    expect(parsed).toEqual(recording);
    expect(replay(parsed, quadRecordingCore().core)).toEqual({ matches: true });
  });
});

describe('a file recorded before M8', () => {
  // The square mission with a 10-sample alignment, released at tick 19, with every event kind,
  // scheduled and live, as the build of 929df27 saved it. M8's physics must make it again bit for bit.
  it('replays to a match', async () => {
    const recording = parseQuadRecording(JSON.parse(await readFile(new URL('./quad-run-v2.json', import.meta.url), 'utf8')));
    expect(recording.version).toBe(2);
    expect(new Set(recording.events.map((e) => e.event.kind))).toEqual(new Set(['params', 'kick', 'imu', 'gps', 'baro', 'mag', 'mission', 'setpoint']));
    expect(replay(recording, await createFlightCore(wasm))).toEqual({ matches: true });
  });
});
