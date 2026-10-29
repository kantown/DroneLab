import type { EstimatorParams, FlightCore, FlightParams, NavigationParams, PidOutput, PidParams, PositionParams } from '@dronelab/flight-wasm';
import { defaultQuadParams, type QuadGround, type QuadMotors, type QuadParams, type WindParams } from '@dronelab/physics';
import type { BaroParams, GpsParams, MagParams } from '@dronelab/sim-sensors';

import {
  array,
  describe,
  ESTIMATOR_KEYS,
  finite,
  numbers,
  object,
  parseBoolean,
  parseEvents,
  parseImu,
  parseImuParams,
  parseMode,
  parseReading,
  parseSensor,
  parseUint32,
  XYZ,
} from './parse';
import {
  angleFlightParams,
  angleTarget,
  createQuadSim,
  jitterSteps,
  QUAD_SAMPLE_FIELDS,
  QUAD_V1_SAMPLE_FIELDS,
  QUAD_V2_SAMPLE_FIELDS,
  type QuadCriteria,
  type QuadEvent,
  type QuadEventAt,
  type QuadOutput,
  type QuadSample,
  type QuadScenario,
  type QuadSensors,
  type QuadTarget,
  type QuadWaypoint,
} from './quad';

export const QUAD_RECORDING_FORMAT = 'dronelab.quad-run';
export const QUAD_RECORDING_VERSION = 3;
export type QuadRecordingVersion = 1 | 2 | typeof QUAD_RECORDING_VERSION;

// What a run was given (scenario, events) and what it produced (samples), so a replay can be checked.
export interface QuadRecording {
  format: typeof QUAD_RECORDING_FORMAT;
  // The file's. A version 1 file, from M3, reads as a run of this version without the navigation
  // sensors, a version 2 one, from M4 to M7, in still air with no ground, and a replay of either is
  // compared only on what it recorded.
  version: QuadRecordingVersion;
  scenario: QuadScenario;
  events: QuadEventAt[];
  samples: QuadSample[];
}

export interface QuadRun {
  readonly events: readonly QuadEventAt[];
  readonly samples: readonly QuadSample[];
}

// `tick` is the first tick whose sample differs, or the length of the shorter run.
export type QuadReplayCheck = { matches: true } | { matches: false; tick: number; reason: string };

// Built through the parser so that what is exported always imports: it is a deep copy, and a NaN or
// infinity (which JSON.stringify would write as null) throws here rather than when the file is read.
export function createQuadRecording(scenario: QuadScenario, run: QuadRun): QuadRecording {
  return parseQuadRecording({
    format: QUAD_RECORDING_FORMAT,
    version: QUAD_RECORDING_VERSION,
    scenario,
    events: run.events,
    samples: run.samples,
  });
}

// For untrusted input, e.g. JSON.parse of an imported file. Returns fresh objects holding only the
// known fields, or throws naming the first offending path.
export function parseQuadRecording(json: unknown): QuadRecording {
  const recording = object(json, 'recording');
  if (recording.format !== QUAD_RECORDING_FORMAT) {
    throw new Error(`format must be "${QUAD_RECORDING_FORMAT}", got ${describe(recording.format)}`);
  }
  const { version } = recording;
  if (version !== 1 && version !== 2 && version !== QUAD_RECORDING_VERSION) {
    throw new Error(`version must be 1, 2 or ${QUAD_RECORDING_VERSION}, got ${describe(version)}`);
  }
  const scenario = parseScenario(recording.scenario, 'scenario', version);
  checkScenario(scenario);
  const events = parseEvents(recording.events, 'events', (event, path) => parseEvent(event, path, version));
  checkReplays(scenario, events);
  return {
    format: QUAD_RECORDING_FORMAT,
    version,
    scenario,
    events,
    samples: array(recording.samples, 'samples').map((sample, i) => parseSample(sample, `samples[${i}]`, version)),
  };
}

// A replay of an older recording is compared only on what that version recorded.
export function compareQuadSamples(
  recorded: readonly QuadSample[],
  replayed: readonly QuadSample[],
  version: QuadRecordingVersion = QUAD_RECORDING_VERSION,
): QuadReplayCheck {
  const fields = version === 1 ? QUAD_V1_SAMPLE_FIELDS : version === 2 ? QUAD_V2_SAMPLE_FIELDS : QUAD_SAMPLE_FIELDS;
  for (const [tick, a] of recorded.entries()) {
    const b = replayed[tick];
    if (!b) break;
    if (a.held !== b.held) {
      return { matches: false, tick, reason: `held differs at tick ${tick}: ${a.held} recorded, ${b.held} replayed` };
    }
    if (version === QUAD_RECORDING_VERSION && a.contact !== b.contact) {
      return { matches: false, tick, reason: `contact differs at tick ${tick}: ${a.contact} recorded, ${b.contact} replayed` };
    }
    // !== rather than Object.is: JSON writes -0 as 0, and a recording cannot hold NaN.
    const differs = fields.find(([, get]) => get(a) !== get(b));
    if (differs) {
      const [path, get] = differs;
      return { matches: false, tick, reason: `${path} differs at tick ${tick}: ${get(a)} recorded, ${get(b)} replayed` };
    }
  }
  if (recorded.length !== replayed.length) {
    return {
      matches: false,
      tick: Math.min(recorded.length, replayed.length),
      reason: `the recording has ${recorded.length} samples, the replay ${replayed.length}`,
    };
  }
  return { matches: true };
}

// Never stepped: it only lets the parser run the sim's own checks without a real core, which accepts
// every mission those checks pass.
const INERT_CORE: FlightCore = {
  setParams() {},
  reset() {},
  update() {
    throw new Error('the inert core is never stepped');
  },
  loadMission: () => true,
  mission: () => [],
  nedFromHome: () => null,
  layout: () => [],
  values: () => [],
  messages: () => [],
  schema: () => new Uint8Array(0),
  contractHash: () => 0,
  coreId: 0,
  sourceId: 0,
  platform: 0,
};

// A file of a few hundred bytes can ask for any amount of work, and the app steps a run
// synchronously and keeps every sample. 150000 controller steps is 5 min at the built-in 500 Hz
// (about 240 MB of JSON); 100 physics steps per tick is 25 times the built-in 4 and keeps the worst
// case, 1.5e7 physics steps, around 2 s.
const MAX_TICKS = 150_000;
const MAX_PHYSICS_STEPS_PER_TICK = 100;

function checkScenario(scenario: QuadScenario) {
  const physicsSteps = Math.round(scenario.controlDtS / scenario.physicsDtS);
  if (physicsSteps > MAX_PHYSICS_STEPS_PER_TICK) {
    throw new Error(`scenario.controlDtS / scenario.physicsDtS must be at most ${MAX_PHYSICS_STEPS_PER_TICK}, got ${physicsSteps}`);
  }
  const lastTick = Math.round(scenario.durationS / scenario.controlDtS);
  if (lastTick > MAX_TICKS) {
    throw new Error(`scenario.durationS / scenario.controlDtS must be at most ${MAX_TICKS}, got ${lastTick}`);
  }
  // The sim draws every tick when it is made, so the jitter's work is bounded before.
  const jitter = scenario.controlJitter;
  if (jitter) {
    const [, most] = jitterSteps(jitter, scenario.physicsDtS, 'scenario.controlJitter');
    if (most > MAX_PHYSICS_STEPS_PER_TICK) {
      throw new Error(`scenario.controlJitter.maxS / scenario.physicsDtS must be at most ${MAX_PHYSICS_STEPS_PER_TICK}, got ${most}`);
    }
    const ticks = Math.floor(scenario.durationS / jitter.minS);
    if (ticks > MAX_TICKS) throw new Error(`scenario.durationS / scenario.controlJitter.minS must be at most ${MAX_TICKS}, got ${ticks}`);
  }
}

// The sim's own checks on the scenario and the events (gains that overflow its float32 core, say),
// so a recording that parses also starts, and its replay cannot throw. The sim calls the events its
// schedule.
function checkReplays(scenario: QuadScenario, events: readonly QuadEventAt[]) {
  try {
    createQuadSim(scenario, INERT_CORE, events);
  } catch (e) {
    throw new Error((e instanceof Error ? e.message : String(e)).replace(/^schedule/, 'events'), { cause: e });
  }
}

const WXYZ = ['w', 'x', 'y', 'z'] as const;
const MOTORS = ['motorFrontLeft', 'motorFrontRight', 'motorRearRight', 'motorRearLeft'] as const satisfies readonly (keyof QuadMotors)[];
const PID_KEYS = ['kp', 'ki', 'kd', 'iLimit', 'outLimit'] as const satisfies readonly (keyof PidParams)[];
const PID_TERMS = ['p', 'i', 'd', 'out'] as const satisfies readonly (keyof PidOutput)[];
const ANGLE_TARGET_KEYS = ['rollRad', 'pitchRad', 'yawRateRadS', 'throttle'] as const satisfies readonly (keyof QuadTarget)[];
const TARGET_KEYS = ['climbRateMS', 'latitudeRad', 'longitudeRad', 'altitudeM', 'headingRad'] as const satisfies readonly (keyof QuadTarget)[];
const HEADING_KEYS = ['magKp', 'magMinHorizontalUt', 'declinationRad', 'magTimeoutS', 'compensatedKp'] as const satisfies readonly (keyof EstimatorParams)[];
const POSITION_KEYS = [
  'horizontalTauS',
  'verticalTauS',
  'gpsTimeoutS',
  'baroTimeoutS',
  'accelerationCutoffHz',
] as const satisfies readonly (keyof PositionParams)[];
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
] as const satisfies readonly (keyof NavigationParams)[];
const NAVIGATION_CRITERIA_KEYS = [
  'maxPositionErrorM',
  'maxAltitudeErrorM',
  'maxEstimateErrorRad',
  'maxClimbMS',
  'maxAltitudeOvershootM',
] as const satisfies readonly (keyof QuadCriteria)[];
const GEODETIC_KEYS = ['latitudeRad', 'longitudeRad', 'altitudeM'] as const;
const V1_KINDS = ['params', 'imu', 'setpoint', 'kick'] as const;
const V2_KINDS = [...V1_KINDS, 'gps', 'baro', 'mag', 'mission'] as const;
const KINDS = [...V2_KINDS, 'wind', 'motors'] as const satisfies readonly QuadEvent['kind'][];

// Ranges are left to the sim's own checks.
function parseScenario(value: unknown, path: string, version: QuadRecordingVersion): QuadScenario {
  const scenario = object(value, path);
  if (typeof scenario.name !== 'string') throw new Error(`${path}.name must be a string, got ${describe(scenario.name)}`);
  const initial = object(scenario.initial, `${path}.initial`);
  const parsed: QuadScenario = {
    name: scenario.name,
    ...numbers(scenario, path, ['durationS', 'physicsDtS', 'controlDtS', 'releaseS']),
    initial: {
      positionM: numbers(initial.positionM, `${path}.initial.positionM`, XYZ),
      attitude: numbers(initial.attitude, `${path}.initial.attitude`, WXYZ),
    },
    target: parseTarget(scenario.target, `${path}.target`, version),
    vehicle: parseVehicle(scenario.vehicle, `${path}.vehicle`, version),
    flight: parseFlight(scenario.flight, `${path}.flight`, version),
    imu: parseImu(scenario.imu, `${path}.imu`, frozenField(version)),
    criteria: parseCriteria(scenario.criteria, `${path}.criteria`, version),
  };
  // Version 1 had none of these.
  if (version === 1) return parsed;
  if (scenario.origin !== undefined) parsed.origin = numbers(scenario.origin, `${path}.origin`, GEODETIC_KEYS);
  if (scenario.gps !== undefined) parsed.gps = parseSensor(scenario.gps, `${path}.gps`, parseGpsParams);
  if (scenario.baro !== undefined) parsed.baro = parseSensor(scenario.baro, `${path}.baro`, parseBaroParams);
  if (scenario.mag !== undefined) parsed.mag = parseSensor(scenario.mag, `${path}.mag`, parseMagParams);
  if (scenario.mission !== undefined) parsed.mission = parseWaypoints(scenario.mission, `${path}.mission`);
  // Nor had version 2 these.
  if (version === 2) return parsed;
  if (scenario.wind !== undefined) parsed.wind = parseSensor(scenario.wind, `${path}.wind`, parseWindParams);
  if (scenario.ground !== undefined) parsed.ground = parseGround(scenario.ground, `${path}.ground`);
  if (scenario.controlJitter !== undefined) parsed.controlJitter = numbers(scenario.controlJitter, `${path}.controlJitter`, ['seed', 'minS', 'maxS']);
  return parsed;
}

const frozenField = (version: QuadRecordingVersion) => (version === QUAD_RECORDING_VERSION ? 'required' : 'optional');

function parseWindParams(value: unknown, path: string): WindParams {
  const params = object(value, path);
  return { meanMS: numbers(params.meanMS, `${path}.meanMS`, XYZ), ...numbers(params, path, ['turbulenceSigmaMS', 'turbulenceTimeS']) };
}

function parseGround(value: unknown, path: string): QuadGround {
  const ground = object(value, path);
  return { ...numbers(ground, path, ['zM', 'friction']), groundEffect: parseBoolean(ground.groundEffect, `${path}.groundEffect`) };
}

function parseCriteria(value: unknown, path: string, version: QuadRecordingVersion): QuadCriteria {
  const criteria = object(value, path);
  const parsed: QuadCriteria = numbers(criteria, path, ['settledFromS', 'maxTiltErrorRad', 'maxYawRateErrorRadS']);
  // Version 1 had none of the navigation checks, each of which a scenario may leave out.
  if (version === 1) return parsed;
  for (const key of NAVIGATION_CRITERIA_KEYS) if (criteria[key] !== undefined) parsed[key] = finite(criteria[key], `${path}.${key}`);
  if (criteria.mission !== undefined) parsed.mission = numbers(criteria.mission, `${path}.mission`, ['maxLegS', 'maxOvershootM']);
  if (version === QUAD_RECORDING_VERSION && criteria.maxTouchdownSpeedMS !== undefined) {
    parsed.maxTouchdownSpeedMS = finite(criteria.maxTouchdownSpeedMS, `${path}.maxTouchdownSpeedMS`);
  }
  return parsed;
}

// A file from before M8 has none of its vehicle fields: it flew four equal motors, with no ground for
// the gear to touch, so the defaults stand in for them. Version 3 holds them all.
function parseVehicle(value: unknown, path: string, version: QuadRecordingVersion): QuadParams {
  const vehicle = object(value, path);
  const optional = version !== QUAD_RECORDING_VERSION;
  const m8 = (key: (typeof M8_VEHICLE_KEYS)[number]) =>
    optional && vehicle[key] === undefined ? defaultQuadParams[key] : finite(vehicle[key], `${path}.${key}`);
  return {
    ...numbers(vehicle, path, ['massKg', 'armM', 'maxThrustN', 'motorTimeConstantS', 'yawTorquePerThrustM', 'dragKgS']),
    inertiaKgM2: numbers(vehicle.inertiaKgM2, `${path}.inertiaKgM2`, XYZ),
    motorThrustScale:
      optional && vehicle.motorThrustScale === undefined
        ? { ...defaultQuadParams.motorThrustScale }
        : numbers(vehicle.motorThrustScale, `${path}.motorThrustScale`, MOTORS),
    ...(Object.fromEntries(M8_VEHICLE_KEYS.map((key) => [key, m8(key)])) as Record<(typeof M8_VEHICLE_KEYS)[number], number>),
  };
}

const M8_VEHICLE_KEYS = ['gearHeightM', 'gearStiffnessNM', 'gearDampingNSM', 'propRadiusM'] as const satisfies readonly (keyof QuadParams)[];

// Version 1 knew only angle mode, on the IMU alone.
function parseTarget(value: unknown, path: string, version: QuadRecordingVersion): QuadTarget {
  if (version === 1) return angleTarget(numbers(value, path, ANGLE_TARGET_KEYS));
  const target = object(value, path);
  return { ...numbers(target, path, ANGLE_TARGET_KEYS), mode: parseMode(target.mode, `${path}.mode`), ...numbers(target, path, TARGET_KEYS) };
}

function parseFlight(value: unknown, path: string, version: QuadRecordingVersion): FlightParams {
  const flight = object(value, path);
  const loops = {
    ...numbers(flight, path, ['angleKp', 'tiltRateLimitRadS', 'dCutoffHz']),
    rollRate: numbers(flight.rollRate, `${path}.rollRate`, PID_KEYS),
    pitchRate: numbers(flight.pitchRate, `${path}.pitchRate`, PID_KEYS),
    yawRate: numbers(flight.yawRate, `${path}.yawRate`, PID_KEYS),
  };
  if (version === 1) return angleFlightParams({ ...loops, attitude: numbers(flight.attitude, `${path}.attitude`, ESTIMATOR_KEYS) });
  const attitude = object(flight.attitude, `${path}.attitude`);
  const navigation = object(flight.navigation, `${path}.navigation`);
  return {
    ...loops,
    attitude: {
      ...numbers(attitude, `${path}.attitude`, [...ESTIMATOR_KEYS, ...HEADING_KEYS]),
      magOffsetUt: numbers(attitude.magOffsetUt, `${path}.attitude.magOffsetUt`, XYZ),
    },
    position: numbers(flight.position, `${path}.position`, POSITION_KEYS),
    navigation: {
      ...numbers(navigation, `${path}.navigation`, NAVIGATION_KEYS),
      velocity: numbers(navigation.velocity, `${path}.navigation.velocity`, PID_KEYS),
      climb: numbers(navigation.climb, `${path}.navigation.climb`, PID_KEYS),
    },
  };
}

function parseGpsParams(value: unknown, path: string): GpsParams {
  const params = object(value, path);
  return {
    ...numbers(params, path, ['positionSigmaM', 'driftSigmaM', 'driftTimeS', 'velocitySigmaMS']),
    outage: parseBoolean(params.outage, `${path}.outage`),
  };
}

function parseBaroParams(value: unknown, path: string): BaroParams {
  const params = object(value, path);
  return { ...numbers(params, path, ['sigmaPa', 'offsetPa']), outage: parseBoolean(params.outage, `${path}.outage`) };
}

function parseMagParams(value: unknown, path: string): MagParams {
  const params = object(value, path);
  return {
    sigmaUt: finite(params.sigmaUt, `${path}.sigmaUt`),
    offsetUt: numbers(params.offsetUt, `${path}.offsetUt`, XYZ),
    outage: parseBoolean(params.outage, `${path}.outage`),
  };
}

function parseWaypoints(value: unknown, path: string): QuadWaypoint[] {
  return array(value, path).map((waypoint, i) => numbers(waypoint, `${path}[${i}]`, GEODETIC_KEYS));
}

const oneOf = (kinds: readonly string[]) => `${kinds.slice(0, -1).map((k) => `"${k}"`).join(', ')} or "${kinds.at(-1)}"`;

function parseEvent(value: unknown, path: string, version: QuadRecordingVersion): QuadEvent {
  const event = object(value, path);
  const kinds: readonly unknown[] = version === 1 ? V1_KINDS : version === 2 ? V2_KINDS : KINDS;
  if (!kinds.includes(event.kind)) throw new Error(`${path}.kind must be ${oneOf(kinds as string[])}, got ${describe(event.kind)}`);
  switch (event.kind as QuadEvent['kind']) {
    case 'params':
      return { kind: 'params', flight: parseFlight(event.flight, `${path}.flight`, version) };
    case 'imu':
      return { kind: 'imu', params: parseImuParams(event.params, `${path}.params`, frozenField(version)) };
    case 'gps':
      return { kind: 'gps', params: parseGpsParams(event.params, `${path}.params`) };
    case 'baro':
      return { kind: 'baro', params: parseBaroParams(event.params, `${path}.params`) };
    case 'mag':
      return { kind: 'mag', params: parseMagParams(event.params, `${path}.params`) };
    case 'setpoint':
      return { kind: 'setpoint', target: parseTarget(event.target, `${path}.target`, version) };
    case 'kick':
      return { kind: 'kick', deltaBodyRateRadS: numbers(event.deltaBodyRateRadS, `${path}.deltaBodyRateRadS`, XYZ) };
    case 'wind':
      return { kind: 'wind', params: parseWindParams(event.params, `${path}.params`) };
    case 'motors':
      return { kind: 'motors', thrustScale: numbers(event.thrustScale, `${path}.thrustScale`, MOTORS) };
    case 'mission':
      return { kind: 'mission', waypoints: parseWaypoints(event.waypoints, `${path}.waypoints`), current: finite(event.current, `${path}.current`) };
  }
}

function parseSample(value: unknown, path: string, version: QuadRecordingVersion): QuadSample {
  const sample = object(value, path);
  return {
    tS: finite(sample.tS, `${path}.tS`),
    held: parseBoolean(sample.held, `${path}.held`),
    positionM: numbers(sample.positionM, `${path}.positionM`, XYZ),
    velocityMS: numbers(sample.velocityMS, `${path}.velocityMS`, XYZ),
    attitude: numbers(sample.attitude, `${path}.attitude`, WXYZ),
    bodyRateRadS: numbers(sample.bodyRateRadS, `${path}.bodyRateRadS`, XYZ),
    thrustN: numbers(sample.thrustN, `${path}.thrustN`, MOTORS),
    target: parseTarget(sample.target, `${path}.target`, version),
    imu: parseReading(sample.imu, `${path}.imu`),
    sensors: version === 1 ? noSensors() : parseSensors(sample.sensors, `${path}.sensors`),
    output: parseOutput(sample.output, `${path}.output`, version),
    // Older runs flew in still air with no ground, which is what is filled in.
    windMS: version === QUAD_RECORDING_VERSION ? numbers(sample.windMS, `${path}.windMS`, XYZ) : { x: 0, y: 0, z: 0 },
    contact: version === QUAD_RECORDING_VERSION && parseBoolean(sample.contact, `${path}.contact`),
  };
}

// Version 1 runs had none, and the replay compares none of what is filled in for them.
function noSensors(): QuadSensors {
  return { magUt: { x: 0, y: 0, z: 0 }, pressurePa: 0, gps: { latitudeRad: 0, longitudeRad: 0, velocityMS: { x: 0, y: 0, z: 0 } }, fresh: 0 };
}

function parseSensors(value: unknown, path: string): QuadSensors {
  const sensors = object(value, path);
  const gps = object(sensors.gps, `${path}.gps`);
  return {
    magUt: numbers(sensors.magUt, `${path}.magUt`, XYZ),
    pressurePa: finite(sensors.pressurePa, `${path}.pressurePa`),
    gps: { ...numbers(gps, `${path}.gps`, ['latitudeRad', 'longitudeRad']), velocityMS: numbers(gps.velocityMS, `${path}.gps.velocityMS`, XYZ) },
    fresh: parseUint32(sensors.fresh, `${path}.fresh`),
  };
}

function parseOutput(value: unknown, path: string, version: QuadRecordingVersion): QuadOutput {
  const output = object(value, path);
  const m3 = {
    ...numbers(output, path, MOTORS),
    rateSetpointRadS: numbers(output.rateSetpointRadS, `${path}.rateSetpointRadS`, XYZ),
    rollRatePid: numbers(output.rollRatePid, `${path}.rollRatePid`, PID_TERMS),
    pitchRatePid: numbers(output.pitchRatePid, `${path}.pitchRatePid`, PID_TERMS),
    yawRatePid: numbers(output.yawRatePid, `${path}.yawRatePid`, PID_TERMS),
    flags: parseUint32(output.flags, `${path}.flags`),
    attitude: numbers(output.attitude, `${path}.attitude`, WXYZ),
    gyroBiasRadS: numbers(output.gyroBiasRadS, `${path}.gyroBiasRadS`, XYZ),
  };
  // As for the sensors, nothing filled in here is compared.
  if (version === 1) {
    const zero = () => ({ x: 0, y: 0, z: 0 });
    return {
      ...m3,
      positionM: zero(),
      velocityMS: zero(),
      velocitySetpointMS: zero(),
      accelerationSetpointMS2: zero(),
      tiltTargetRollRad: 0,
      tiltTargetPitchRad: 0,
      headingTargetRad: 0,
      collective: 0,
      missionIndex: 0,
      homeLatitudeRad: 0,
      homeLongitudeRad: 0,
    };
  }
  return {
    ...m3,
    positionM: numbers(output.positionM, `${path}.positionM`, XYZ),
    velocityMS: numbers(output.velocityMS, `${path}.velocityMS`, XYZ),
    velocitySetpointMS: numbers(output.velocitySetpointMS, `${path}.velocitySetpointMS`, XYZ),
    accelerationSetpointMS2: numbers(output.accelerationSetpointMS2, `${path}.accelerationSetpointMS2`, XYZ),
    ...numbers(output, path, ['tiltTargetRollRad', 'tiltTargetPitchRad', 'headingTargetRad', 'collective']),
    missionIndex: parseUint32(output.missionIndex, `${path}.missionIndex`),
    ...numbers(output, path, ['homeLatitudeRad', 'homeLongitudeRad']),
  };
}
