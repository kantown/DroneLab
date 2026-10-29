import {
  CONTRACT_HASH,
  CORE_PLATFORM_WASM,
  encodeMessage,
  fnv1a32,
  LOG_FLAG_ORIGIN,
  LOG_FLAG_REAL_TIME,
  LOG_FLAG_ZERO_SIGNS_LOST,
  LOG_FORMAT_VERSION,
  LOG_SOURCE_SIM,
  MARKER_KIND_BARO,
  MARKER_KIND_GPS,
  MARKER_KIND_IMU,
  MARKER_KIND_KICK,
  MARKER_KIND_MAG,
  MARKER_KIND_MOTORS,
  MARKER_KIND_RELEASE,
  MARKER_KIND_WIND,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_HIL_TICK,
  MESSAGE_TYPE_MARKER,
  MESSAGE_TYPE_MISSION_LOAD,
  MESSAGE_TYPE_PARAMS,
  MESSAGE_TYPE_RESET,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SIM_TRUTH,
  SIM_TRUTH_FLAG_CONTACT,
  SIM_TRUTH_FLAG_HELD,
  type CorePlatform,
  type FlightOutput,
  type HilTick,
  type LogSource,
  type LogStart,
  type Message,
  type SensorFrame,
  type SimTruth,
  type Vec3,
} from '@dronelab/flight-wasm';
import { toBinaryAngle } from '@dronelab/physics';
import { LogWriter } from '@dronelab/telemetry';

import { coreTarget, coreWaypoint, type QuadEvent, type QuadEventAt, type QuadSample, type QuadScenario, type QuadWaypoint } from './quad';
import type { QuadRecordingVersion } from './quad-recording';

// A run as the sim made it, or as a recording holds it. The hashes are the caller's: the headless
// packages hash nothing, so the page computes the sim id and the recording's hash.
export type QuadLogInput = {
  scenario: QuadScenario;
  // Applied before the update of their tick; one at samples.length is a running sim's next tick.
  events: readonly QuadEventAt[];
  samples: readonly QuadSample[];
} & (
  | {
      fromRecording?: false;
      coreId: number;
      sourceId: number;
      platform: CorePlatform;
      // First 32 bits of the SHA-256 of the physics, sim-sensors and scenarios sources.
      simId: number;
      // LOG_SOURCE_SIM unless given; a lockstep HIL run is the same record of the board's calls.
      source?: LogSource;
      // A real-time HIL run's, by tick: the HIL_TICKs that came in each. Its log has them in place of
      // FLIGHT_OUTPUT, whose other fields the samples do not know.
      hilTicks?: readonly (readonly HilTick[])[];
    }
  | {
      fromRecording: true;
      version: QuadRecordingVersion;
      // First 32 bits of the SHA-256 of the recording's JSON file.
      recordingHash: number;
      // A recording never held the identity of the core that made it.
      coreId?: never;
      sourceId?: never;
      platform?: never;
      source?: never;
      hilTicks?: never;
    }
);

interface LogCore {
  coreId: number;
  sourceId: number;
  platform: CorePlatform;
  source: LogSource;
}

// An unknown core, on the only platform that records JSON.
const RECORDED_CORE: LogCore = Object.freeze({ coreId: 0, sourceId: 0, platform: CORE_PLATFORM_WASM, source: LOG_SOURCE_SIM });

// Changes the core does not see: only the readings and the physics they lead to.
const CHANGE_MARKERS = {
  imu: MARKER_KIND_IMU,
  gps: MARKER_KIND_GPS,
  baro: MARKER_KIND_BARO,
  mag: MARKER_KIND_MAG,
  wind: MARKER_KIND_WIND,
  motors: MARKER_KIND_MOTORS,
} as const;

const ZERO: Vec3 = Object.freeze({ x: 0, y: 0, z: 0 });

// The calls the core got, in the order it got them, with each tick's inputs, outputs and truth.
// Every value went into the core as a float32 or a binary angle, or came back as one, so the log's
// encoding gives back its exact bits.
export function quadRunToLog(input: QuadLogInput): Uint8Array {
  const { scenario, events, samples } = input;
  if (input.fromRecording && input.version === 1) {
    throw new Error('a version 1 recording cannot become a log: it lacks the navigation fields');
  }
  // The log times each tick at tick * controlDtS and gives the core controlDtS.
  if (scenario.controlJitter) throw new Error('a run with control-loop jitter cannot become a log: its ticks are not controlDtS apart');
  const core = input.fromRecording
    ? RECORDED_CORE
    : {
        coreId: checkU32(input.coreId, 'coreId'),
        sourceId: checkU32(input.sourceId, 'sourceId'),
        platform: input.platform,
        source: input.source ?? LOG_SOURCE_SIM,
      };
  const sessionId = input.fromRecording
    ? checkU32(input.recordingHash, 'recordingHash')
    : hashOf({ scenario, events, coreId: core.coreId, simId: checkU32(input.simId, 'simId') });
  checkEvents(events, samples.length);

  const { hilTicks } = input;
  if (hilTicks && hilTicks.length !== samples.length) throw new Error(`hilTicks must have one entry per sample, ${samples.length}, got ${hilTicks.length}`);
  const writer = new LogWriter(logStart(scenario, core, sessionId, input.fromRecording === true, hilTicks !== undefined));
  const write = (message: Message, tick: number) => writer.append(message, Math.round(tick * scenario.controlDtS * 1e6));
  write({ type: MESSAGE_TYPE_PARAMS, payload: scenario.flight }, 0);
  write({ type: MESSAGE_TYPE_RESET }, 0);
  write(missionLoad(scenario.mission ?? [], 0), 0);

  const release = samples.findIndex((sample) => !sample.held);
  let next = 0;
  const writeEvents = (tick: number) => {
    for (; events[next]?.tick === tick; next++) {
      const message = eventMessage(events[next]!.event, tick, release !== -1 && tick >= release);
      if (message) write(message, tick);
    }
  };
  let target: Uint8Array | undefined;
  samples.forEach((sample, tick) => {
    writeEvents(tick);
    if (tick === release) {
      write({ type: MESSAGE_TYPE_MARKER, payload: { tick, kind: MARKER_KIND_RELEASE, deltaBodyRateRadS: ZERO } }, tick);
    }
    const control: Message = { type: MESSAGE_TYPE_CONTROL_TARGET, payload: coreTarget(sample.target) };
    // Compared as encoded: a change too small for a float32 or a binary angle is none to the core.
    const bytes = encodeMessage(control);
    if (!target?.every((byte, i) => byte === bytes[i])) write(control, tick);
    target = bytes;
    write({ type: MESSAGE_TYPE_SENSOR_FRAME, payload: { tick, dtS: scenario.controlDtS, sensors: sensorFrame(sample) } }, tick);
    if (hilTicks) for (const payload of hilTicks[tick]!) write({ type: MESSAGE_TYPE_HIL_TICK, payload }, tick);
    else write({ type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload: { tick, output: flightOutput(sample) } }, tick);
    write({ type: MESSAGE_TYPE_SIM_TRUTH, payload: simTruth(sample, tick) }, tick);
  });
  writeEvents(samples.length);
  return writer.close();
}

// FNV-1a 32 of the scenario's canonical JSON: a scenario names itself the same however its fields
// are ordered, and the same after a recording's round trip.
export function quadScenarioHash(scenario: QuadScenario): number {
  return hashOf(scenario);
}

function logStart(scenario: QuadScenario, core: LogCore, sessionId: number, fromRecording: boolean, realTime: boolean): LogStart {
  const { origin } = scenario;
  let flags = origin ? LOG_FLAG_ORIGIN : 0;
  if (fromRecording) flags |= LOG_FLAG_ZERO_SIGNS_LOST;
  if (realTime) flags |= LOG_FLAG_REAL_TIME;
  return {
    formatVersion: LOG_FORMAT_VERSION,
    contractHash: CONTRACT_HASH,
    coreId: core.coreId,
    sourceId: core.sourceId,
    sessionId,
    platform: core.platform,
    source: core.source,
    scenarioHash: quadScenarioHash(scenario),
    controlDtS: scenario.controlDtS,
    originLatitudeBam: origin ? toBinaryAngle(origin.latitudeRad) : 0,
    originLongitudeBam: origin ? toBinaryAngle(origin.longitudeRad) : 0,
    originAltitudeM: origin?.altitudeM ?? 0,
    flags,
  };
}

function eventMessage(event: QuadEvent, tick: number, released: boolean): Message | undefined {
  switch (event.kind) {
    case 'params':
      return { type: MESSAGE_TYPE_PARAMS, payload: event.flight };
    case 'mission':
      return missionLoad(event.waypoints, event.current);
    // Held, the sim drops a kick: there is nothing to push.
    case 'kick':
      return released ? { type: MESSAGE_TYPE_MARKER, payload: { tick, kind: MARKER_KIND_KICK, deltaBodyRateRadS: event.deltaBodyRateRadS } } : undefined;
    // The core gets the setpoint with the tick's update.
    case 'setpoint':
      return undefined;
    default:
      return { type: MESSAGE_TYPE_MARKER, payload: { tick, kind: CHANGE_MARKERS[event.kind], deltaBodyRateRadS: ZERO } };
  }
}

function missionLoad(waypoints: readonly QuadWaypoint[], current: number): Message {
  return { type: MESSAGE_TYPE_MISSION_LOAD, payload: { current }, items: waypoints.map(coreWaypoint) };
}

function sensorFrame({ imu, sensors }: QuadSample): SensorFrame {
  const { gps } = sensors;
  return {
    gyroRadS: imu.gyroRadS,
    accelMS2: imu.accelMS2,
    magUt: sensors.magUt,
    pressurePa: sensors.pressurePa,
    gps: { latitudeBam: toBinaryAngle(gps.latitudeRad), longitudeBam: toBinaryAngle(gps.longitudeRad), velocityMS: gps.velocityMS },
    fresh: sensors.fresh,
  };
}

function flightOutput({ output }: QuadSample): FlightOutput {
  const { homeLatitudeRad, homeLongitudeRad, ...rest } = output;
  return { ...rest, homeLatitudeBam: toBinaryAngle(homeLatitudeRad), homeLongitudeBam: toBinaryAngle(homeLongitudeRad) };
}

function simTruth(sample: QuadSample, tick: number): SimTruth {
  const { thrustN } = sample;
  return {
    tick,
    positionM: sample.positionM,
    velocityMS: sample.velocityMS,
    attitude: sample.attitude,
    bodyRateRadS: sample.bodyRateRadS,
    thrustFrontLeftN: thrustN.motorFrontLeft,
    thrustFrontRightN: thrustN.motorFrontRight,
    thrustRearRightN: thrustN.motorRearRight,
    thrustRearLeftN: thrustN.motorRearLeft,
    flags: (sample.held ? SIM_TRUTH_FLAG_HELD : 0) | (sample.contact ? SIM_TRUTH_FLAG_CONTACT : 0),
  };
}

function checkEvents(events: readonly QuadEventAt[], ticks: number) {
  events.forEach(({ tick }, i) => {
    const previous = events[i - 1]?.tick ?? 0;
    if (!(Number.isInteger(tick) && tick >= previous && tick <= ticks)) {
      throw new Error(`events[${i}].tick must be a whole tick in [${previous}, ${ticks}], got ${tick}`);
    }
  });
}

function checkU32(value: number, what: string): number {
  if (!(Number.isInteger(value) && value >= 0 && value < 2 ** 32)) throw new Error(`${what} must be a whole number in [0, 2^32), got ${value}`);
  return value;
}

const hashOf = (value: unknown) => fnv1a32(new TextEncoder().encode(canonicalJson(value)));

// JSON with every object's keys sorted, as JSON.stringify writes each value otherwise.
function canonicalJson(value: unknown): string {
  if (Array.isArray(value)) return `[${value.map((v) => canonicalJson(v ?? null)).join(',')}]`;
  if (value !== null && typeof value === 'object') {
    const entries = Object.entries(value).filter(([, v]) => v !== undefined);
    entries.sort(([a], [b]) => (a < b ? -1 : 1));
    return `{${entries.map(([k, v]) => `${JSON.stringify(k)}:${canonicalJson(v)}`).join(',')}}`;
  }
  return JSON.stringify(value);
}
