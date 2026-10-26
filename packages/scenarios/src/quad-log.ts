import {
  CONTRACT_HASH,
  encodeMessage,
  fnv1a32,
  LOG_FLAG_ORIGIN,
  LOG_FLAG_ZERO_SIGNS_LOST,
  LOG_FORMAT_VERSION,
  LOG_SOURCE_SIM,
  MARKER_KIND_BARO,
  MARKER_KIND_GPS,
  MARKER_KIND_IMU,
  MARKER_KIND_KICK,
  MARKER_KIND_MAG,
  MARKER_KIND_RELEASE,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_MARKER,
  MESSAGE_TYPE_MISSION_LOAD,
  MESSAGE_TYPE_PARAMS,
  MESSAGE_TYPE_RESET,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SIM_TRUTH,
  SIM_TRUTH_FLAG_HELD,
  type CorePlatform,
  type FlightOutput,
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

// A run as the sim made it, or as a recording holds it. The ids are the caller's: the headless
// packages hash nothing, so the page computes the sim id and the recording's hash.
export type QuadLogInput = {
  scenario: QuadScenario;
  // Applied before the update of their tick; one at samples.length is a running sim's next tick.
  events: readonly QuadEventAt[];
  samples: readonly QuadSample[];
  coreId: number;
  sourceId: number;
  platform: CorePlatform;
} & (
  | {
      fromRecording?: false;
      // First 32 bits of the SHA-256 of the physics, sim-sensors and scenarios sources.
      simId: number;
    }
  | {
      fromRecording: true;
      version: QuadRecordingVersion;
      // First 32 bits of the SHA-256 of the recording's JSON file.
      recordingHash: number;
    }
);

const SENSOR_MARKERS = { imu: MARKER_KIND_IMU, gps: MARKER_KIND_GPS, baro: MARKER_KIND_BARO, mag: MARKER_KIND_MAG } as const;

const ZERO: Vec3 = Object.freeze({ x: 0, y: 0, z: 0 });

// The calls the core got, in the order it got them, with each tick's inputs, outputs and truth.
// Every value went into the core as a float32 or a binary angle, or came back as one, so the log's
// encoding gives back its exact bits.
export function quadRunToLog(input: QuadLogInput): Uint8Array {
  const { scenario, events, samples } = input;
  if (input.fromRecording && input.version !== 2) {
    throw new Error(`a version ${input.version} recording cannot become a log: it lacks the navigation fields`);
  }
  checkU32(input.coreId, 'coreId');
  checkU32(input.sourceId, 'sourceId');
  const sessionId = input.fromRecording
    ? checkU32(input.recordingHash, 'recordingHash')
    : hashOf({ scenario, events, coreId: input.coreId, simId: checkU32(input.simId, 'simId') });
  checkEvents(events, samples.length);

  const writer = new LogWriter(logStart(input, sessionId));
  const write = (message: Message, tick: number) => writer.append(message, Math.round(tick * scenario.controlDtS * 1e6));
  write({ type: MESSAGE_TYPE_PARAMS, payload: scenario.flight }, 0);
  write({ type: MESSAGE_TYPE_RESET }, 0);
  write(missionLoad(scenario.mission ?? [], 0), 0);

  let next = 0;
  const writeEvents = (tick: number) => {
    for (; events[next]?.tick === tick; next++) {
      const message = eventMessage(events[next]!.event, tick);
      if (message) write(message, tick);
    }
  };
  const release = samples.findIndex((sample) => !sample.held);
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
    write({ type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload: { tick, output: flightOutput(sample) } }, tick);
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

function logStart(input: QuadLogInput, sessionId: number): LogStart {
  const { origin } = input.scenario;
  let flags = origin ? LOG_FLAG_ORIGIN : 0;
  if (input.fromRecording) flags |= LOG_FLAG_ZERO_SIGNS_LOST;
  return {
    formatVersion: LOG_FORMAT_VERSION,
    contractHash: CONTRACT_HASH,
    coreId: input.coreId,
    sourceId: input.sourceId,
    sessionId,
    platform: input.platform,
    source: LOG_SOURCE_SIM,
    scenarioHash: quadScenarioHash(input.scenario),
    controlDtS: input.scenario.controlDtS,
    originLatitudeBam: origin ? toBinaryAngle(origin.latitudeRad) : 0,
    originLongitudeBam: origin ? toBinaryAngle(origin.longitudeRad) : 0,
    originAltitudeM: origin?.altitudeM ?? 0,
    flags,
  };
}

function eventMessage(event: QuadEvent, tick: number): Message | undefined {
  switch (event.kind) {
    case 'params':
      return { type: MESSAGE_TYPE_PARAMS, payload: event.flight };
    case 'mission':
      return missionLoad(event.waypoints, event.current);
    case 'kick':
      return { type: MESSAGE_TYPE_MARKER, payload: { tick, kind: MARKER_KIND_KICK, deltaBodyRateRadS: event.deltaBodyRateRadS } };
    // The core gets the setpoint with the tick's update.
    case 'setpoint':
      return undefined;
    default:
      return { type: MESSAGE_TYPE_MARKER, payload: { tick, kind: SENSOR_MARKERS[event.kind], deltaBodyRateRadS: ZERO } };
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
    flags: sample.held ? SIM_TRUTH_FLAG_HELD : 0,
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
