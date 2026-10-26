import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import {
  CONTRACT_HASH,
  CONTRACT_MESSAGE_TABLE,
  CORE_PLATFORM_NATIVE,
  CORE_PLATFORM_STM32,
  CORE_PLATFORM_WASM,
  createFlightCore,
  decodeMessage,
  encodeMessage,
  fnv1a32,
  FRAME_CRC_SIZE,
  FRAME_HEADER_SIZE,
  FRAME_SCHEMA_CHUNK_MAX,
  FrameParser,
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
  MESSAGE_TYPE_LOG_START,
  MESSAGE_TYPE_MARKER,
  MESSAGE_TYPE_MISSION_LOAD,
  MESSAGE_TYPE_PARAMS,
  MESSAGE_TYPE_RESET,
  MESSAGE_TYPE_SCHEMA,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SIM_TRUTH,
  SIM_TRUTH_FLAG_HELD,
  type ControlTarget,
  type CorePlatform,
  type FlightCore,
  type FlightOutput,
  type LogStart,
  type MarkerKind,
  type Message,
  type TickInput,
  type Vec3,
} from '@dronelab/flight-wasm';
import { toBinaryAngle } from '@dronelab/physics';
import { hmc5883lMagParams, mpu6050ImuParams, ms5611BaroParams, neoM8GpsParams } from '@dronelab/sim-sensors';
import { DESCRIPTION_BYTES, emptyReport, HEADER_INTERVAL_US, readLog } from '@dronelab/telemetry';
import { describe, expect, it } from 'vitest';

import {
  coreTarget,
  createQuadRecording,
  createQuadSim,
  parseQuadRecording,
  quadAltitudeStep,
  quadAltitudeStepSchedule,
  quadCompassOutage,
  quadCompassOutageSchedule,
  quadFastLeg,
  quadGpsOutage,
  quadGpsOutageSchedule,
  quadHover,
  quadLongGpsOutage,
  quadLongGpsOutageSchedule,
  quadPositionHold,
  quadRollRecovery,
  quadRunToLog,
  quadScenarioHash,
  quadSquareMission,
  quadUncalibratedCompass,
  type QuadEvent,
  type QuadEventAt,
  type QuadLogInput,
  type QuadScenario,
  type QuadSim,
  type QuadTarget,
} from '../src/index';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));

const IDS = { coreId: 0x89abcdef, sourceId: 0x01234567, platform: CORE_PLATFORM_STM32 as CorePlatform };
const SIM_ID = 0x2468ace0;
const RECORDING_HASH = 0xfeedbeef;

type Call =
  | Extract<Message, { type: typeof MESSAGE_TYPE_PARAMS | typeof MESSAGE_TYPE_RESET | typeof MESSAGE_TYPE_MISSION_LOAD }>
  | ({ type: 'update'; target: ControlTarget; output: FlightOutput } & TickInput);

// An argument as the core saw it, in float32 and binary angles: the WASM test holds the core's
// layout to the protocol's codec.
const seen = <M extends Message>(message: M): M => decodeMessage(message.type, encodeMessage(message)) as M;

function spied(core: FlightCore) {
  const calls: Call[] = [];
  let updates = 0;
  const spy: FlightCore = {
    ...core,
    setParams(params) {
      calls.push(seen({ type: MESSAGE_TYPE_PARAMS, payload: params }));
      core.setParams(params);
    },
    reset() {
      calls.push({ type: MESSAGE_TYPE_RESET });
      core.reset();
    },
    loadMission(waypoints, current) {
      calls.push(seen({ type: MESSAGE_TYPE_MISSION_LOAD, payload: { current }, items: [...waypoints] }));
      return core.loadMission(waypoints, current);
    },
    update(sensors, target, dt) {
      const output = core.update(sensors, target, dt);
      const input = seen({ type: MESSAGE_TYPE_SENSOR_FRAME, payload: { tick: updates++, dtS: dt, sensors } }).payload;
      calls.push({ type: 'update', ...input, target: seen({ type: MESSAGE_TYPE_CONTROL_TARGET, payload: target }).payload, output });
      return output;
    },
  };
  return { core: spy, calls };
}

const tickAt = (tS: number) => Math.round(tS / quadSquareMission.controlDtS);
const timeUs = (tick: number) => Math.round(tick * quadSquareMission.controlDtS * 1e6);

const KICK_RAD_S: Vec3 = { x: 0.3, y: -0.2, z: 0.1 };
const kick: QuadEvent = { kind: 'kick', deltaBodyRateRadS: KICK_RAD_S };
const retune = (angleKp: number): QuadEvent => ({ kind: 'params', flight: { ...quadSquareMission.flight, angleKp } });
const gpsOutage = (outage: boolean): QuadEvent => ({ kind: 'gps', params: { ...neoM8GpsParams, outage } });
const magOutage = (outage: boolean): QuadEvent => ({ kind: 'mag', params: { ...hmc5883lMagParams, outage } });
const noisyImu: QuadEvent = { kind: 'imu', params: { ...mpu6050ImuParams, gyroSigmaRadS: 2 * mpu6050ImuParams.gyroSigmaRadS } };
const offsetBaro: QuadEvent = { kind: 'baro', params: { ...ms5611BaroParams, offsetPa: 30 } };
const [first, second, third] = quadSquareMission.mission!;
const shortcut = (current: number): QuadEvent => ({ kind: 'mission', waypoints: [first!, third!, second!], current });
const climb: QuadEvent = { kind: 'setpoint', target: { ...quadSquareMission.target, altitudeM: 8 } };

// The square mission retuned before its first update, kicked, given new params for each sensor,
// its mission edited and a setpoint, some of it scheduled and some applied live, two events in one
// tick, and stopped at 12 s with a mission edit applied for the tick it has not run.
const EDITED_SCHEDULE = (
  [
    [0, retune(1.2)],
    [3, kick],
    [3, noisyImu],
    [4, offsetBaro],
    [5, gpsOutage(true)],
    [6, gpsOutage(false)],
  ] as const
).map(([tS, event]): QuadEventAt => ({ tick: tickAt(tS), event }));
const EDITED_LIVE = [
  [7, magOutage(true)],
  [8, shortcut(1)],
  [9, climb],
  [10, kick],
  [10, retune(0.9)],
  [11, magOutage(false)],
] as const;

function editedRun(core: FlightCore): QuadSim {
  const sim = createQuadSim(quadSquareMission, core, EDITED_SCHEDULE);
  for (const [tS, event] of EDITED_LIVE) {
    while (sim.tick < tickAt(tS)) sim.step();
    sim.apply(event);
  }
  while (sim.tick < tickAt(12)) sim.step();
  sim.apply(shortcut(2));
  return sim;
}

interface SuiteRun {
  scenario: QuadScenario;
  run: (core: FlightCore) => QuadSim;
}

const finished =
  (scenario: QuadScenario, schedule: readonly QuadEventAt[] = []) =>
  (core: FlightCore) => {
    const sim = createQuadSim(scenario, core, schedule);
    while (!sim.done) sim.step();
    return sim;
  };

const EDITED: SuiteRun = { scenario: quadSquareMission, run: editedRun };
const HOVER: SuiteRun = { scenario: quadHover, run: finished(quadHover) };
const LONGEST: SuiteRun = { scenario: quadUncalibratedCompass, run: finished(quadUncalibratedCompass) };
const SUITE = new Map<string, SuiteRun>([
  ['hover', HOVER],
  ['roll recovery', { scenario: quadRollRecovery, run: finished(quadRollRecovery) }],
  ['position hold', { scenario: quadPositionHold, run: finished(quadPositionHold) }],
  ['altitude step', { scenario: quadAltitudeStep, run: finished(quadAltitudeStep, quadAltitudeStepSchedule) }],
  ['square mission', { scenario: quadSquareMission, run: finished(quadSquareMission) }],
  ['GPS outage', { scenario: quadGpsOutage, run: finished(quadGpsOutage, quadGpsOutageSchedule) }],
  ['compass outage', { scenario: quadCompassOutage, run: finished(quadCompassOutage, quadCompassOutageSchedule) }],
  ['long GPS outage', { scenario: quadLongGpsOutage, run: finished(quadLongGpsOutage, quadLongGpsOutageSchedule) }],
  ['uncalibrated compass', LONGEST],
  ['fast leg', { scenario: quadFastLeg, run: finished(quadFastLeg) }],
  ['square mission, edited live and stopped', EDITED],
]);

const runs = new Map<SuiteRun, Promise<{ sim: QuadSim; calls: Call[] }>>();
// Each run once, on a fresh core behind the spy.
function spiedRun(entry: SuiteRun) {
  let run = runs.get(entry);
  if (!run) {
    run = createFlightCore(wasm).then((core) => {
      const spy = spied(core);
      return { sim: entry.run(spy.core), calls: spy.calls };
    });
    runs.set(entry, run);
  }
  return run;
}

async function liveLog(entry: SuiteRun, ids: Partial<QuadLogInput> = {}) {
  const { sim } = await spiedRun(entry);
  return quadRunToLog({ scenario: entry.scenario, events: sim.events, samples: sim.samples, ...IDS, simId: SIM_ID, ...ids } as QuadLogInput);
}

async function recordedLog(entry: SuiteRun, recordingHash = RECORDING_HASH) {
  const { sim } = await spiedRun(entry);
  return quadRunToLog({ scenario: entry.scenario, events: sim.events, samples: sim.samples, fromRecording: true, version: 2, recordingHash });
}

interface DecodedFrame {
  sequence: number;
  timestampUs: number;
  message: Message;
}

function decodeLog(bytes: Uint8Array): DecodedFrame[] {
  const parser = new FrameParser();
  parser.push(bytes);
  parser.finish();
  const frames: DecodedFrame[] = [];
  for (let result = parser.next(); result; result = parser.next()) {
    if (result.kind !== 'frame') throw new Error(`the log is damaged: ${result.kind}`);
    const { type, sequence, timestampUs, payload } = result.frame;
    frames.push({ sequence, timestampUs, message: decodeMessage(type, payload) });
  }
  return frames;
}

// An update takes the target last written before it.
function loggedCalls(bytes: Uint8Array): Call[] {
  const calls: Call[] = [];
  let target: ControlTarget | undefined;
  let input: TickInput | undefined;
  for (const { message } of decodeLog(bytes)) {
    switch (message.type) {
      case MESSAGE_TYPE_PARAMS:
      case MESSAGE_TYPE_RESET:
      case MESSAGE_TYPE_MISSION_LOAD:
        calls.push(message);
        break;
      case MESSAGE_TYPE_CONTROL_TARGET:
        target = message.payload;
        break;
      case MESSAGE_TYPE_SENSOR_FRAME:
        input = message.payload;
        break;
      case MESSAGE_TYPE_FLIGHT_OUTPUT:
        if (!input || !target || message.payload.tick !== input.tick) throw new Error(`output ${message.payload.tick} has no input or target before it`);
        calls.push({ type: 'update', ...input, target, output: message.payload.output });
    }
  }
  return calls;
}

// Under Object.is, which tells -0 from 0.
function eachDifference(a: unknown, b: unknown, found: (path: string, a: unknown, b: unknown) => void, path = '') {
  if (typeof a === 'object' && a !== null && typeof b === 'object' && b !== null) {
    const [x, y] = [a as Record<string, unknown>, b as Record<string, unknown>];
    for (const key of new Set([...Object.keys(x), ...Object.keys(y)])) eachDifference(x[key], y[key], found, `${path}.${key}`);
  } else if (!Object.is(a, b)) found(path, a, b);
}

function differences(a: unknown, b: unknown): string[] {
  const paths: string[] = [];
  eachDifference(a, b, (path, x, y) => {
    if (paths.length < 10) paths.push(`${path}: ${String(x)} vs ${String(y)}`);
  });
  return paths;
}

function read(bytes: Uint8Array) {
  const result = readLog(bytes);
  if (!result.ok) throw new Error(result.reason);
  return result;
}

const startOf = (bytes: Uint8Array): LogStart => read(bytes).model.start;

function concat(a: Uint8Array, b: Uint8Array) {
  const bytes = new Uint8Array(a.length + b.length);
  bytes.set(a);
  bytes.set(b, a.length);
  return bytes;
}

const f32 = ({ x, y, z }: Vec3): Vec3 => ({ x: Math.fround(x), y: Math.fround(y), z: Math.fround(z) });

const releaseOf = (sim: QuadSim) => sim.samples.findIndex((sample) => !sample.held);

describe('the log is the core trace', () => {
  it('the suite makes mission edits, param changes mid-run, outages and kicks', async () => {
    const all = await Promise.all([...SUITE.values()].map(spiedRun));
    const midRun = all.flatMap(({ sim }) => sim.events.filter(({ tick }) => tick > 0).map(({ event }) => event.kind));
    expect(new Set(midRun)).toEqual(new Set(['baro', 'gps', 'imu', 'kick', 'mag', 'mission', 'params', 'setpoint']));
    const outages = all.flatMap(({ sim }) => sim.events.flatMap(({ event }) => ((event.kind === 'gps' || event.kind === 'mag') && event.params.outage ? [event.kind] : [])));
    expect(new Set(outages)).toEqual(new Set(['gps', 'mag']));
    const { calls, sim } = await spiedRun(EDITED);
    const updated = calls.findIndex(({ type }) => type === 'update');
    const types = (list: Call[]) => list.map(({ type }) => type).filter((type) => type !== 'update');
    expect(types(calls.slice(0, updated))).toEqual([MESSAGE_TYPE_PARAMS, MESSAGE_TYPE_RESET, MESSAGE_TYPE_MISSION_LOAD, MESSAGE_TYPE_PARAMS]);
    expect(types(calls.slice(updated))).toEqual([MESSAGE_TYPE_MISSION_LOAD, MESSAGE_TYPE_PARAMS, MESSAGE_TYPE_MISSION_LOAD]);
    expect(calls.at(-1)!.type).toBe(MESSAGE_TYPE_MISSION_LOAD);
    expect(sim.events.at(-1)!.tick).toBe(sim.samples.length);
  });

  for (const [name, entry] of SUITE) {
    it(`${name}: holds each call the sim made, in order, every value exact`, async () => {
      const { calls } = await spiedRun(entry);
      const bytes = await liveLog(entry);
      const logged = loggedCalls(bytes);
      expect(logged.length).toBe(calls.length);
      expect(differences(logged, calls)).toEqual([]);
      const { report } = read(bytes);
      expect(report).toEqual({ ...emptyReport(), frames: report.frames, headers: report.headers });
    });
  }

  it('times the start calls at 0 and the frames of a tick at the tick, a call after the last tick at the next', async () => {
    const { sim } = await spiedRun(EDITED);
    const frames = decodeLog(await liveLog(EDITED));
    let upcoming = sim.samples.length;
    for (const { timestampUs, message } of [...frames].reverse()) {
      if (message.type === MESSAGE_TYPE_LOG_START || message.type === MESSAGE_TYPE_SCHEMA) continue;
      if (message.type === MESSAGE_TYPE_SENSOR_FRAME) upcoming = message.payload.tick;
      const tick = 'payload' in message && 'tick' in message.payload ? message.payload.tick : upcoming;
      expect(timestampUs).toBe(timeUs(tick));
    }
    expect(upcoming).toBe(0);
    expect(frames.find(({ message }) => message.type === MESSAGE_TYPE_SENSOR_FRAME && message.payload.tick === 9)!.timestampUs).toBe(18_000);
    expect(frames.filter(({ message }) => message.type === MESSAGE_TYPE_MISSION_LOAD).at(-1)!.timestampUs).toBe(12_000_000);
  });

  it('holds each tick truth in float32, flagged while held', async () => {
    const { sim } = await spiedRun(EDITED);
    const truths = decodeLog(await liveLog(EDITED)).flatMap(({ message }) => (message.type === MESSAGE_TYPE_SIM_TRUTH ? [message.payload] : []));
    const expected = sim.samples.map((s, tick) => ({
      tick,
      positionM: f32(s.positionM),
      velocityMS: f32(s.velocityMS),
      attitude: { w: Math.fround(s.attitude.w), ...f32(s.attitude) },
      bodyRateRadS: f32(s.bodyRateRadS),
      thrustFrontLeftN: Math.fround(s.thrustN.motorFrontLeft),
      thrustFrontRightN: Math.fround(s.thrustN.motorFrontRight),
      thrustRearRightN: Math.fround(s.thrustN.motorRearRight),
      thrustRearLeftN: Math.fround(s.thrustN.motorRearLeft),
      flags: s.held ? SIM_TRUTH_FLAG_HELD : 0,
    }));
    expect(truths.length).toBe(sim.samples.length);
    expect(differences(truths, expected)).toEqual([]);
    expect(new Set(truths.map(({ flags }) => flags))).toEqual(new Set([0, SIM_TRUTH_FLAG_HELD]));
  });
});

describe('targets', () => {
  it('a target is written when a change reaches the core: one smaller than a float32 or a binary angle step is none', async () => {
    const sim = createQuadSim(quadHover, await createFlightCore(wasm));
    const base = quadHover.target;
    const steps: [number, Partial<QuadTarget>][] = [
      [5, { altitudeM: 8 }],
      [10, { altitudeM: 8 + 1e-15 }],
      [15, { altitudeM: 8 + 1e-15, latitudeRad: base.latitudeRad + 1e-12 }],
      [20, { altitudeM: 9 }],
    ];
    for (const [tick, change] of steps) {
      while (sim.tick < tick) sim.step();
      sim.apply({ kind: 'setpoint', target: { ...base, ...change } });
    }
    while (sim.tick < 25) sim.step();
    expect(sim.samples[10]!.target.altitudeM).not.toBe(sim.samples[5]!.target.altitudeM);
    const { model } = read(quadRunToLog({ scenario: quadHover, events: sim.events, samples: sim.samples, ...IDS, simId: SIM_ID }));
    expect(model.targets.map(({ tick, value }) => [tick, value.altitudeM])).toEqual([
      [0, Math.fround(base.altitudeM)],
      [5, 8],
      [20, 9],
    ]);
  });
});

describe('determinism', () => {
  it('two runs of one scenario give byte-identical logs', async () => {
    const logs = await Promise.all(
      [0, 1].map(async () => {
        const sim = editedRun(await createFlightCore(wasm));
        return quadRunToLog({ scenario: quadSquareMission, events: sim.events, samples: sim.samples, ...IDS, simId: SIM_ID });
      }),
    );
    expect(logs[0]!.length).toBeGreaterThan(0);
    expect(Buffer.from(logs[0]!).equals(Buffer.from(logs[1]!))).toBe(true);
  });
});

describe('plumbing', () => {
  it('every id the caller hands in lands in LogStart, beside the scenario', async () => {
    const { origin } = quadSquareMission;
    const start = startOf(await liveLog(EDITED));
    expect(start).toEqual({
      formatVersion: LOG_FORMAT_VERSION,
      contractHash: CONTRACT_HASH,
      coreId: IDS.coreId,
      sourceId: IDS.sourceId,
      sessionId: start.sessionId,
      platform: CORE_PLATFORM_STM32,
      source: LOG_SOURCE_SIM,
      scenarioHash: quadScenarioHash(quadSquareMission),
      controlDtS: Math.fround(quadSquareMission.controlDtS),
      originLatitudeBam: toBinaryAngle(origin!.latitudeRad),
      originLongitudeBam: toBinaryAngle(origin!.longitudeRad),
      originAltitudeM: Math.fround(origin!.altitudeM),
      flags: LOG_FLAG_ORIGIN,
    });
    const other = startOf(await liveLog(EDITED, { coreId: 7, sourceId: 2 ** 32 - 1, platform: CORE_PLATFORM_NATIVE }));
    expect([other.coreId, other.sourceId, other.platform]).toEqual([7, 2 ** 32 - 1, CORE_PLATFORM_NATIVE]);
    const session = async (simId: number) => startOf(await liveLog(EDITED, { simId })).sessionId;
    expect(await session(SIM_ID)).toBe(start.sessionId);
    expect(await session(SIM_ID + 1)).not.toBe(start.sessionId);
  });

  it('a recording sets the zero-sign flag, its hash is the session id, and its core is unknown on WASM', async () => {
    const live = startOf(await liveLog(EDITED));
    expect(live.flags & LOG_FLAG_ZERO_SIGNS_LOST).toBe(0);
    expect(startOf(await recordedLog(EDITED))).toEqual({
      ...live,
      coreId: 0,
      sourceId: 0,
      platform: CORE_PLATFORM_WASM,
      sessionId: RECORDING_HASH,
      flags: LOG_FLAG_ORIGIN | LOG_FLAG_ZERO_SIGNS_LOST,
    });
    expect(startOf(await recordedLog(EDITED, 0)).sessionId).toBe(0);
  });

  it('a recording takes no core identity: a caller that slips one in still gets an unknown core', async () => {
    const { sim } = await spiedRun(HOVER);
    const smuggled = { scenario: quadHover, events: sim.events, samples: sim.samples, fromRecording: true, version: 2, recordingHash: 1, ...IDS } as const;
    // @ts-expect-error A recording never held the identity of the core that made it.
    const start = startOf(quadRunToLog(smuggled));
    expect([start.coreId, start.sourceId, start.platform]).toEqual([0, 0, CORE_PLATFORM_WASM]);
  });

  it('a scenario without an origin has none in LogStart', async () => {
    const start = startOf(await liveLog(HOVER));
    expect([start.flags, start.originLatitudeBam, start.originLongitudeBam, start.originAltitudeM]).toEqual([0, 0, 0, 0]);
    expect(start.scenarioHash).toBe(quadScenarioHash(quadHover));
    expect(startOf(await recordedLog(HOVER)).flags).toBe(LOG_FLAG_ZERO_SIGNS_LOST);
  });

  it('scenarioHash is FNV-1a 32 of the canonical JSON: keys sorted, as JSON.stringify writes each value', () => {
    const scenario = { b: [{ d: 2, c: undefined }, undefined, -0], a: { f: 'x', e: null } } as unknown as QuadScenario;
    expect(quadScenarioHash(scenario)).toBe(fnv1a32(new TextEncoder().encode('{"a":{"e":null,"f":"x"},"b":[{"d":2},null,0]}')));
    const reversed = Object.fromEntries(Object.entries(quadHover).reverse()) as unknown as QuadScenario;
    expect(quadScenarioHash(reversed)).toBe(quadScenarioHash(quadHover));
    expect(quadScenarioHash({ ...quadHover, target: { ...quadHover.target, throttle: 0.4 } })).not.toBe(quadScenarioHash(quadHover));
  });
});

describe('sessions', () => {
  it('other events, another core id or another sim id give another session id', async () => {
    const { sim } = await spiedRun(EDITED);
    const session = async (ids: Partial<QuadLogInput>) => startOf(await liveLog(EDITED, ids)).sessionId;
    const base = await session({});
    expect(await session({})).toBe(base);
    expect(await session({ events: sim.events.slice(0, -1) })).not.toBe(base);
    expect(await session({ events: sim.events.map((at, i) => (i === 0 ? { ...at, tick: 1 } : at)) })).not.toBe(base);
    expect(await session({ coreId: IDS.coreId + 1 })).not.toBe(base);
    expect(await session({ simId: SIM_ID + 1 })).not.toBe(base);
    expect(await session({ scenario: { ...quadSquareMission, durationS: 46 } })).not.toBe(base);
    expect(await session({ sourceId: IDS.sourceId + 1, platform: CORE_PLATFORM_WASM })).toBe(base);
  });

  it('two converted recordings of one scenario and its events whose hashes differ get different ones', async () => {
    const [a, b] = [startOf(await recordedLog(EDITED, 1)), startOf(await recordedLog(EDITED, 2))];
    expect(a.sessionId).not.toBe(b.sessionId);
    expect({ ...a, sessionId: 0 }).toEqual({ ...b, sessionId: 0 });
  });

  it('two logs of one run with different sim ids, concatenated, read as two segments', async () => {
    const [a, b] = [await liveLog(HOVER, { simId: 1 }), await liveLog(HOVER, { simId: 2 })];
    const two = read(concat(a, b));
    expect(two.report.restarts).toBe(1);
    expect(two.model.bytes.length).toBe(a.length);
    expect(read(concat(a, a)).report.restarts).toBe(0);
  });
});

describe('from JSON', () => {
  it('the run, recorded as JSON and converted, differs only in the zero-sign flag, the session id, the unknown core and zeros that lost their sign', async () => {
    const { sim } = await spiedRun(EDITED);
    const live = decodeLog(await liveLog(EDITED, { platform: CORE_PLATFORM_WASM }));
    const json = JSON.stringify(createQuadRecording(quadSquareMission, { events: sim.events, samples: sim.samples }));
    const recording = parseQuadRecording(JSON.parse(json));
    const converted = decodeLog(quadRunToLog({ ...recording, fromRecording: true, recordingHash: RECORDING_HASH }));
    expect(converted.length).toBe(live.length);
    const named = new Set<string>();
    let lostSigns = 0;
    live.forEach((frame, i) =>
      eachDifference(frame, converted[i], (path, a, b) => {
        if (frame.message.type === MESSAGE_TYPE_LOG_START) named.add(`LOG_START${path}`);
        else if (Object.is(a, -0) && Object.is(b, 0)) lostSigns++;
        else named.add(`type ${frame.message.type}${path}: ${String(a)} vs ${String(b)}`);
      }),
    );
    expect([...named].sort()).toEqual([
      'LOG_START.message.payload.coreId',
      'LOG_START.message.payload.flags',
      'LOG_START.message.payload.sessionId',
      'LOG_START.message.payload.sourceId',
    ]);
    expect(lostSigns).toBeGreaterThan(0);
    const starts = [live, converted].map((frames) => frames[0]!.message as Extract<Message, { type: typeof MESSAGE_TYPE_LOG_START }>);
    expect(starts[1]!.payload.flags).toBe(starts[0]!.payload.flags | LOG_FLAG_ZERO_SIGNS_LOST);
    expect(starts[1]!.payload.sessionId).toBe(RECORDING_HASH);
    expect([starts[1]!.payload.coreId, starts[1]!.payload.sourceId]).toEqual([0, 0]);
  });
});

describe('markers', () => {
  const marker = (tick: number, kind: MarkerKind, deltaBodyRateRadS: Vec3 = { x: 0, y: 0, z: 0 }) => ({ tick, timeUs: timeUs(tick), kind, deltaBodyRateRadS });

  it('the release, the kicks and the sensor param changes are markers at their ticks', async () => {
    const { sim } = await spiedRun(EDITED);
    const { model } = read(await liveLog(EDITED));
    expect(releaseOf(sim)).toBeGreaterThan(0);
    expect(releaseOf(sim)).toBeLessThan(tickAt(3));
    expect(model.markers).toEqual([
      marker(releaseOf(sim), MARKER_KIND_RELEASE),
      marker(tickAt(3), MARKER_KIND_KICK, f32(KICK_RAD_S)),
      marker(tickAt(3), MARKER_KIND_IMU),
      marker(tickAt(4), MARKER_KIND_BARO),
      marker(tickAt(5), MARKER_KIND_GPS),
      marker(tickAt(6), MARKER_KIND_GPS),
      marker(tickAt(7), MARKER_KIND_MAG),
      marker(tickAt(10), MARKER_KIND_KICK, f32(KICK_RAD_S)),
      marker(tickAt(11), MARKER_KIND_MAG),
    ]);
    expect(decodeLog(await liveLog(EDITED)).filter(({ message }) => message.type === MESSAGE_TYPE_MARKER).length).toBe(model.markers.length);
  });

  it('a kick while held is no marker: the sim drops it', async () => {
    const sim = createQuadSim(quadHover, await createFlightCore(wasm), [{ tick: 1, event: kick }]);
    while (sim.held) sim.step();
    const released = sim.tick;
    sim.apply(kick);
    while (sim.tick < released + 5) sim.step();
    expect(sim.samples[2]!.bodyRateRadS).toEqual({ x: 0, y: 0, z: 0 });
    expect(sim.samples[released + 1]!.bodyRateRadS.x).toBeGreaterThan(0.5 * KICK_RAD_S.x);
    const { model } = read(quadRunToLog({ scenario: quadHover, events: sim.events, samples: sim.samples, ...IDS, simId: SIM_ID }));
    expect(model.markers.map(({ tick, kind }) => [tick, kind])).toEqual([
      [released, MARKER_KIND_KICK],
      [released, MARKER_KIND_RELEASE],
    ]);
  });

  it('marks a kick from the release on, and one pending after it', async () => {
    const { sim } = await spiedRun(HOVER);
    const release = releaseOf(sim);
    const samples = sim.samples.slice(0, release + 2);
    const kicks = [0, 4, release - 1, release, release + 1, release + 2].map((tick) => ({ tick, event: kick }));
    const { model } = read(quadRunToLog({ scenario: quadHover, events: kicks, samples, ...IDS, simId: SIM_ID }));
    expect(model.markers.map(({ tick, kind }) => [tick, kind])).toEqual([
      [release, MARKER_KIND_KICK],
      [release, MARKER_KIND_RELEASE],
      [release + 1, MARKER_KIND_KICK],
      [release + 2, MARKER_KIND_KICK],
    ]);
    const held = quadRunToLog({ scenario: quadHover, events: kicks.slice(0, 3), samples: samples.slice(0, release), ...IDS, simId: SIM_ID });
    expect(read(held).model.markers).toEqual([]);
  });

  it('a run still held has no release', async () => {
    const { sim } = await spiedRun(HOVER);
    const held = quadRunToLog({ scenario: quadHover, events: [], samples: sim.samples.slice(0, releaseOf(sim)), ...IDS, simId: SIM_ID });
    expect(read(held).model.markers).toEqual([]);
    expect(read(await liveLog(HOVER)).model.markers).toEqual([marker(releaseOf(sim), MARKER_KIND_RELEASE)]);
  });
});

describe('recordings', () => {
  it('a version 1 recording is refused with a message', async () => {
    const recording = parseQuadRecording(JSON.parse(await readFile(new URL('./quad-run-v1.json', import.meta.url), 'utf8')));
    expect(recording.version).toBe(1);
    expect(() => quadRunToLog({ ...recording, fromRecording: true, recordingHash: 1 })).toThrow(
      'a version 1 recording cannot become a log: it lacks the navigation fields',
    );
  });
});

describe('input', () => {
  it('refuses an id that is not a u32', async () => {
    const { sim } = await spiedRun(HOVER);
    const input = { scenario: quadHover, events: sim.events, samples: sim.samples, ...IDS, simId: SIM_ID };
    for (const bad of [-1, 2 ** 32, 0.5, Number.NaN]) {
      expect(() => quadRunToLog({ ...input, coreId: bad })).toThrow(`coreId must be a whole number in [0, 2^32), got ${bad}`);
      expect(() => quadRunToLog({ ...input, sourceId: bad })).toThrow('sourceId must be');
      expect(() => quadRunToLog({ ...input, simId: bad })).toThrow('simId must be');
      expect(() => quadRunToLog({ scenario: quadHover, events: sim.events, samples: sim.samples, fromRecording: true, version: 2, recordingHash: bad })).toThrow('recordingHash must be');
    }
    expect(startOf(quadRunToLog({ ...input, coreId: 2 ** 32 - 1, sourceId: 0, simId: 0 })).coreId).toBe(2 ** 32 - 1);
  });

  it('refuses events out of order, between ticks or past the next tick', async () => {
    const { sim } = await spiedRun(HOVER);
    const input = { scenario: quadHover, samples: sim.samples, ...IDS, simId: SIM_ID };
    const n = sim.samples.length;
    const at = (...ticks: number[]) => ticks.map((tick) => ({ tick, event: kick }));
    expect(() => quadRunToLog({ ...input, events: at(5, 4) })).toThrow(`events[1].tick must be a whole tick in [5, ${n}], got 4`);
    expect(() => quadRunToLog({ ...input, events: at(-1) })).toThrow('events[0].tick must be');
    expect(() => quadRunToLog({ ...input, events: at(2.5) })).toThrow('events[0].tick must be');
    expect(() => quadRunToLog({ ...input, events: at(n + 1) })).toThrow('events[0].tick must be');
    expect(read(quadRunToLog({ ...input, events: at(0, 4, 4, n) })).report.frames).toBeGreaterThan(0);
  });
});

describe('size', () => {
  it('the longest scenario log has the computed size', async () => {
    const longest = [...SUITE.values()].reduce((a, b) => (b.scenario.durationS > a.scenario.durationS ? b : a));
    expect(longest).toBe(LONGEST);
    const { sim } = await spiedRun(LONGEST);
    const bytes = await liveLog(LONGEST);
    const frame = (type: number, items = 0) => {
      const row = CONTRACT_MESSAGE_TABLE.get(type)!;
      return FRAME_HEADER_SIZE + row.size + items * row.itemSize + FRAME_CRC_SIZE;
    };
    const chunks = Math.ceil(DESCRIPTION_BYTES.length / FRAME_SCHEMA_CHUNK_MAX);
    const header = frame(MESSAGE_TYPE_LOG_START) + chunks * frame(MESSAGE_TYPE_SCHEMA) + DESCRIPTION_BYTES.length;
    const ticks = sim.samples.length;
    // The first, one at each 10 s mark the frames reach, and the last.
    const headers = 2 + Math.floor(timeUs(ticks - 1) / HEADER_INTERVAL_US);
    const encoded = sim.samples.map((s) => encodeMessage({ type: MESSAGE_TYPE_CONTROL_TARGET, payload: coreTarget(s.target) }).join());
    const targets = encoded.filter((bytes, i) => i === 0 || bytes !== encoded[i - 1]).length;
    const starts = frame(MESSAGE_TYPE_PARAMS) + frame(MESSAGE_TYPE_RESET) + frame(MESSAGE_TYPE_MISSION_LOAD, LONGEST.scenario.mission?.length ?? 0);
    expect([ticks, headers, targets]).toEqual([90_001, 20, 1]);
    expect(frame(MESSAGE_TYPE_SENSOR_FRAME) + frame(MESSAGE_TYPE_FLIGHT_OUTPUT) + frame(MESSAGE_TYPE_SIM_TRUTH)).toBe(390);
    expect(frame(MESSAGE_TYPE_CONTROL_TARGET)).toBe(58);
    expect(bytes.length).toBe(headers * header + starts + ticks * 390 + targets * 58 + frame(MESSAGE_TYPE_MARKER));
  });
});
