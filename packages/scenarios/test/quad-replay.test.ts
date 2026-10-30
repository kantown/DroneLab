import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import {
  createFlightCore,
  decodeMessage,
  encodeFrame,
  encodeMessage,
  FRAME_HEADER_SIZE,
  FrameParser,
  LOG_FLAG_ZERO_SIGNS_LOST,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_LOG_START,
  type CorePlatform,
  type FlightParams,
  type LogStart,
} from '@dronelab/flight-wasm';
import { leaves, OWN_DESCRIPTION, readLog, replayOpenLoop, type LogModel, type ReplayCore, type ReplayOptions, type ReplayResult } from '@dronelab/telemetry';
import { describe, expect, it } from 'vitest';

import { createQuadRecording, parseQuadRecording, quadRunToLog, type QuadRecording } from '../src/index';
import { EDITED, HOVER, SUITE, type SuiteRun } from './quad-suite';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));

const SIM_ID = 0x2468ace0;
const RECORDING_HASH = 0xfeedbeef;
// The first update after the estimator's alignment window, the first a rate gain can change.
const FIRST_ALIGNED = 249;

// The scenarios the page offers, as apps/web/src/builtIn.ts lists them.
const BUILT_IN = [
  'roll recovery',
  'position hold',
  'altitude step',
  'square mission',
  'GPS outage',
  'compass outage',
  'long GPS outage',
  'uncalibrated compass',
  'fast leg',
  'wind',
  'gust',
  'takeoff and landing',
  'motor failure',
  'IMU freeze',
  'gyro bias',
];

function read(bytes: Uint8Array): LogModel {
  const result = readLog(bytes);
  if (!result.ok) throw new Error(result.reason);
  return result.model;
}

const replay = async (bytes: Uint8Array, options?: ReplayOptions): Promise<ReplayResult> => replayOpenLoop(read(bytes), await createFlightCore(wasm), options).run();

// What a recording file gives back. Taken value by value: JSON round-trips each sample on its own
// as it does within the whole file, and the longest run as one string is hundreds of MB.
function throughJson(recording: QuadRecording): unknown {
  return { ...JSON.parse(JSON.stringify({ ...recording, samples: [] })), samples: recording.samples.map((sample) => JSON.parse(JSON.stringify(sample))) };
}

interface Logs {
  ticks: number;
  live: Uint8Array;
  recorded: Uint8Array;
}

const logs = new Map<SuiteRun, Promise<Logs>>();
// Each run once, kept only as its logs: the longest run's samples alone take hundreds of MB.
function logsOf(entry: SuiteRun): Promise<Logs> {
  let found = logs.get(entry);
  if (!found) {
    found = createFlightCore(wasm).then((core) => {
      const sim = entry.run(core);
      const run = { events: sim.events, samples: sim.samples };
      const live = quadRunToLog({ scenario: entry.scenario, ...run, coreId: core.coreId, sourceId: core.sourceId, platform: core.platform as CorePlatform, simId: SIM_ID });
      const recording = parseQuadRecording(throughJson(createQuadRecording(entry.scenario, run)));
      const recorded = quadRunToLog({ ...recording, fromRecording: true, recordingHash: RECORDING_HASH });
      return { ticks: sim.samples.length, live, recorded };
    });
    logs.set(entry, found);
  }
  return found;
}

const suiteRun = (name: string) => {
  const entry = SUITE.get(name);
  if (!entry) throw new Error(`the suite has no run ${name}`);
  return entry;
};

// The log with every LOG_START's flags changed, each frame encoded again with its own sequence and
// time.
function withFlags(bytes: Uint8Array, change: (flags: number) => number): Uint8Array {
  const parser = new FrameParser();
  parser.push(bytes);
  parser.finish();
  const frames: Uint8Array[] = [];
  for (let result = parser.next(); result; result = parser.next()) {
    if (result.kind !== 'frame') throw new Error('a written log parses to frames only');
    const { type, sequence, timestampUs } = result.frame;
    let { payload } = result.frame;
    if (type === MESSAGE_TYPE_LOG_START) {
      const start = (decodeMessage(type, payload) as { payload: LogStart }).payload;
      payload = encodeMessage({ type, payload: { ...start, flags: change(start.flags) } });
    }
    frames.push(encodeFrame(type, sequence, timestampUs, payload));
  }
  const out = new Uint8Array(frames.reduce((n, frame) => n + frame.length, 0));
  let at = 0;
  for (const frame of frames) {
    out.set(frame, at);
    at += frame.length;
  }
  return out;
}

const OUTPUT_F32 = leaves(OWN_DESCRIPTION, 'TickOutput').filter((leaf) => leaf.kind === 'f32');

// The first recorded output field holding -0, in tick then field order.
function firstNegativeZero(model: LogModel): { tick: number; path: string } | undefined {
  const view = new DataView(model.bytes.buffer, model.bytes.byteOffset, model.bytes.byteLength);
  for (let i = 0; i < model.frameCount; i++) {
    const frame = model.frame(i);
    if (frame.type !== MESSAGE_TYPE_FLIGHT_OUTPUT || frame.status !== 'accepted') continue;
    const at = frame.offset + FRAME_HEADER_SIZE;
    const leaf = OUTPUT_F32.find(({ offset }) => Object.is(view.getFloat32(at + offset, true), -0));
    if (leaf) return { tick: frame.tick!, path: leaf.path };
  }
  return undefined;
}

describe('open-loop replay of a sim run', () => {
  it('covers every built-in scenario the page offers, and the hover and edited runs besides', () => {
    expect([...SUITE.keys()].sort()).toEqual([...BUILT_IN, 'hover', 'square mission, edited live and stopped'].sort());
  });

  it.each([...SUITE.keys()])('%s: the live log replays through the same build as an exact match', async (name) => {
    const { ticks, live } = await logsOf(suiteRun(name));
    const result = await replay(live);
    expect(result.verdict).toEqual({ kind: 'match', ticks });
    expect(result.expectation).toBe('same core');
  });

  it.each([...SUITE.keys()])('%s: the converted recording, an unknown core, matches under the zero-sign rule, and at its first -0 without it', async (name) => {
    const { ticks, live, recorded } = await logsOf(suiteRun(name));
    const result = await replay(recorded);
    expect(result.verdict).toEqual({ kind: 'match', ticks });
    expect(result.expectation).toBe('unknown core');

    const first = firstNegativeZero(read(live));
    expect(first).toBeDefined();
    expect(firstNegativeZero(read(recorded))).toBeUndefined();
    const { verdict } = await replay(withFlags(recorded, (flags) => flags & ~LOG_FLAG_ZERO_SIGNS_LOST));
    expect(verdict).toMatchObject({ kind: 'divergence', ticks, divergence: first });
    const { divergence } = verdict as Extract<ReplayResult['verdict'], { kind: 'divergence' }>;
    expect([Object.is(divergence.recorded, 0), Object.is(divergence.replayed, -0)]).toEqual([true, true]);
  });
});

describe('open-loop replay with pinned params', () => {
  it.each(BUILT_IN)('%s: a pinned roll rate gain first diverges at the first aligned tick, every tick before it matching', async (name) => {
    const entry = suiteRun(name);
    const { ticks, live } = await logsOf(entry);
    const { verdict } = await replay(live, { pinned: { rollRate: { kp: entry.scenario.flight.rollRate.kp * 1.5 } } });
    expect(verdict).toMatchObject({ kind: 'divergence', ticks, divergence: { tick: FIRST_ALIGNED } });
  });

  it('the hover on an ideal IMU, whose roll rate error stays 0, matches at 1.5 times the gain', async () => {
    const { ticks, live } = await logsOf(HOVER);
    expect(ticks).toBe(5001);
    expect((await replay(live, { pinned: { rollRate: { kp: HOVER.scenario.flight.rollRate.kp * 1.5 } } })).verdict).toEqual({ kind: 'match', ticks });
  });

  it('pinning nothing equals the plain replay', async () => {
    const { live } = await logsOf(EDITED);
    const plain = await replay(live);
    for (const pinned of [{}, { rollRate: {} }]) {
      const result = await replay(live, { pinned });
      expect(result.verdict).toEqual(plain.verdict);
      expect(result.log!.bytes).toEqual(plain.log!.bytes);
    }
  });

  it('a later PARAMS keeps the pinned fields, and its own changes', async () => {
    const { live } = await logsOf(EDITED);
    const model = read(live);
    const core = await createFlightCore(wasm);
    const given: FlightParams[] = [];
    const spy: ReplayCore = {
      ...core,
      setParams: (params) => {
        given.push(params);
        core.setParams(params);
      },
    };
    replayOpenLoop(model, spy, { pinned: { rollRate: { kp: 0.1 } } }).run();
    expect(model.params.length).toBe(3);
    expect(given).toEqual(model.params.map(({ value }) => ({ ...value, rollRate: { ...value.rollRate, kp: 0.1 } })));
    expect(new Set(given.map(({ angleKp }) => angleKp)).size).toBe(3);
  });
});
