import {
  CONTRACT_HASH,
  CONTRACT_SCHEMA,
  FRAME_SCHEMA_CHUNK_MAX,
  LOG_FLAG_ORIGIN,
  LOG_FLAG_REAL_TIME,
  LOG_FLAG_ZERO_SIGNS_LOST,
  LOG_FORMAT_VERSION,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MARKER_KIND_KICK,
  MESSAGE_TYPE_LOG_START,
  MESSAGE_TYPE_MARKER,
  MESSAGE_TYPE_MISSION_LOAD,
  MESSAGE_TYPE_PARAMS,
  MESSAGE_TYPE_RESET,
  MESSAGE_TYPE_SCHEMA,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SIM_TRUTH,
  encodeMessage,
  type FlightOutput,
  type FlightParams,
  type TickOutput,
} from '@dronelab/protocol';
import { describe, expect, it } from 'vitest';

import {
  HEADER_INTERVAL_US,
  MockTransport,
  OWN_DESCRIPTION,
  expectationOf,
  readLog,
  replayLayoutDifference,
  replayOpenLoop,
  type ContractDescription,
  type LogModel,
  type ReplayCore,
  type ReplayOptions,
  type ReplayResult,
} from '../src';
import { changed, foreignLog, laidOut, type Contract } from './contracts';
import { ALIGNED, MISSION, PARAMS, callIndex, calls, coreStart, flightCore, modelOf, movedAfter, read, record, replaced, target, tickIndex, without } from './core-runs';
import { DT_US, concat, framesOf, flipped, rawFrame, rearranged, writeLog, type ParsedFrame, type Timed } from './logs';

const TICKS = 400;
// After ALIGNED, so a change shows in the output of the tick it comes before.
const CHANGE = 300;

const replay = async (model: LogModel, options?: ReplayOptions): Promise<ReplayResult> => replayOpenLoop(model, await flightCore(), options).run();
const verdictOf = async (model: LogModel, options?: ReplayOptions) => (await replay(model, options)).verdict;

const base = await record(calls({ ticks: TICKS }));

const changedParams: FlightParams = { ...PARAMS, angleKp: 4, rollRate: { ...PARAMS.rollRate, kp: 0.08 } };
const withParamsChange = await record(calls({ ticks: TICKS, before: { [CHANGE]: [{ type: MESSAGE_TYPE_PARAMS, payload: changedParams }] } }));
// Past the first interval mark, so the log has a header copy mid-log, and from a time other than 0,
// as the marks run from a log's first time.
const LONG_TICKS = HEADER_INTERVAL_US / DT_US + 100;
const LONG_START_US = 3_000_000;
const long = await record(calls({ ticks: LONG_TICKS, timeUs: (tick) => LONG_START_US + tick * DT_US }));
const withTargetChange = await record(calls({ ticks: TICKS, before: { [CHANGE]: [{ type: MESSAGE_TYPE_CONTROL_TARGET, payload: target({ rollRad: 0.2 }) }] } }));

// A core that counts its calls, and keeps the params it was given.
async function spied() {
  const core = await flightCore();
  const seen = { updates: 0, params: [] as FlightParams[] };
  const spy: ReplayCore = {
    ...core,
    setParams: (params) => {
      seen.params.push(params);
      core.setParams(params);
    },
    update: (sensors, held, dt) => {
      seen.updates++;
      return core.update(sensors, held, dt);
    },
  };
  return { spy, seen };
}

function withOutput(run: readonly Timed[], tick: number, change: (output: FlightOutput) => FlightOutput): Timed[] {
  const index = tickIndex(run, MESSAGE_TYPE_FLIGHT_OUTPUT, tick);
  const { output } = (run[index]!.message as { payload: TickOutput }).payload;
  return replaced(run, index, { type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload: { tick, output: change(output) } });
}

const bits = new DataView(new ArrayBuffer(4));
// The next f32 bit pattern up: the smallest change a value can take.
function nudged(value: number): number {
  bits.setFloat32(0, value, true);
  bits.setUint32(0, bits.getUint32(0, true) + 1, true);
  return bits.getFloat32(0, true);
}

const SMALLEST_SUBNORMAL = 2 ** -149;

const outputAt = (run: readonly Timed[], tick: number) => (run[tickIndex(run, MESSAGE_TYPE_FLIGHT_OUTPUT, tick)]!.message as { payload: TickOutput }).payload.output;

describe('replayOpenLoop', () => {
  it('replays a run through the build that recorded it as an exact match, comparing every tick', async () => {
    const result = await replay(modelOf(base));
    expect(result.verdict).toEqual({ kind: 'match', ticks: TICKS });
    expect(result.expectation).toBe('same core');
  });

  it('runs a core whose outputs move after alignment, so the checks below can see a change', () => {
    expect(outputAt(base, ALIGNED - 1).motorFrontLeft).toBe(0);
    expect(outputAt(base, ALIGNED).motorFrontLeft).not.toBe(0);
    expect(outputAt(base, CHANGE).rollRatePid.p).not.toBe(outputAt(base, CHANGE - 1).rollRatePid.p);
  });

  describe('feeds each call where the log has it', () => {
    it('applies PARAMS to the update that follows it, not a tick late', async () => {
      expect(await verdictOf(modelOf(withParamsChange))).toEqual({ kind: 'match', ticks: TICKS });
      const late = movedAfter(withParamsChange, callIndex(withParamsChange, MESSAGE_TYPE_PARAMS, CHANGE), CHANGE);
      expect(await verdictOf(modelOf(late))).toMatchObject({ kind: 'divergence', divergence: { tick: CHANGE } });
    });

    it('holds the last CONTROL_TARGET before each update', async () => {
      expect(await verdictOf(modelOf(withTargetChange))).toEqual({ kind: 'match', ticks: TICKS });
      const late = movedAfter(withTargetChange, callIndex(withTargetChange, MESSAGE_TYPE_CONTROL_TARGET, CHANGE), CHANGE);
      expect(await verdictOf(modelOf(late))).toMatchObject({ kind: 'divergence', divergence: { tick: CHANGE, path: 'output.motor_front_left' } });
    });

    it('loads a MISSION_LOAD with its waypoint to fly next', async () => {
      const load = { type: MESSAGE_TYPE_MISSION_LOAD, payload: { current: 1 }, items: MISSION } as const;
      const run = await record(calls({ ticks: TICKS, before: { [CHANGE]: [load] } }));
      expect(outputAt(run, CHANGE).missionIndex).toBe(1);
      expect(await verdictOf(modelOf(run))).toEqual({ kind: 'match', ticks: TICKS });
      const skipped = without(run, callIndex(run, MESSAGE_TYPE_MISSION_LOAD, CHANGE));
      expect(await verdictOf(modelOf(skipped))).toEqual({
        kind: 'divergence',
        ticks: TICKS,
        divergence: { tick: CHANGE, timeUs: CHANGE * DT_US, path: 'output.mission_index', recorded: 1, replayed: 0 },
      });
    });

    it('resets the core at a RESET between updates', async () => {
      const run = await record(calls({ ticks: TICKS, before: { [CHANGE]: [{ type: MESSAGE_TYPE_RESET }] } }));
      expect(await verdictOf(modelOf(run))).toEqual({ kind: 'match', ticks: TICKS });
      const skipped = without(run, callIndex(run, MESSAGE_TYPE_RESET, CHANGE));
      expect(await verdictOf(modelOf(skipped))).toMatchObject({ kind: 'divergence', divergence: { tick: CHANGE } });
    });

    it('gives each update the dt its frame holds, never one from the timestamps', async () => {
      const jittered = await record(calls({ ticks: TICKS, timeUs: (tick) => tick * DT_US + (tick % 3) * 700 }));
      expect(await verdictOf(modelOf(jittered))).toEqual({ kind: 'match', ticks: TICKS });
      const at = tickIndex(base, MESSAGE_TYPE_SENSOR_FRAME, 320);
      const input = (base[at]!.message as Extract<Timed['message'], { type: typeof MESSAGE_TYPE_SENSOR_FRAME }>).payload;
      const changed = replaced(base, at, { type: MESSAGE_TYPE_SENSOR_FRAME, payload: { ...input, dtS: Math.fround(0.0021) } });
      expect(await verdictOf(modelOf(changed))).toMatchObject({ kind: 'divergence', divergence: { tick: 320 } });
    });
  });

  describe('a divergence', () => {
    it('is reported at exactly the tick and path of one flipped output field', async () => {
      const recorded = nudged(outputAt(base, 320).attitude.x);
      const run = withOutput(base, 320, (output) => ({ ...output, attitude: { ...output.attitude, x: recorded } }));
      expect(await verdictOf(modelOf(run))).toEqual({
        kind: 'divergence',
        ticks: TICKS,
        divergence: { tick: 320, timeUs: 320 * DT_US, path: 'output.attitude.x', recorded, replayed: outputAt(base, 320).attitude.x },
      });
    });

    it('of two, is the earlier', async () => {
      let run = withOutput(base, 330, (output) => ({ ...output, collective: nudged(output.collective) }));
      run = withOutput(run, 310, (output) => ({ ...output, motorRearLeft: nudged(output.motorRearLeft) }));
      expect(await verdictOf(modelOf(run))).toMatchObject({ kind: 'divergence', divergence: { tick: 310, path: 'output.motor_rear_left' } });
    });
  });

  it('updates the core once per tick when the frames arrive duplicated', async () => {
    const bytes = writeLog(base, coreStart());
    const [a, b] = MockTransport.pair({ seed: 11, faults: { duplicate: 0.2 } });
    const received: Uint8Array[] = [];
    b.listen({ onBytes: (piece) => received.push(piece.slice()) });
    for (const frame of framesOf(bytes)) a.send(bytes.subarray(frame.offset, frame.offset + frame.size));
    const read = readLog(Uint8Array.from(received.flatMap((piece) => [...piece])));
    if (!read.ok) throw new Error(read.reason);
    expect(read.report.duplicates).toBeGreaterThan(TICKS / 2);
    const { spy, seen } = await spied();
    expect(replayOpenLoop(read.model, spy).run().verdict).toEqual({ kind: 'match', ticks: TICKS });
    expect(seen.updates).toBe(TICKS);
    const stepped = replayOpenLoop(read.model, await flightCore());
    for (let ticks = 1; ticks <= TICKS; ticks++) {
      stepped.step(1);
      expect(stepped.progress).toEqual({ ticks, of: TICKS });
    }
  });

  describe('the replayed run', () => {
    it("holds the log's calls and inputs with the core's outputs, and no truth", async () => {
      const recorded = modelOf(withParamsChange);
      const replayed = (await replay(recorded)).log!;
      expect(recorded.tick(0).truth).toBeDefined();
      expect(replayed.tickCount).toBe(TICKS);
      for (let i = 0; i < TICKS; i++) {
        const { truth, ...rest } = recorded.tick(i);
        expect(truth).toBeDefined();
        expect(replayed.tick(i)).toEqual(rest);
      }
      const types = new Set(Array.from({ length: replayed.frameCount }, (_, i) => replayed.frame(i).type));
      expect(types.has(MESSAGE_TYPE_SIM_TRUTH)).toBe(false);
      expect(replayed.params.map(({ tick, value }) => ({ tick, value }))).toEqual(recorded.params.map(({ tick, value }) => ({ tick, value })));
      expect(replayed.resets).toEqual(recorded.resets);
      expect(replayed.missions).toEqual(recorded.missions);
      expect(replayed.targets).toEqual(recorded.targets);
      expect(await verdictOf(replayed)).toEqual({ kind: 'match', ticks: TICKS });
    });

    it("keeps the core's outputs where they differ from the log's", async () => {
      const run = withOutput(base, 320, (output) => ({ ...output, collective: nudged(output.collective) }));
      const replayed = (await replay(modelOf(run))).log!;
      expect(replayed.tick(replayed.indexOfTick(320)).output).toEqual(outputAt(base, 320));
    });

    it("has the log's header under this contract, with the core's identity, exact zero signs and a session of its own", async () => {
      const core = await flightCore();
      const start = coreStart({ coreId: 0x0bad0001, sourceId: 0x0bad0002, platform: 1, flags: LOG_FLAG_ORIGIN | LOG_FLAG_ZERO_SIGNS_LOST });
      const recorded = modelOf(base, start);
      const replayed = replayOpenLoop(recorded, core).run().log!;
      const { sessionId, ...rest } = replayed.start;
      expect(rest).toEqual({
        ...start,
        sessionId: undefined,
        formatVersion: LOG_FORMAT_VERSION,
        contractHash: CONTRACT_HASH,
        coreId: core.coreId,
        sourceId: core.sourceId,
        platform: core.platform,
        flags: LOG_FLAG_ORIGIN,
      } as unknown as typeof rest);
      expect(sessionId).not.toBe(start.sessionId);
      expect(replayOpenLoop(recorded, await flightCore()).run().log!.start.sessionId).toBe(sessionId);
      const pinned = replayOpenLoop(recorded, await flightCore(), { pinned: { angleKp: 5 } }).run().log!;
      expect(pinned.start.sessionId).not.toBe(sessionId);
      const otherCore = replayOpenLoop(recorded, { ...(await flightCore()), coreId: core.coreId + 1 }).run().log!;
      expect(otherCore.start.sessionId).not.toBe(sessionId);
      const otherSession = replayOpenLoop(modelOf(base, { ...start, sessionId: start.sessionId + 1 }), await flightCore()).run().log!;
      expect(otherSession.start.sessionId).not.toBe(sessionId);
    });

    it('is a session apart from a replay with other pins, even when the first PARAMS comes out the same', async () => {
      const recorded = modelOf(withParamsChange);
      const plain = (await replay(recorded)).log!;
      const pinned = (await replay(recorded, { pinned: { angleKp: PARAMS.angleKp } })).log!;
      expect(pinned.params[0]!.value).toEqual(plain.params[0]!.value);
      const both = readLog(concat(plain.bytes, pinned.bytes));
      if (!both.ok) throw new Error(both.reason);
      expect(both.report.restarts).toBe(1);
      const reordered = (await replay(recorded, { pinned: { rollRate: { kp: 0.09, ki: 0.5 }, angleKp: 5 } })).log!;
      const ordered = (await replay(recorded, { pinned: { angleKp: 5, rollRate: { ki: 0.5, kp: 0.09 } } })).log!;
      expect(reordered.start.sessionId).toBe(ordered.start.sessionId);
      const roll = (await replay(recorded, { pinned: { rollRate: { kp: PARAMS.rollRate.kp } } })).log!;
      const pitch = (await replay(recorded, { pinned: { pitchRate: { kp: PARAMS.pitchRate.kp } } })).log!;
      expect(roll.start.sessionId).not.toBe(pitch.start.sessionId);
    });
  });

  describe('zero signs', () => {
    // ANGLE mode never sets a velocity setpoint, so the core outputs +0 there.
    const zeroAt = (value: number) => withOutput(base, 320, (output) => ({ ...output, velocitySetpointMS: { ...output.velocitySetpointMS, x: value } }));
    const flagged = coreStart({ flags: LOG_FLAG_ORIGIN | LOG_FLAG_ZERO_SIGNS_LOST });

    it('count 0 and -0 as equal in a log flagged as having lost them', async () => {
      expect(Object.is(outputAt(base, 320).velocitySetpointMS.x, 0)).toBe(true);
      expect(await verdictOf(modelOf(zeroAt(-0), flagged))).toEqual({ kind: 'match', ticks: TICKS });
    });

    it('relax nothing else there: the smallest subnormal against 0 diverges', async () => {
      expect(await verdictOf(modelOf(zeroAt(SMALLEST_SUBNORMAL), flagged))).toMatchObject({
        kind: 'divergence',
        divergence: { tick: 320, path: 'output.velocity_setpoint_m_s.x', recorded: SMALLEST_SUBNORMAL, replayed: 0 },
      });
    });

    it('relax nothing else there: 0 against a value that is not 0 diverges', async () => {
      const run = withOutput(base, 320, (output) => ({ ...output, motorFrontLeft: 0 }));
      expect(await verdictOf(modelOf(run, flagged))).toMatchObject({
        kind: 'divergence',
        divergence: { tick: 320, path: 'output.motor_front_left', recorded: 0, replayed: outputAt(base, 320).motorFrontLeft },
      });
    });

    it('differ in any other log', async () => {
      const verdict = await verdictOf(modelOf(zeroAt(-0)));
      expect(verdict).toMatchObject({ kind: 'divergence', divergence: { tick: 320, path: 'output.velocity_setpoint_m_s.x', replayed: 0 } });
      expect(Object.is((verdict as { divergence: { recorded: number } }).divergence.recorded, -0)).toBe(true);
    });
  });

  describe('gaps', () => {
    const bytesOf = (run: readonly Timed[], intervalUs?: number) => writeLog(run, coreStart(), intervalUs);
    const cut = (bytes: Uint8Array, lost: (frame: ParsedFrame, index: number) => boolean) => read(rearranged(bytes, (frames) => frames.filter((frame, i) => !lost(frame, i))));
    const frameOf = (type: number, tick: number) => (frame: ParsedFrame) => frame.type === type && frame.timestampUs === tick * DT_US;

    it('make the result incomplete after the last complete tick before a lost target change, never a divergence', async () => {
      const model = cut(bytesOf(withTargetChange), frameOf(MESSAGE_TYPE_CONTROL_TARGET, CHANGE));
      expect(await verdictOf(model)).toEqual({ kind: 'incomplete', ticks: CHANGE, lastTick: CHANGE - 1 });
    });

    it('do so for a lost PARAMS', async () => {
      const model = cut(bytesOf(withParamsChange), (frame) => frame.type === MESSAGE_TYPE_PARAMS && frame.timestampUs === CHANGE * DT_US);
      expect(await verdictOf(model)).toEqual({ kind: 'incomplete', ticks: CHANGE, lastTick: CHANGE - 1 });
    });

    it('end the comparison at the tick before a lost SENSOR_FRAME', async () => {
      const model = cut(bytesOf(base), frameOf(MESSAGE_TYPE_SENSOR_FRAME, 320));
      expect(await verdictOf(model)).toEqual({ kind: 'incomplete', ticks: 320, lastTick: 319 });
    });

    it('end it at the tick before an output that comes after a lost frame', async () => {
      const at = tickIndex(base, MESSAGE_TYPE_SENSOR_FRAME, 320) + 1;
      const marker = { message: { type: MESSAGE_TYPE_MARKER, payload: { tick: 320, kind: MARKER_KIND_KICK, deltaBodyRateRadS: { x: 0.1, y: 0, z: 0 } } }, timeUs: 320 * DT_US } as const;
      const model = cut(bytesOf([...base.slice(0, at), marker, ...base.slice(at)]), (frame) => frame.type === MESSAGE_TYPE_MARKER);
      expect(await verdictOf(model)).toEqual({ kind: 'incomplete', ticks: 320, lastTick: 319 });
    });

    it('end it at the tick before a lost output', async () => {
      const model = cut(bytesOf(base), frameOf(MESSAGE_TYPE_FLIGHT_OUTPUT, 320));
      expect(await verdictOf(model)).toEqual({ kind: 'incomplete', ticks: 320, lastTick: 319 });
    });

    it("end it after a tick whose truth is lost, since the lost frame's type is unknown", async () => {
      const model = cut(bytesOf(base), frameOf(MESSAGE_TYPE_SIM_TRUTH, 320));
      expect(await verdictOf(model)).toEqual({ kind: 'incomplete', ticks: 321, lastTick: 320 });
    });

    it('keep a divergence before the first gap, and none after it', async () => {
      const run = withOutput(withOutput(base, 310, (output) => ({ ...output, collective: nudged(output.collective) })), 360, (output) => ({ ...output, motorFrontLeft: nudged(output.motorFrontLeft) }));
      const model = cut(bytesOf(run), frameOf(MESSAGE_TYPE_SENSOR_FRAME, 350));
      expect(await verdictOf(model)).toEqual({
        kind: 'incomplete',
        ticks: 350,
        lastTick: 349,
        divergence: { tick: 310, timeUs: 310 * DT_US, path: 'output.collective', recorded: nudged(outputAt(base, 310).collective), replayed: outputAt(base, 310).collective },
      });
    });

    it('leave nothing comparable before a gap in the first ticks', async () => {
      const model = cut(bytesOf(base), frameOf(MESSAGE_TYPE_SENSOR_FRAME, 0));
      expect(await verdictOf(model)).toEqual({ kind: 'incomplete', ticks: 0, lastTick: undefined });
    });

    it('do not include an output missing without a gap, which leaves only its tick uncompared', async () => {
      const run = without(base, tickIndex(base, MESSAGE_TYPE_FLIGHT_OUTPUT, 320));
      expect(await verdictOf(modelOf(run))).toEqual({ kind: 'match', ticks: TICKS - 1 });
    });

    it('do not include an input missing without a gap, which leaves its output uncompared', async () => {
      const run = without(base, tickIndex(base, MESSAGE_TYPE_SENSOR_FRAME, 320));
      expect(await verdictOf(modelOf(run))).toMatchObject({ kind: 'divergence', ticks: TICKS - 1, divergence: { tick: 321 } });
    });

    describe('in a header copy', () => {
      const bytes = bytesOf(long);
      const frames = framesOf(bytes);
      const starts = frames.flatMap((frame, i) => (frame.type === MESSAGE_TYPE_LOG_START ? [i] : []));
      const copy = frames.findIndex((frame, i) => i > 0 && frame.type !== MESSAGE_TYPE_SCHEMA);
      const mid = starts[1]!;
      const losing = (...lost: number[]) => cut(bytes, (_, i) => lost.includes(i));
      const range = (from: number, count: number) => Array.from({ length: count }, (_, i) => from + i);

      it('are copies of a known length, written every interval and at the end', () => {
        expect(copy).toBeGreaterThan(2);
        expect(starts.length).toBe(3);
        expect(frames[mid + copy]).toMatchObject({ type: MESSAGE_TYPE_SENSOR_FRAME, timestampUs: LONG_START_US + HEADER_INTERVAL_US });
        expect(frames.slice(mid, mid + copy).every((frame, i) => frame.type === (i === 0 ? MESSAGE_TYPE_LOG_START : MESSAGE_TYPE_SCHEMA))).toBe(true);
        expect(frames[mid + copy]!.type).not.toBe(MESSAGE_TYPE_SCHEMA);
      });

      it.each([
        ['the first LOG_START', () => [0]],
        ['the whole first copy', () => range(0, copy)],
        ["a mid-log copy's LOG_START", () => [mid]],
        ["a mid-log copy's second chunk", () => [mid + 2]],
        ["a mid-log copy's chunks", () => range(mid + 1, copy - 1)],
        ["a mid-log copy's last chunk", () => [mid + copy - 1]],
        ['a whole mid-log copy', () => range(mid, copy)],
        ["the last copy's LOG_START", () => [starts.at(-1)!]],
        ["the last copy's first chunks", () => range(starts.at(-1)! + 1, 2)],
      ])('still get the full comparison when losing %s', async (_, lost) => {
        const model = losing(...lost());
        expect(model.frameCount).toBe(frames.length - lost().length);
        expect(await verdictOf(model)).toEqual({ kind: 'match', ticks: LONG_TICKS });
      });

      it('need no description under this contract: a chunk lost from every copy still replays', async () => {
        const model = losing(...starts.map((start) => start + 2));
        expect(model.description).toBeUndefined();
        expect(await verdictOf(model)).toEqual({ kind: 'match', ticks: LONG_TICKS });
      });

      it('get the full comparison for a damaged first LOG_START', async () => {
        const model = read(flipped(bytes, frames[0]!.offset + 20));
        expect(await verdictOf(model)).toEqual({ kind: 'match', ticks: LONG_TICKS });
      });

      it.each([
        ['the frame before a copy, and its LOG_START', () => [mid - 1, mid]],
        ["a copy's last chunk and the frame after it", () => [mid + copy - 1, mid + copy]],
        ['a whole copy and the frame after it', () => range(mid, copy + 1)],
        ['as many frames as a copy holds, after a copy', () => range(mid + copy + 20, copy)],
        ['as many frames as a copy holds, 8 s into the log', () => range(frames.findIndex((frame) => frame.timestampUs === LONG_START_US + 8_000_000), copy)],
      ])('end the comparison after the last complete tick when losing %s', async (_, lost) => {
        const complete = frames.slice(0, lost()[0]).filter((frame) => frame.type === MESSAGE_TYPE_FLIGHT_OUTPUT).length;
        expect(await verdictOf(losing(...lost()))).toEqual({ kind: 'incomplete', ticks: complete, lastTick: complete - 1 });
      });

      it('take the frame before a gap from those the sequence moved on, not a LOG_START of the wrong length', async () => {
        const damaged = rawFrame(MESSAGE_TYPE_LOG_START, 0, frames[mid]!.timestampUs, new Uint8Array(4));
        const pieces = frames.flatMap((frame, i) => {
          const piece = bytes.subarray(frame.offset, frame.offset + frame.size);
          if (i === mid - 1) return [piece, damaged];
          return i >= mid && i < mid + copy ? [] : [piece];
        });
        expect(await verdictOf(read(concat(...pieces)))).toEqual({ kind: 'match', ticks: LONG_TICKS });
      });

      it('end the comparison for fewer frames than a copy lost across a mark that has no copy, in a log written at a longer interval', async () => {
        const sparse = bytesOf(long, 2 * HEADER_INTERVAL_US);
        const sparseFrames = framesOf(sparse);
        expect(sparseFrames.filter((frame) => frame.type === MESSAGE_TYPE_LOG_START).length).toBe(2);
        const at = sparseFrames.findIndex((frame) => frame.type === MESSAGE_TYPE_SENSOR_FRAME && frame.timestampUs === LONG_START_US + HEADER_INTERVAL_US);
        const model = cut(sparse, (_, i) => i >= at - 1 && i <= at + 1);
        const tick = HEADER_INTERVAL_US / DT_US;
        expect(await verdictOf(model)).toEqual({ kind: 'incomplete', ticks: tick, lastTick: tick - 1 });
      });
    });
  });

  describe('refuses to check a log', () => {
    it.each([
      ['without PARAMS', () => without(base, callIndex(base, MESSAGE_TYPE_PARAMS, 0)), 'the log has no PARAMS before its first input'],
      ['with PARAMS only after its first input', () => movedAfter(base, callIndex(base, MESSAGE_TYPE_PARAMS, 0), 0), 'the log has no PARAMS before its first input'],
      ['without RESET', () => without(base, callIndex(base, MESSAGE_TYPE_RESET, 0)), 'the log has no RESET before its first input'],
      ['without a target before its first input', () => movedAfter(base, callIndex(base, MESSAGE_TYPE_CONTROL_TARGET, 0), 0), 'the log has no target before its first input'],
      ['without any input', () => base.slice(0, tickIndex(base, MESSAGE_TYPE_SENSOR_FRAME, 0)), 'the log has no input to replay'],
    ])('%s', async (_, run, reason) => {
      const { spy, seen } = await spied();
      const replay = replayOpenLoop(modelOf(run()), spy);
      expect(replay.done).toBe(true);
      expect(replay.step()).toBe(true);
      expect(replay.result).toEqual({ verdict: { kind: 'refused', reason }, expectation: 'same core' });
      expect(seen).toEqual({ updates: 0, params: [] });
    });

    it('whose only PARAMS before its first input has the wrong length', async () => {
      const bytes = writeLog(base, coreStart());
      // One byte short, so the message layer drops it.
      const short = encodeMessage({ type: MESSAGE_TYPE_PARAMS, payload: PARAMS }).subarray(1);
      const frames = framesOf(bytes).map((frame) =>
        frame.type === MESSAGE_TYPE_PARAMS ? rawFrame(MESSAGE_TYPE_PARAMS, frame.sequence, frame.timestampUs, short) : bytes.subarray(frame.offset, frame.offset + frame.size),
      );
      const model = read(concat(...frames));
      expect(await verdictOf(model)).toEqual({ kind: 'refused', reason: 'the log has no PARAMS before its first input' });
    });

    it('of a real-time run, though its calls are all there', async () => {
      const model = read(writeLog(base, { ...coreStart(), flags: coreStart().flags | LOG_FLAG_REAL_TIME }));
      expect(await verdictOf(model)).toEqual({ kind: 'refused', reason: 'the log is a real-time run, whose inputs are not one per update' });
    });
  });

  describe('under another contract', () => {
    const logOf = (contract: Contract, run: readonly Timed[]) => read(foreignLog(contract, run, { start: coreStart() }));
    const range = (from: number, count: number) => Array.from({ length: count }, (_, i) => from + i);
    // LOG, reserved here, with a payload whose struct takes the description a chunk past this one.
    const logged = changed((d) => {
      d.structs.LogLine = laidOut(d, range(0, 24).map((i) => [`uptime_counter_${i}`, 'u32'] as const));
      d.messages.MESSAGE_TYPE_LOG = { id: d.messages.MESSAGE_TYPE_LOG!.id, payload: 'LogLine', size: d.structs.LogLine.size };
    });
    const chunks = (text: string) => Math.ceil(new TextEncoder().encode(text).length / FRAME_SCHEMA_CHUNK_MAX);

    it('replays one that differs only in a reserved message as an exact match, under this contract', async () => {
      const model = logOf(logged, base);
      expect(model.contract.own).toBe(false);
      expect(chunks(logged.text)).toBe(chunks(CONTRACT_SCHEMA) + 1);
      const result = await replay(model);
      expect(result.verdict).toEqual({ kind: 'match', ticks: TICKS });
      expect(result.log!.start).toMatchObject({ contractHash: CONTRACT_HASH, formatVersion: LOG_FORMAT_VERSION });
    });

    describe('with header copies a chunk longer than this contract writes', () => {
      const bytes = foreignLog(logged, long, { start: coreStart() });
      const frames = framesOf(bytes);
      const mid = frames.findIndex((frame, i) => i > 0 && frame.type === MESSAGE_TYPE_LOG_START);
      const copy = 1 + chunks(logged.text);

      it.each([
        ["a mid-log copy's last chunk", () => [mid + copy - 1]],
        ['a whole mid-log copy', () => range(mid, copy)],
      ])('still get the full comparison when losing %s', async (_, lost) => {
        expect(frames.slice(mid, mid + copy + 1).map((frame) => frame.type)).toEqual([MESSAGE_TYPE_LOG_START, ...range(0, copy - 1).map(() => MESSAGE_TYPE_SCHEMA), MESSAGE_TYPE_SENSOR_FRAME]);
        const model = read(rearranged(bytes, (kept) => kept.filter((_, i) => !lost().includes(i))));
        expect(await verdictOf(model)).toEqual({ kind: 'match', ticks: LONG_TICKS });
      });
    });

    it("feeds by name a log whose replayed messages have one another's ids", async () => {
      const swapped = changed((d) => {
        const m = d.messages;
        [m.MESSAGE_TYPE_SENSOR_FRAME!.id, m.MESSAGE_TYPE_MARKER!.id] = [m.MESSAGE_TYPE_MARKER!.id, 40];
        [m.MESSAGE_TYPE_FLIGHT_OUTPUT!.id, m.MESSAGE_TYPE_SIM_TRUTH!.id] = [m.MESSAGE_TYPE_SIM_TRUTH!.id, 41];
        m.MESSAGE_TYPE_PARAMS!.id = 42;
        m.MESSAGE_TYPE_RESET!.id = 43;
        m.MESSAGE_TYPE_MISSION_LOAD!.id = 44;
        m.MESSAGE_TYPE_CONTROL_TARGET!.id = 45;
      });
      const stepper = replayOpenLoop(logOf(swapped, base), await flightCore());
      expect(stepper.progress).toEqual({ ticks: 0, of: TICKS });
      stepper.step(10);
      expect(stepper.progress).toEqual({ ticks: 10, of: TICKS });
      expect(stepper.run().verdict).toEqual({ kind: 'match', ticks: TICKS });
      const nudgedAt = withOutput(base, 310, (output) => ({ ...output, collective: nudged(output.collective) }));
      expect(await verdictOf(logOf(swapped, nudgedAt))).toMatchObject({ kind: 'divergence', divergence: { tick: 310, path: 'output.collective' } });
    });

    it('refuses one whose SensorFrame differs, naming SENSOR_FRAME and the field', async () => {
      const contract = changed((d) => void (d.structs.SensorFrame!.fields = d.structs.SensorFrame!.fields.map((field) => (field[0] === 'pressure_pa' ? ['pressure_pa', 'i32', field[2]] : field))));
      expect(await verdictOf(logOf(contract, base))).toEqual({
        kind: 'refused',
        reason: 'the log lays out what replay feeds otherwise: SENSOR_FRAME: sensors.pressure_pa is i32 in the log, f32 in the core',
      });
    });

    it('refuses one whose waypoints are laid out at another stride, though it reads them by name', async () => {
      const model = logOf(
        changed((d) => void (d.messages.MESSAGE_TYPE_MISSION_LOAD!.itemSize = 16)),
        base,
      );
      expect(model.missions.map(({ value }) => value)).toEqual(modelOf(base).missions.map(({ value }) => value));
      expect(await verdictOf(model)).toEqual({ kind: 'refused', reason: 'the log lays out what replay feeds otherwise: MISSION_LOAD: its itemSize is 16 in the log, 12 in the core' });
    });

    it('refuses one whose waypoints are another struct, which it leaves unread', async () => {
      const contract = changed((d) => {
        d.structs.Point = d.structs.Waypoint!;
        delete d.structs.Waypoint;
        d.messages.MESSAGE_TYPE_MISSION_LOAD!.item = 'Point';
      });
      const result = readLog(foreignLog(contract, base, { start: coreStart() }));
      if (!result.ok) throw new Error(result.reason);
      expect(result.model.missions).toEqual([]);
      expect(result.report.contract.unreadMessages).toEqual({ MESSAGE_TYPE_MISSION_LOAD: 1 });
      expect(await verdictOf(result.model)).toEqual({ kind: 'refused', reason: 'the log lays out what replay feeds otherwise: MISSION_LOAD: its item is Point in the log, Waypoint in the core' });
    });

    it('refuses one whose params are shorter without reading them, though they end the log', async () => {
      const contract = changed((d) => {
        d.structs.FlightParams = laidOut(d, [['angle_kp', 'f32']]);
        d.messages.MESSAGE_TYPE_PARAMS!.size = d.structs.FlightParams.size;
      });
      const bytes = foreignLog(contract, base.slice(0, 1), { start: coreStart() });
      const params = framesOf(bytes).find((frame) => frame.type === contract.description.messages.MESSAGE_TYPE_PARAMS!.id)!;
      const model = read(bytes.subarray(0, params.offset + params.size));
      expect(model.params.map(({ value }) => value)).toEqual([{ angleKp: PARAMS.angleKp }]);
      expect(await verdictOf(model)).toMatchObject({ kind: 'refused', reason: expect.stringMatching(/^the log lays out what replay feeds otherwise: PARAMS: /) });
    });
  });

  describe('pinned params', () => {
    const recorded = modelOf(withParamsChange);

    it('equal the plain replay when nothing is pinned', async () => {
      const plain = await replay(recorded);
      for (const pinned of [undefined, {}, { rollRate: {} }, { angleKp: undefined }]) {
        const result = await replay(recorded, { pinned });
        expect(result.verdict).toEqual(plain.verdict);
        expect(result.log!.bytes).toEqual(plain.log!.bytes);
      }
    });

    it('replace their fields in every PARAMS frame, keeping the rest of each', async () => {
      const { spy, seen } = await spied();
      const result = replayOpenLoop(recorded, spy, { pinned: { rollRate: { kp: 0.09 }, attitude: { magOffsetUt: { y: 2 } } } }).run();
      const pin = (params: FlightParams): FlightParams => ({
        ...params,
        rollRate: { ...params.rollRate, kp: 0.09 },
        attitude: { ...params.attitude, magOffsetUt: { ...params.attitude.magOffsetUt, y: 2 } },
      });
      expect(seen.params).toEqual(recorded.params.map(({ value }) => pin(value as FlightParams)));
      expect(seen.params[1]!.angleKp).toBe(changedParams.angleKp);
      expect(result.log!.params.map(({ value }) => value)).toEqual(seen.params.map((params) => ({ ...params, rollRate: { ...params.rollRate, kp: Math.fround(0.09) } })));
      expect(recorded.params[0]!.value.rollRate!.kp).toBe(Math.fround(PARAMS.rollRate.kp));
    });

    it('first diverge at the first aligned tick for a roll rate gain, every tick before it matching', async () => {
      const verdict = await verdictOf(recorded, { pinned: { rollRate: { kp: 0.09 } } });
      expect(verdict).toMatchObject({ kind: 'divergence', ticks: TICKS, divergence: { tick: ALIGNED } });
    });
  });

  describe('as a stepper', () => {
    it('makes the updates asked for, and gives the same result in chunks as in one run', async () => {
      const recorded = modelOf(withOutput(withTargetChange, 333, (output) => ({ ...output, collective: nudged(output.collective) })));
      const whole = await replay(recorded);
      for (const chunk of [1, 37, TICKS]) {
        const replay = replayOpenLoop(recorded, await flightCore());
        expect(replay.progress).toEqual({ ticks: 0, of: TICKS });
        expect(() => replay.result).toThrow('the replay has ticks left to run');
        let steps = 0;
        while (!replay.step(chunk)) {
          steps++;
          expect(replay.done).toBe(false);
          expect(replay.progress).toEqual({ ticks: steps * chunk, of: TICKS });
        }
        expect(replay.progress).toEqual({ ticks: TICKS, of: TICKS });
        expect(replay.result).toEqual(whole);
        expect(replay.result).toBe(replay.result);
      }
    });

    it('ends with every update it counted made, for a log that lost an input', async () => {
      const lost = rearranged(writeLog(base, coreStart()), (frames) => frames.filter((frame) => !(frame.type === MESSAGE_TYPE_SENSOR_FRAME && frame.timestampUs === 320 * DT_US)));
      const replay = replayOpenLoop(read(lost), await flightCore());
      expect(replay.progress).toEqual({ ticks: 0, of: TICKS - 1 });
      replay.run();
      expect(replay.done).toBe(true);
      expect(replay.progress).toEqual({ ticks: TICKS - 1, of: TICKS - 1 });
    });

    it('counts no updates for a refused log', async () => {
      const replay = replayOpenLoop(modelOf(without(base, callIndex(base, MESSAGE_TYPE_RESET, 0))), await flightCore());
      expect(replay.done).toBe(true);
      expect(replay.progress).toEqual({ ticks: 0, of: 0 });
    });

    it('makes no update for a step of none', async () => {
      const { spy, seen } = await spied();
      const replay = replayOpenLoop(modelOf(base), spy);
      expect(replay.step(0)).toBe(false);
      expect(seen.updates).toBe(0);
      expect(seen.params.length).toBe(1);
      replay.step(1);
      expect(seen.updates).toBe(1);
    });
  });
});

describe('expectationOf', () => {
  it.each([
    [{ coreId: 7, sourceId: 3 }, { coreId: 7, sourceId: 4 }, 'same core'],
    [{ coreId: 7, sourceId: 3 }, { coreId: 8, sourceId: 3 }, 'same sources, other build'],
    [{ coreId: 7, sourceId: 3 }, { coreId: 8, sourceId: 4 }, 'different core'],
    [{ coreId: 7, sourceId: 0 }, { coreId: 8, sourceId: 0 }, 'different core'],
    [{ coreId: 0, sourceId: 3 }, { coreId: 8, sourceId: 3 }, 'unknown core'],
    [{ coreId: 7, sourceId: 3 }, { coreId: 0, sourceId: 3 }, 'unknown core'],
    [{ coreId: 0, sourceId: 0 }, { coreId: 0, sourceId: 0 }, 'unknown core'],
  ])('labels a log of %o replayed through %o', (log, core, label) => {
    expect(expectationOf(log, core)).toBe(label);
  });

  it("is a replay's, for any verdict", async () => {
    const recorded = modelOf(base, coreStart({ coreId: 0 }));
    expect(replayOpenLoop(recorded, await flightCore()).expectation).toBe('unknown core');
    expect((await replay(recorded)).expectation).toBe('unknown core');
  });
});

describe('replayLayoutDifference', () => {
  const differing = (change: (description: ContractDescription) => void) => {
    const description = structuredClone(OWN_DESCRIPTION);
    change(description);
    return replayLayoutDifference(description);
  };
  const field = (struct: string, name: string, replacement?: ContractDescription['structs'][string]['fields'][number]) => (d: ContractDescription) => {
    d.structs[struct]!.fields = d.structs[struct]!.fields.flatMap((f) => (f[0] !== name ? [f] : replacement ? [replacement] : []));
  };
  const renamed = (struct: string, name: string, message: string, key: 'payload' | 'item') => (d: ContractDescription) => {
    d.structs[name] = d.structs[struct]!;
    delete d.structs[struct];
    d.messages[message]![key] = name;
  };
  // As a contract that changed a field would have them: the structs holding it and its message.
  const resized = (d: ContractDescription, by: number, structs: readonly string[], message: string) => {
    for (const struct of structs) d.structs[struct]!.size += by;
    d.messages[message]!.size! += by;
  };

  it('finds none in the generated description', () => {
    expect(replayLayoutDifference(OWN_DESCRIPTION)).toBeUndefined();
  });

  it.each([
    ['a reserved message', (d: ContractDescription) => void (d.messages.MESSAGE_TYPE_LOG = { id: d.messages.MESSAGE_TYPE_LOG!.id, payload: 'Vec3', size: 12 })],
    ['a message replay does not read', (d: ContractDescription) => void (d.messages.MESSAGE_TYPE_SIM_TRUTH!.size = 80)],
    ['a struct replay does not read', field('SimTruth', 'flags')],
    ["the replayed messages' ids", (d: ContractDescription) => void (d.messages.MESSAGE_TYPE_SENSOR_FRAME!.id = 41)],
    ['an enum replay does not read', (d: ContractDescription) => void (d.enums.MarkerKind!.MARKER_KIND_KICK = 9)],
  ])('passes a description that differs only in %s', (_, change) => {
    expect(differing(change)).toBeUndefined();
  });

  it.each([
    ['a field renamed', field('SensorFrame', 'pressure_pa', ['static_pressure_pa', 'f32', 36]), 'SENSOR_FRAME: sensors.pressure_pa is not in the log'],
    ['a field moved', field('SensorFrame', 'pressure_pa', ['pressure_pa', 'f32', 40]), 'SENSOR_FRAME: sensors.pressure_pa is at byte 40 in the log, 36 in the core'],
    ['a field of another kind', field('SensorFrame', 'pressure_pa', ['pressure_pa', 'u32', 36]), 'SENSOR_FRAME: sensors.pressure_pa is u32 in the log, f32 in the core'],
    ['a field of a nested struct', field('GpsFix', 'longitude_bam', ['longitude_bam', 'u32', 4]), 'SENSOR_FRAME: sensors.gps.longitude_bam is u32 in the log, i32 in the core'],
    ['a field with no set named', field('SensorFrame', 'fresh', ['fresh', 'u32', 60]), 'SENSOR_FRAME: sensors.fresh holds nothing named in the log, SensorFresh in the core'],
    ['a field holding another set', field('SensorFrame', 'fresh', ['fresh', 'u32', 60, 'FlightFlags']), 'SENSOR_FRAME: sensors.fresh holds FlightFlags in the log, SensorFresh in the core'],
    ['a flag bit renumbered', (d: ContractDescription) => void (d.flagSets.SensorFresh!.SENSOR_FRESH_GPS = 3), 'SENSOR_FRAME: sensors.fresh holds SensorFresh, whose values differ'],
    ['a flag removed', (d: ContractDescription) => void delete d.flagSets.SensorFresh!.SENSOR_FRESH_GPS, 'SENSOR_FRAME: sensors.fresh holds SensorFresh, whose values differ'],
    ['a flag added', (d: ContractDescription) => void (d.flagSets.SensorFresh!.SENSOR_FRESH_RANGE = 3), 'SENSOR_FRAME: sensors.fresh holds SensorFresh, whose values differ'],
    ['a flag set missing', (d: ContractDescription) => void delete d.flagSets.SensorFresh, 'SENSOR_FRAME: sensors.fresh holds SensorFresh, whose values differ'],
    ['an enum value renumbered', (d: ContractDescription) => void (d.enums.FlightMode!.FLIGHT_MODE_MISSION = 4), 'CONTROL_TARGET: mode holds FlightMode, whose values differ'],
    [
      'a field added, with the sizes it grows',
      (d: ContractDescription) => {
        d.structs.SensorFrame!.fields = [...d.structs.SensorFrame!.fields, ['range_m', 'f32', 64]];
        resized(d, 4, ['SensorFrame', 'TickInput'], 'MESSAGE_TYPE_SENSOR_FRAME');
      },
      'SENSOR_FRAME: sensors.range_m is in the log, not in the core',
    ],
    [
      'a field inserted, moving the ones after it',
      (d: ContractDescription) => {
        d.structs.SensorFrame!.fields = [
          ['gyro_rad_s', 'Vec3', 0],
          ['accel_m_s2', 'Vec3', 12],
          ['mag_ut', 'Vec3', 24],
          ['range_m', 'f32', 36],
          ['pressure_pa', 'f32', 40],
          ['gps', 'GpsFix', 44],
          ['fresh', 'u32', 64, 'SensorFresh'],
        ];
        resized(d, 4, ['SensorFrame', 'TickInput'], 'MESSAGE_TYPE_SENSOR_FRAME');
      },
      'SENSOR_FRAME: sensors.range_m is in the log, not in the core',
    ],
    [
      'a field removed, with the sizes it shrinks',
      (d: ContractDescription) => {
        field('ControlTarget', 'heading_rad')(d);
        resized(d, -4, ['ControlTarget'], 'MESSAGE_TYPE_CONTROL_TARGET');
      },
      'CONTROL_TARGET: heading_rad is not in the log',
    ],
    [
      'a field before any size',
      (d: ContractDescription) => {
        field('SensorFrame', 'fresh', ['fresh', 'i32', 60, 'SensorFresh'])(d);
        d.structs.GpsFix!.size = 24;
      },
      'SENSOR_FRAME: sensors.fresh is i32 in the log, u32 in the core',
    ],
    [
      'the innermost of the sizes',
      (d: ContractDescription) => {
        d.structs.GpsFix!.size = 24;
        resized(d, 4, ['SensorFrame', 'TickInput'], 'MESSAGE_TYPE_SENSOR_FRAME');
      },
      'SENSOR_FRAME: sensors.gps is 24 bytes in the log, 20 in the core',
    ],
    ['a struct of another size', (d: ContractDescription) => void (d.structs.GpsFix!.size = 24), 'SENSOR_FRAME: sensors.gps is 24 bytes in the log, 20 in the core'],
    ['a payload of another size', (d: ContractDescription) => void (d.structs.TickInput!.size = 76), 'SENSOR_FRAME: TickInput is 76 bytes in the log, 72 in the core'],
    ['a struct missing', (d: ContractDescription) => void delete d.structs.GpsFix, 'SENSOR_FRAME: the log has no struct GpsFix'],
    ['a message size', (d: ContractDescription) => void (d.messages.MESSAGE_TYPE_FLIGHT_OUTPUT!.size = 192), 'FLIGHT_OUTPUT: its size is 192 in the log, 188 in the core'],
    ['a payload struct renamed', renamed('FlightParams', 'Params', 'MESSAGE_TYPE_PARAMS', 'payload'), 'PARAMS: its payload is Params in the log, FlightParams in the core'],
    ['a message reserved', (d: ContractDescription) => void (d.messages.MESSAGE_TYPE_RESET = { id: 5, reserved: true }), 'RESET: its reserved is true in the log, undefined in the core'],
    ['an item struct renamed', renamed('Waypoint', 'Point', 'MESSAGE_TYPE_MISSION_LOAD', 'item'), 'MISSION_LOAD: its item is Point in the log, Waypoint in the core'],
    ['an item size', (d: ContractDescription) => void (d.messages.MESSAGE_TYPE_MISSION_LOAD!.itemSize = 16), 'MISSION_LOAD: its itemSize is 16 in the log, 12 in the core'],
    ['a message missing', (d: ContractDescription) => void delete d.messages.MESSAGE_TYPE_RESET, 'RESET: the log has no such message'],
    ['the most items', (d: ContractDescription) => void (d.messages.MESSAGE_TYPE_MISSION_LOAD!.maxItems = 16), 'MISSION_LOAD: its maxItems is 16 in the log, 32 in the core'],
    ['an item field', field('Waypoint', 'altitude_m', ['altitude_m', 'f32', 12]), 'MISSION_LOAD: altitude_m is at byte 12 in the log, 8 in the core'],
    ['a nested params struct', field('PidParams', 'kd'), 'PARAMS: roll_rate.kd is not in the log'],
  ])('names %s', (_, change, difference) => {
    expect(differing(change)).toBe(difference);
  });
});
