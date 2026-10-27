import {
  ARM_MODE_BENCH,
  CONTRACT_SCHEMA,
  FRAME_CRC_SIZE,
  FRAME_HEADER_SIZE,
  FRAME_SCHEMA_CHUNK_MAX,
  FrameParser,
  MESSAGES,
  MESSAGE_TYPE_ARM,
  MESSAGE_TYPE_DISARM,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_LOG,
  MESSAGE_TYPE_LOG_START,
  MESSAGE_TYPE_MARKER,
  MESSAGE_TYPE_PARAMS,
  MESSAGE_TYPE_RESET,
  MESSAGE_TYPE_SCHEMA,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SIM_TRUTH,
  decodeMessage,
  encodeMessage,
  type Message,
} from '@dronelab/protocol';
import { createRng } from '@dronelab/sim-sensors';
import { describe, expect, it } from 'vitest';

import { DESCRIPTION_BYTES, HEADER_INTERVAL_US, LogWriter, headerMessages, readLog, type LogModel, type ReadLogResult } from '../src';
import {
  DT_US,
  bytesOf,
  concat,
  flipped,
  framesOf,
  logStart,
  rawFrame,
  rearranged,
  sample,
  simLog,
  simMessages,
  simTruth,
  tickInput,
  tickOutput,
  writeLog,
  type ParsedFrame,
  type Timed,
} from './logs';

function read(bytes: Uint8Array): Extract<ReadLogResult, { ok: true }> {
  const result = readLog(bytes);
  if (!result.ok) throw new Error(result.reason);
  return result;
}

function ticksOf(model: LogModel) {
  return Array.from({ length: model.tickCount }, (_, i) => model.tick(i));
}

function messagesOf(model: LogModel): Message[] {
  return Array.from({ length: model.frameCount }, (_, i) => {
    const f = model.frame(i);
    return decodeMessage(f.type, model.bytes.subarray(f.offset + FRAME_HEADER_SIZE, f.offset + f.size - FRAME_CRC_SIZE));
  });
}

// What a writer's log holds: the header before the first frame, a copy before the first frame at or
// past each mark, one at the end.
function expectedMessages(messages: readonly Timed[], intervalUs = HEADER_INTERVAL_US): Message[] {
  const header = headerMessages(logStart());
  const out: Message[] = [];
  let next: number | undefined;
  for (const { message, timeUs } of messages) {
    if (next === undefined || timeUs >= next) {
      out.push(...header);
      next = (next ?? timeUs) + intervalUs;
      while (next <= timeUs) next += intervalUs;
    }
    out.push(message);
  }
  return [...out, ...header];
}

const clean = (headers: number) => ({
  frames: expect.any(Number) as number,
  skippedBytes: 0,
  badVersion: 0,
  badLength: 0,
  badCrc: 0,
  truncatedBytes: 0,
  damagedTailBytes: 0,
  wrongLength: 0,
  unknownType: 0,
  reserved: {},
  duplicates: 0,
  repeats: 0,
  gaps: [],
  lostFrames: 0,
  headers,
  headerMismatches: 0,
  restarts: 0,
  timestampStepsBack: 0,
  lostTicks: 0,
  tickRepeats: 0,
  orphanOutputs: 0,
  heldDropped: 0,
  contract: { missingFields: [], unknownFields: [], changedFields: [], unreadMessages: {}, unknownValues: {}, unknownBits: {} },
});

const TICK_TYPES: readonly number[] = [MESSAGE_TYPE_SENSOR_FRAME, MESSAGE_TYPE_FLIGHT_OUTPUT, MESSAGE_TYPE_SIM_TRUTH];

function tickOf(bytes: Uint8Array, frame: ParsedFrame): number | undefined {
  return TICK_TYPES.includes(frame.type) ? new DataView(bytes.buffer, bytes.byteOffset + frame.offset + FRAME_HEADER_SIZE, 4).getUint32(0, true) : undefined;
}

describe('LogWriter and readLog', () => {
  it('give back every message exactly, with a clean report', () => {
    const messages: Timed[] = [
      ...simMessages({ ticks: 40, targetChanges: [17] }),
      { message: { type: MESSAGE_TYPE_MARKER, payload: { tick: 40, kind: 1, deltaBodyRateRadS: { x: Math.fround(0.5), y: 0, z: Math.fround(-1.25) } } }, timeUs: 40 * DT_US },
      { message: { type: MESSAGE_TYPE_RESET }, timeUs: 40 * DT_US },
    ];
    const { model, report } = read(writeLog(messages));
    const expected = expectedMessages(messages);
    expect(messagesOf(model)).toEqual(expected);
    expect(report).toEqual({ ...clean(2), frames: expected.length });
    expect(model.start).toEqual(logStart());
    expect(ticksOf(model)).toEqual(
      Array.from({ length: 40 }, (_, tick) => ({
        ...tickInput(tick),
        timeUs: tick * DT_US,
        output: tickOutput(tick).output,
        truth: simTruth(tick),
        target: sample('ControlTarget', (tick >= 17 ? 17 : 0) + 5),
      })),
    );
  });

  it('keep the change lists with the update each comes before', () => {
    const messages = simMessages({ ticks: 30, targetChanges: [12] });
    const { model } = read(writeLog([...messages, { message: { type: MESSAGE_TYPE_RESET }, timeUs: 30 * DT_US }]));
    expect(model.params.map((c) => c.tick)).toEqual([0]);
    expect(model.resets.map((c) => c.tick)).toEqual([0, 30]);
    expect(model.missions.map((c) => [c.tick, c.value.waypoints.length, c.value.current])).toEqual([[0, 2, 0]]);
    expect(model.targets.map((c) => c.tick)).toEqual([0, 12]);
    expect(model.tick(11).target).toEqual(model.targets[0]!.value);
    expect(model.tick(12).target).toEqual(model.targets[1]!.value);
    expect(model.targets[1]!.timeUs).toBe(12 * DT_US);
    const untimed = read(writeLog([{ message: { type: MESSAGE_TYPE_PARAMS, payload: sample('FlightParams', 1) }, timeUs: 0 }])).model;
    expect(untimed.params.map((c) => c.tick)).toEqual([0]);
  });

  it('chunk the description under the limit, and the chunks reassemble to CONTRACT_SCHEMA', () => {
    const chunks = headerMessages(logStart()).slice(1) as Extract<Message, { type: typeof MESSAGE_TYPE_SCHEMA }>[];
    expect(chunks.length).toBe(Math.ceil(DESCRIPTION_BYTES.length / FRAME_SCHEMA_CHUNK_MAX));
    chunks.forEach((chunk, i) => {
      expect(chunk.items.length).toBeLessThanOrEqual(FRAME_SCHEMA_CHUNK_MAX);
      if (i < chunks.length - 1) expect(chunk.items.length).toBe(FRAME_SCHEMA_CHUNK_MAX);
      expect(chunk.payload).toEqual({ offset: i * FRAME_SCHEMA_CHUNK_MAX, totalLength: DESCRIPTION_BYTES.length });
    });
    expect(new TextDecoder().decode(concat(...chunks.map((c) => c.items)))).toBe(CONTRACT_SCHEMA);
    expect(read(simLog({ ticks: 3 })).model.description).toBe(CONTRACT_SCHEMA);
  });

  it('refuses a frame time that steps back or is not whole, and appending once closed', () => {
    const writer = new LogWriter(logStart());
    writer.append({ type: MESSAGE_TYPE_RESET }, 5);
    expect(() => writer.append({ type: MESSAGE_TYPE_RESET }, 4)).toThrow(/not before 5/);
    expect(() => writer.append({ type: MESSAGE_TYPE_RESET }, 5.5)).toThrow(/whole number/);
    writer.close();
    expect(() => writer.append({ type: MESSAGE_TYPE_RESET }, 6)).toThrow(/closed/);
    expect(() => new LogWriter(logStart(), 0)).toThrow(/positive/);
    expect(() => new LogWriter(logStart(), Infinity)).toThrow(/finite/);
    expect(() => new LogWriter(logStart(), 1)).not.toThrow();
  });

  it('write one header copy for a frame past several interval marks, and the next at the first frame past the mark after it', () => {
    const times = [0, 35_000_000, 35_002_000, 35_004_000, 39_999_999, 40_000_000, 40_002_000];
    const bytes = writeLog(times.map((timeUs) => ({ message: { type: MESSAGE_TYPE_RESET }, timeUs })));
    expect(framesOf(bytes).filter((f) => f.type === MESSAGE_TYPE_LOG_START).map((f) => f.timestampUs)).toEqual([0, 35_000_000, 40_000_000, 40_002_000]);
  });

  it('returns the same bytes when closed again', () => {
    const writer = new LogWriter(logStart());
    writer.append({ type: MESSAGE_TYPE_RESET }, 5);
    const bytes = writer.close();
    expect(writer.close()).toBe(bytes);
  });

  it('writes a header and its copy for a log with no frames', () => {
    const { model } = read(new LogWriter(logStart()).close());
    expect(model.frameCount).toBe(2 * headerMessages(logStart()).length);
    expect(model.tickCount).toBe(0);
  });
});

describe('readLog refuses', () => {
  it('a log with no intact LOG_START in any header copy, and a JSON file, as not a log', () => {
    const bytes = simLog({ ticks: 5 });
    const damaged = framesOf(bytes)
      .filter((f) => f.type === MESSAGE_TYPE_LOG_START)
      .reduce((b, f) => flipped(b, f.offset + FRAME_HEADER_SIZE + 3), bytes);
    expect(readLog(damaged)).toEqual({ ok: false, reason: 'not a log: no intact LOG_START in any header copy' });
    expect(readLog(new TextEncoder().encode('{"version":2,"samples":[]}'))).toEqual({ ok: false, reason: 'not a log: no intact LOG_START in any header copy' });
    expect(readLog(new Uint8Array())).toMatchObject({ ok: false });
  });

  it('a newer format version, by number', () => {
    expect(readLog(simLog({ ticks: 2, start: logStart({ formatVersion: 2 }) }))).toEqual({ ok: false, reason: "log format version 2 is newer than this reader's 1" });
    expect(readLog(simLog({ ticks: 2, start: logStart({ formatVersion: 0 }) }))).toEqual({ ok: false, reason: 'log format version 0 is unknown' });
  });
});

describe('the report', () => {
  const bytes = simLog({ ticks: 600, targetChanges: [100, 400] });
  const frames = framesOf(bytes);
  const reference = read(bytes);

  it.each([1, 2, 3, 5, 8])('loses at most %i frames to %i corrupted bytes, and accounts for each', (k) => {
    for (let seed = 1; seed <= 40; seed++) {
      const rng = createRng(seed * 100 + k);
      const damaged = bytes.slice();
      const hit = new Set<number>();
      for (let n = 0; n < k; n++) {
        const at = rng.uint32() % bytes.length;
        damaged[at]! ^= 1 + (rng.uint32() % 255);
        hit.add(frames.findIndex((f) => at >= f.offset && at < f.offset + f.size));
      }
      const result = readLog(damaged);
      const intactStarts = frames.filter((f, i) => f.type === MESSAGE_TYPE_LOG_START && !hit.has(i));
      if (!result.ok) {
        expect(intactStarts).toEqual([]);
        continue;
      }
      let last = frames.length - 1;
      while (hit.has(last)) last--;
      const lostBefore = [...hit].filter((i) => i < last).length;
      const tail = [...hit].filter((i) => i > last).reduce((n, i) => n + frames[i]!.size, 0);
      expect(hit.size).toBeLessThanOrEqual(k);
      expect(result.report.lostFrames).toBe(lostBefore);
      expect(result.report.gaps.reduce((n, g) => n + g.lost, 0)).toBe(lostBefore);
      expect(result.report.damagedTailBytes).toBe(tail);
      expect(result.model.frameCount).toBe(frames.length - hit.size);
    }
  });

  it('loses only the frame for a flipped bit in the first LOG_START, and reads every frame before the copy with it', () => {
    const { model, report } = read(flipped(bytes, FRAME_HEADER_SIZE + 9));
    expect(report.gaps).toEqual([{ sequence: 1, lost: 1 }]);
    expect(report.badCrc).toBe(1);
    expect(model.start).toEqual(logStart());
    expect(ticksOf(model)).toEqual(ticksOf(reference.model));
    expect(model.params.map(({ tick, value }) => ({ tick, value }))).toEqual(reference.model.params.map(({ tick, value }) => ({ tick, value })));
  });

  it('reads a log shorter than an interval from the copy at its end', () => {
    const short = simLog({ ticks: 50 });
    const { model, report } = read(flipped(short, FRAME_HEADER_SIZE + 9));
    expect(report.gaps).toEqual([{ sequence: 1, lost: 1 }]);
    expect(report.headers).toBe(1);
    expect(model.tickCount).toBe(50);
    expect(ticksOf(model)).toEqual(ticksOf(read(short).model));
  });

  it('loses only the frame for a flipped bit in a SCHEMA chunk, and still has the description', () => {
    const chunk = frames.findIndex((f) => f.type === MESSAGE_TYPE_SCHEMA) + 2;
    const { model, report } = read(flipped(bytes, frames[chunk]!.offset + 40));
    expect(report.gaps).toEqual([{ sequence: chunk + 1, lost: 1 }]);
    expect(model.description).toBe(CONTRACT_SCHEMA);
    expect(ticksOf(model)).toEqual(ticksOf(reference.model));
  });

  it('has no description when a chunk of it is lost from every header copy, and reads the rest', () => {
    let sinceStart = 0;
    const lost = rearranged(bytes, (fs) =>
      fs.filter((f) => {
        sinceStart = f.type === MESSAGE_TYPE_LOG_START ? 0 : sinceStart + 1;
        return !(f.type === MESSAGE_TYPE_SCHEMA && sinceStart === 3);
      }),
    );
    const { model, report } = read(lost);
    expect(report.lostFrames).toBe(frames.filter((f) => f.type === MESSAGE_TYPE_LOG_START).length);
    expect(model.description).toBeUndefined();
    expect(ticksOf(model)).toEqual(ticksOf(reference.model));
  });

  it("counts the frame layer's faults as the frame parser does", () => {
    const damaged = bytes.slice();
    damaged[frames[5]!.offset + 2] = 0x7f;
    new DataView(damaged.buffer).setUint16(frames[9]!.offset + 4, 2000, true);
    damaged[frames[13]!.offset + FRAME_HEADER_SIZE + 1]! ^= 0x10;
    const cut = damaged.subarray(0, frames.at(-1)!.offset + 9);
    const parser = new FrameParser();
    parser.push(cut);
    parser.finish();
    while (parser.next());
    const { frames: count, ...faults } = parser.counters;
    expect(faults).toEqual({ skippedBytes: frames[5]!.size + frames[9]!.size + frames[13]!.size, badVersion: 1, badLength: 1, badCrc: 1, truncatedBytes: 9 });
    const { report } = read(cut);
    expect(report).toMatchObject({ frames: count, ...faults, damagedTailBytes: 9, lostFrames: 3 });
  });

  it('finds the only intact LOG_START behind a damaged length that runs past the end of a cut log', () => {
    const short = simLog({ ticks: 50 });
    const shortFrames = framesOf(short);
    const end = shortFrames.map((f) => f.type).lastIndexOf(MESSAGE_TYPE_LOG_START);
    const cut = flipped(short, FRAME_HEADER_SIZE + 9).slice(0, shortFrames[end]!.offset + shortFrames[end]!.size);
    new DataView(cut.buffer).setUint16(shortFrames[end - 1]!.offset + 4, 1000, true);
    const { model, report } = read(cut);
    expect(model.start).toEqual(logStart());
    expect(report.headers).toBe(1);
    expect(model.tickCount).toBe(50);
  });

  it('shows a lost SENSOR_FRAME as a tick gap, and reports the FLIGHT_OUTPUT without its input', () => {
    const lost = frames.findIndex((f, i) => f.type === MESSAGE_TYPE_SENSOR_FRAME && i > 200);
    const { model, report } = read(rearranged(bytes, (fs) => fs.filter((_, i) => i !== lost)));
    expect(report.gaps).toEqual([{ sequence: lost + 1, lost: 1 }]);
    expect(report.lostTicks).toBe(1);
    expect(report.orphanOutputs).toBe(1);
    const tick = model.frame(lost).tick!;
    const view = model.tick(model.indexOfTick(tick));
    expect(view.sensors).toBeUndefined();
    expect(view.output).toEqual(tickOutput(tick).output);
    expect(model.tickCount).toBe(600);
  });

  it('drops and counts a known type of the wrong length with a valid CRC, which shows as a gap', () => {
    const at = frames.findIndex((f, i) => f.type === MESSAGE_TYPE_FLIGHT_OUTPUT && i > 300);
    const f = frames[at]!;
    const long = rawFrame(f.type, f.sequence, f.timestampUs, new Uint8Array(f.size - FRAME_HEADER_SIZE - FRAME_CRC_SIZE + 4));
    const result = read(concat(bytes.subarray(0, f.offset), long, bytes.subarray(f.offset + f.size)));
    expect(result.report.wrongLength).toBe(1);
    expect(result.report.gaps).toEqual([{ sequence: f.sequence + 1, lost: 1 }]);
    expect(result.model.frame(at).status).toBe('wrongLength');
    expect(result.model.tick(result.model.indexOfTick(result.model.frame(at - 1).tick!)).output).toBeUndefined();
  });

  it('drops a LOG_START too short to read, and reads the log', () => {
    const result = readLog(concat(rawFrame(MESSAGE_TYPE_LOG_START, 0, 0, new Uint8Array(10)), bytes));
    expect(result.ok && result.report.wrongLength).toBe(1);
    expect(result.ok && result.model.tickCount).toBe(600);
  });

  it('counts an unknown type and skips it', () => {
    const result = read(concat(bytes, rawFrame(0x7f, frames.length, 0, Uint8Array.of(1, 2, 3))));
    expect(result.report.unknownType).toBe(1);
    expect(result.model.frame(frames.length).status).toBe('unknown');
    expect(result.report.damagedTailBytes).toBe(FRAME_HEADER_SIZE + 3 + FRAME_CRC_SIZE);
  });

  it('counts a frame of the wrong length after the last intact one in the damaged tail', () => {
    const { report } = read(concat(bytes, rawFrame(MESSAGE_TYPE_FLIGHT_OUTPUT, frames.length, 0, new Uint8Array(3))));
    expect(report.wrongLength).toBe(1);
    expect(report.damagedTailBytes).toBe(FRAME_HEADER_SIZE + 3 + FRAME_CRC_SIZE);
  });

  it.each([false, true])('reports and skips a SENSOR_FRAME whose tick repeats or steps back (after a RESET: %s)', (reset) => {
    const messages: Timed[] = simMessages({ ticks: 3 });
    const at = 3 * DT_US;
    if (reset) messages.push({ message: { type: MESSAGE_TYPE_RESET }, timeUs: at });
    for (const tick of [2, 1, 3]) {
      messages.push({ message: { type: MESSAGE_TYPE_SENSOR_FRAME, payload: tickInput(tick) }, timeUs: at });
      messages.push({ message: { type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload: tickOutput(tick) }, timeUs: at });
    }
    const { model, report } = read(writeLog(messages));
    expect(report.tickRepeats).toBe(4);
    expect(Array.from({ length: model.frameCount }, (_, i) => model.frame(i).status).filter((status) => status === 'tickSkipped').length).toBe(4);
    expect(report.lostTicks).toBe(0);
    expect(ticksOf(model).map((t) => t.tick)).toEqual([0, 1, 2, 3]);
    expect(model.tick(2).output).toEqual(tickOutput(2).output);
    expect(model.resets.length).toBe(reset ? 2 : 1);
  });

  it('skips a second output or truth for one tick, and one naming an earlier tick', () => {
    const messages: Timed[] = simMessages({ ticks: 3 });
    const at = 3 * DT_US;
    messages.push({ message: { type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload: tickOutput(2, 9) }, timeUs: at });
    messages.push({ message: { type: MESSAGE_TYPE_SIM_TRUTH, payload: simTruth(2) }, timeUs: at });
    messages.push({ message: { type: MESSAGE_TYPE_SIM_TRUTH, payload: simTruth(1) }, timeUs: at });
    const { model, report } = read(writeLog(messages));
    expect(report.tickRepeats).toBe(3);
    expect(model.tick(2).output).toEqual(tickOutput(2).output);
  });

  it('takes a truth before its tick input as that tick, and counts no orphan output for it', () => {
    const messages: Timed[] = simMessages({ ticks: 1 });
    messages.push({ message: { type: MESSAGE_TYPE_SIM_TRUTH, payload: simTruth(1) }, timeUs: DT_US });
    messages.push({ message: { type: MESSAGE_TYPE_SENSOR_FRAME, payload: tickInput(1) }, timeUs: DT_US });
    messages.push({ message: { type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload: tickOutput(1) }, timeUs: DT_US });
    const { model, report } = read(writeLog(messages));
    expect(report.orphanOutputs).toBe(0);
    expect(report.tickRepeats).toBe(0);
    expect(model.tick(1)).toMatchObject({ tick: 1, sensors: tickInput(1).sensors, truth: simTruth(1), output: tickOutput(1).output });
  });

  it('checks each header copy against the header', () => {
    const copy = encodeMessage({ type: MESSAGE_TYPE_LOG_START, payload: logStart({ scenarioHash: 7 }) });
    const { report } = read(concat(simLog({ ticks: 2 }), rawFrame(MESSAGE_TYPE_LOG_START, 1000, 4000, copy)));
    expect(report.headers).toBe(3);
    expect(report.headerMismatches).toBe(1);
    expect(report.gaps.at(-1)).toEqual({ sequence: 1000, lost: expect.any(Number) as number });
  });
});

describe('the sequence', () => {
  const bytes = simLog({ ticks: 60 });
  const reference = read(bytes);

  it('skips a duplicated frame and counts it as a duplicate, not a gap', () => {
    const { model, report } = read(rearranged(bytes, (fs) => fs.flatMap((f, i) => (i === 50 ? [f, f] : [f]))));
    expect(report.duplicates).toBe(1);
    expect(report.gaps).toEqual([]);
    expect(model.frame(51).status).toBe('duplicate');
    expect(ticksOf(model)).toEqual(ticksOf(reference.model));
  });

  it('skips a repeated stretch and counts nothing in it twice', () => {
    const { model, report } = read(rearranged(bytes, (fs) => [...fs.slice(0, 60), ...fs.slice(40, 60), ...fs.slice(60)]));
    // Its last frame is the highest sequence again: a step of 0.
    expect([report.repeats, report.duplicates]).toEqual([19, 1]);
    expect(report.gaps).toEqual([]);
    expect(report.lostTicks).toBe(0);
    expect(report.tickRepeats).toBe(0);
    expect(ticksOf(model)).toEqual(ticksOf(reference.model));
  });

  it('reads the stretch from the first LOG_START through frame k, repeated, as a duplicate, not a new segment', () => {
    const { model, report } = read(rearranged(bytes, (fs) => [...fs.slice(0, 30), ...fs.slice(0, 30), ...fs.slice(30)]));
    expect(report.restarts).toBe(0);
    expect([report.repeats, report.duplicates]).toEqual([29, 1]);
    expect(report.headers).toBe(2);
    expect(ticksOf(model)).toEqual(ticksOf(reference.model));
  });

  it('reads a header copy in order as a copy, not a segment', () => {
    const { report } = read(simLog({ ticks: 12_500 }));
    expect(report.headers).toBe(4);
    expect(report.restarts).toBe(0);
  });

  it('counts a lost first frame as a gap of one', () => {
    expect(read(rearranged(bytes, (fs) => fs.slice(1))).report.gaps).toEqual([{ sequence: 1, lost: 1 }]);
  });
});

describe('segments', () => {
  const a = simLog({ ticks: 40 });
  const b = simLog({ ticks: 25, start: logStart({ sessionId: 0xb0b }), outputSeed: 3 });

  it('start at a LOG_START of another session, and the report counts them', () => {
    const both = read(concat(a, b, simLog({ ticks: 5, start: logStart({ sessionId: 0xc0c }) }), a));
    const alone = read(a);
    expect(both.report).toEqual({ ...alone.report, restarts: 3 });
    expect(ticksOf(both.model)).toEqual(ticksOf(alone.model));
    expect(both.model.bytes).toEqual(a);
  });

  it('cover the first segment alone in the chunks', () => {
    const chunks = read(concat(a, b)).model.chunks();
    expect(concat(...chunks.map((c) => c.bytes))).toEqual(a);
  });
});

describe('reserved frames', () => {
  it('are counted by name, and ARM and DISARM, decoded, kept as markers', () => {
    const bytes = writeLog([...simMessages({ ticks: 3 }), { message: { type: MESSAGE_TYPE_ARM, payload: { mode: ARM_MODE_BENCH } }, timeUs: 6000 }, { message: { type: MESSAGE_TYPE_DISARM }, timeUs: 8000 }]);
    const n = framesOf(bytes).length;
    const { model, report } = read(concat(bytes, rawFrame(MESSAGE_TYPE_LOG, n, 9000, Uint8Array.of(1))));
    expect(report.reserved).toEqual({ MESSAGE_TYPE_LOG: 1 });
    expect(report.gaps).toEqual([]);
    expect(model.markers).toEqual([
      { timeUs: 6000, kind: 'arm' },
      { timeUs: 8000, kind: 'disarm' },
    ]);
    expect(model.frame(n).status).toBe('reserved');
  });
});

describe('the frame index', () => {
  const bytes = simLog({ ticks: 10 });
  const frames = framesOf(bytes);

  it('holds every frame where it is, with its status, time, tick and the frames lost before it', () => {
    const { model } = read(bytes);
    expect(Array.from({ length: model.frameCount }, (_, i) => model.frame(i))).toEqual(
      frames.map((f) => ({ ...f, ownType: f.type, status: 'accepted', timeUs: f.timestampUs, lostBefore: 0, ...(TICK_TYPES.includes(f.type) ? { tick: tickOf(bytes, f) } : {}) })),
    );
    expect(model.frame(frames.findIndex((f) => f.type === MESSAGE_TYPE_SENSOR_FRAME)).tick).toBe(0);
  });

  it('marks the frame after a lost one, and a duplicate, which has no time or tick', () => {
    const lost = 20;
    const dup = frames.findIndex((f, i) => i > 25 && f.type === MESSAGE_TYPE_SENSOR_FRAME);
    const { model } = read(rearranged(bytes, (fs) => fs.flatMap((f, i) => (i === lost ? [] : i === dup ? [f, f] : [f]))));
    expect(model.frame(lost)).toMatchObject({ sequence: lost + 1, lostBefore: 1 });
    const original = model.frame(dup - 1);
    expect(original.tick).toBeDefined();
    expect(model.frame(dup)).toEqual({
      offset: original.offset + original.size,
      size: original.size,
      type: original.type,
      ownType: original.type,
      sequence: original.sequence,
      timestampUs: original.timestampUs,
      status: 'duplicate',
      lostBefore: 0,
    });
  });

  it('refuses a frame or a tick view out of range', () => {
    const { model } = read(bytes);
    for (const index of [-1, model.frameCount]) expect(() => model.frame(index)).toThrow(RangeError);
    for (const index of [-1, model.tickCount]) expect(() => model.tick(index)).toThrow(RangeError);
  });

  it('finds the view of a tick, and none for a tick the log lacks', () => {
    const { model } = read(rearranged(bytes, (fs) => fs.filter((f) => tickOf(bytes, f) !== 4)));
    const ticks = ticksOf(model).map((t) => t.tick);
    expect(ticks).toEqual([0, 1, 2, 3, 5, 6, 7, 8, 9]);
    expect(ticks.map((tick) => model.indexOfTick(tick))).toEqual(ticks.map((_, i) => i));
    expect([4, -1, 10].map((tick) => model.indexOfTick(tick))).toEqual([-1, -1, -1]);
  });
});

describe('chunks', () => {
  it('give one chunk a frame with the bytes before it, at its time, and a last one for the bytes after', () => {
    const bytes = simLog({ ticks: 10 });
    const frames = framesOf(bytes);
    const garbage = Uint8Array.of(0xf5, 1, 2, 3);
    const { model } = read(concat(bytes.subarray(0, frames[20]!.offset), garbage, bytes.subarray(frames[20]!.offset), garbage));
    const chunks = model.chunks();
    expect(chunks.length).toBe(frames.length + 1);
    expect(chunks[20]!.bytes).toEqual(concat(garbage, bytesOf(bytes, frames[20]!)));
    expect(chunks[20]!.timeUs).toBe(frames[20]!.timestampUs);
    expect(chunks.at(-1)).toEqual({ timeUs: frames.at(-1)!.timestampUs, bytes: garbage });
    expect(read(bytes).model.chunks().length).toBe(frames.length);
  });

  it('give the frames before the first with a time of its own that time, and 0 when none has one', () => {
    const bytes = simLog({ ticks: 3, startUs: 7000 });
    const { model } = read(concat(rawFrame(MESSAGE_TYPE_FLIGHT_OUTPUT, 0, 900_000, new Uint8Array(3)), bytes));
    expect(model.frame(0).status).toBe('wrongLength');
    expect(model.chunks().map((c) => c.timeUs)).toEqual([7000, ...framesOf(bytes).map((f) => f.timestampUs)]);
    // At a file start the highest sequence is 2^32 − 1, so a LOG_START numbered that is a duplicate,
    // unless it is the first frame: the file then starts mid-session there.
    const wrong = rawFrame(MESSAGE_TYPE_FLIGHT_OUTPUT, 0, 900_000, new Uint8Array(3));
    const untimed = read(concat(wrong, rawFrame(MESSAGE_TYPE_LOG_START, 2 ** 32 - 1, 5000, encodeMessage({ type: MESSAGE_TYPE_LOG_START, payload: logStart() })))).model;
    expect(untimed.frame(1).status).toBe('duplicate');
    expect(untimed.chunks().map((c) => c.timeUs)).toEqual([0, 0]);
  });

  it('give a frame without a time of its own the time before it, even when that is 0', () => {
    const bytes = simLog({ ticks: 3 });
    const first = framesOf(bytes)[0]!;
    const { model } = read(concat(bytesOf(bytes, first), rawFrame(MESSAGE_TYPE_FLIGHT_OUTPUT, 1, 5000, new Uint8Array(3)), bytes.subarray(first.size)));
    expect(model.frame(1).status).toBe('wrongLength');
    expect(model.chunks()[1]!.timeUs).toBe(0);
  });

  it('give a frame whose timestamp steps back the time before it, and the step is reported', () => {
    const bytes = simLog({ ticks: 10 });
    const frames = framesOf(bytes);
    const at = frames.findIndex((f) => f.type === MESSAGE_TYPE_SENSOR_FRAME && f.timestampUs === 6 * DT_US);
    const f = frames[at]!;
    const payload = encodeMessage({ type: MESSAGE_TYPE_SENSOR_FRAME, payload: tickInput(6) });
    const back = rawFrame(f.type, f.sequence, 1 * DT_US, payload);
    const { model, report } = read(concat(bytes.subarray(0, f.offset), back, bytes.subarray(f.offset + f.size)));
    expect(report.timestampStepsBack).toBe(1);
    const chunks = model.chunks();
    expect(chunks[at]!.timeUs).toBe(chunks[at - 1]!.timeUs);
    expect(chunks.every((c, i) => i === 0 || c.timeUs >= chunks[i - 1]!.timeUs)).toBe(true);
    expect(model.tick(6).timeUs).toBe(5 * DT_US);
  });
});

describe('timestamps', () => {
  it('unwrap monotonic across 2^32 µs', () => {
    const startUs = 2 ** 32 - 5 * DT_US;
    const { model, report } = read(writeLog(simMessages({ ticks: 12, startUs })));
    expect(report.timestampStepsBack).toBe(0);
    expect(ticksOf(model).map((t) => t.timeUs)).toEqual(Array.from({ length: 12 }, (_, i) => startUs + i * DT_US));
    expect(model.frame(model.frameCount - 1).timestampUs).toBe(startUs + 11 * DT_US - 2 ** 32);
  });
});

describe('size', () => {
  const headerBytes = (n: number) => FRAME_HEADER_SIZE + FRAME_CRC_SIZE + n;
  const size = (type: number) => MESSAGES.find((m) => m.type === type)!.size;
  const headerSize = headerBytes(size(MESSAGE_TYPE_LOG_START)) + Math.ceil(DESCRIPTION_BYTES.length / FRAME_SCHEMA_CHUNK_MAX) * headerBytes(size(MESSAGE_TYPE_SCHEMA)) + DESCRIPTION_BYTES.length;

  it('is 390 bytes a tick between header copies with no target change, from the generated sizes', () => {
    const perTick = [MESSAGE_TYPE_SENSOR_FRAME, MESSAGE_TYPE_FLIGHT_OUTPUT, MESSAGE_TYPE_SIM_TRUTH].reduce((n, t) => n + headerBytes(size(t)), 0);
    expect(perTick).toBe(390);
    expect(simLog({ ticks: 1001 }).length - simLog({ ticks: 1 }).length).toBe(1000 * 390);
  });

  it('pins the header', () => {
    expect(headerSize).toBe(70 + 11 * 26 + DESCRIPTION_BYTES.length);
    expect(headerMessages(logStart()).reduce((n, m) => n + headerBytes(encodeMessage(m).length), 0)).toBe(headerSize);
    expect(new LogWriter(logStart()).close().length).toBe(2 * headerSize);
  });

  it('holds the header at 0 s, 10 s, 20 s and the end of a 25 s log', () => {
    const { model } = read(simLog({ ticks: 12_501 }));
    const starts = Array.from({ length: model.frameCount }, (_, i) => model.frame(i)).filter((f) => f.type === MESSAGE_TYPE_LOG_START);
    expect(starts.map((f) => f.timeUs)).toEqual([0, 10_000_000, 20_000_000, 25_000_000]);
    const copy = Array.from({ length: model.frameCount }, (_, i) => model.frame(i)).filter((f) => f.timeUs === 10_000_000 && f.type !== MESSAGE_TYPE_SENSOR_FRAME);
    expect(copy.slice(0, 1 + 11).reduce((n, f) => n + f.size, 0)).toBe(headerSize);
  });
});
