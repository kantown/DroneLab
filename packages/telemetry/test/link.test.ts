import {
  ARM_MODE_BENCH,
  FRAME_CRC_SIZE,
  FRAME_HEADER_SIZE,
  MESSAGES,
  MESSAGE_TYPE_ARM,
  MESSAGE_TYPE_DEVICE_INFO,
  MESSAGE_TYPE_DIAG_STATUS,
  MESSAGE_TYPE_DISARM,
  MESSAGE_TYPE_ERROR,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_HEADER_REQUEST,
  MESSAGE_TYPE_HEARTBEAT,
  MESSAGE_TYPE_HIL_STATUS,
  MESSAGE_TYPE_HIL_TICK,
  MESSAGE_TYPE_I2C_SCAN,
  MESSAGE_TYPE_I2C_SCAN_RESULT,
  MESSAGE_TYPE_IMU_SAMPLE,
  MESSAGE_TYPE_IMU_STREAM,
  MESSAGE_TYPE_LED_SET,
  MESSAGE_TYPE_LOG,
  MESSAGE_TYPE_LOG_START,
  MESSAGE_TYPE_MARKER,
  MESSAGE_TYPE_RESET,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SERVO_SET,
  MESSAGE_TYPE_SIM_TRUTH,
  encodeFrame,
  encodeMessage,
  type Marker,
  type Message,
} from '@dronelab/protocol';
import { createRng } from '@dronelab/sim-sensors';
import { describe, expect, it } from 'vitest';

import { Link, MockTransport, ReplayTransport, TelemetryModel, readLog, type ByteListener, type ByteSource, type LinkOptions, type LogModel, type LogReport, type ReadLogResult, type TimedChunk, type TickView } from '../src';
import { DT_US, bytesOf, concat, flipped, framesOf, logStart, rawFrame, rearranged, sample, simLog, simMessages, tickInput, tickOutput, writeLog, type ParsedFrame, type Timed } from './logs';

function read(bytes: Uint8Array): Extract<ReadLogResult, { ok: true }> {
  const result = readLog(bytes);
  if (!result.ok) throw new Error(result.reason);
  return result;
}

function ticksOf(model: LogModel): TickView[] {
  return Array.from({ length: model.tickCount }, (_, i) => model.tick(i));
}

interface Played {
  replay: ReplayTransport;
  link: Link;
  telemetry: TelemetryModel;
}

function player(chunks: readonly TimedChunk[], options: LinkOptions): Played {
  const replay = new ReplayTransport(chunks);
  const link = new Link(replay, options);
  return { replay, link, telemetry: new TelemetryModel(link) };
}

function playThrough(chunks: readonly TimedChunk[], options: LinkOptions): Played {
  const played = player(chunks, options);
  played.replay.seek(played.replay.endUs);
  return played;
}

// What a straight play of a log's chunks reports for those after t, where playback resumes after a
// seek to t: what it reports in all, less what it has reported before them.
function reportAfter(model: LogModel, t: number): LogReport {
  const chunks = model.chunks();
  const from = chunks.findIndex((c) => c.timeUs > t);
  const all = playThrough(chunks, { log: model }).link.report;
  const { source, link } = hand({ log: model });
  for (const chunk of chunks.slice(0, from < 0 ? chunks.length : from)) source.bytes(chunk.bytes);
  const before = link.report;
  const counts = Object.fromEntries(Object.entries(all).map(([key, value]) => [key, typeof value === 'number' ? value - (before[key as keyof LogReport] as number) : value]));
  const reserved = Object.entries(all.reserved)
    .map(([name, n]) => [name, n - (before.reserved[name] ?? 0)] as const)
    .filter(([, n]) => n > 0);
  return { ...(counts as unknown as LogReport), gaps: all.gaps.slice(before.gaps.length), reserved: Object.fromEntries(reserved) };
}

// Sends bytes in pieces on a fault-free line, to a link at the far end.
function feed(pieces: readonly Uint8Array[], options: ConstructorParameters<typeof Link>[1] = {}) {
  const [a, b] = MockTransport.pair();
  const link = new Link(b, options);
  const telemetry = new TelemetryModel(link);
  for (const piece of pieces) a.send(piece);
  a.close();
  return { link, telemetry };
}

// A source the test drives by hand.
class HandSource implements ByteSource {
  private listener: ByteListener | undefined;

  listen(listener: ByteListener): () => void {
    this.listener = listener;
    return () => {
      this.listener = undefined;
    };
  }

  bytes(bytes: Uint8Array) {
    this.listener?.onBytes?.(bytes);
  }

  discontinuity(timeUs: number) {
    this.listener?.onDiscontinuity?.(timeUs);
  }

  end() {
    this.listener?.onEnd?.();
  }
}

function hand(options: ConstructorParameters<typeof Link>[1] = {}) {
  const source = new HandSource();
  const link = new Link(source, options);
  return { source, link, telemetry: new TelemetryModel(link) };
}

const startsIn = (bytes: Uint8Array) => framesOf(bytes).filter((f) => f.type === MESSAGE_TYPE_LOG_START).length;

// A log with damaged frames in it: a tick's output, a header chunk, garbage, and a damaged end.
function damagedLog(ticks: number) {
  const bytes = simLog({ ticks, targetChanges: [ticks >> 1] });
  const frames = framesOf(bytes);
  let damaged = flipped(bytes, frames[60]!.offset + 30);
  damaged = flipped(damaged, frames[3]!.offset + 20);
  damaged = flipped(damaged, frames.at(-1)!.offset + 5, 0x01);
  const at = frames[400]!.offset;
  return concat(damaged.subarray(0, at), Uint8Array.of(0xf5, 0xc1, 0x01, 0x08, 0x40), damaged.subarray(at));
}

// Tick 20's frame of `type` with the high byte of its length flipped by `mask`. The length claims
// more than tick 20's chunks hold, so a straight play's frame layer holds the bytes from the frame
// to the end it claims until later chunks show the CRC bad: the rest of tick 20, which ends with a
// MARKER, and some of tick 21.
function heldByDamage(type: number, mask: number) {
  const messages = simMessages({ ticks: 40 });
  const truth = messages.findIndex((m) => m.message.type === MESSAGE_TYPE_SIM_TRUTH && m.timeUs === 20 * DT_US);
  messages.splice(truth + 1, 0, { message: { type: MESSAGE_TYPE_MARKER, payload: { ...sample<Marker>('Marker', 20), tick: 20 } }, timeUs: 20 * DT_US });
  const bytes = writeLog(messages);
  const frame = framesOf(bytes).find((f) => f.type === type && f.timestampUs === 20 * DT_US)!;
  const claimed = (frame.size - FRAME_HEADER_SIZE - FRAME_CRC_SIZE) ^ (mask << 8);
  return { bytes: flipped(bytes, frame.offset + 5, mask), hold: { from: frame.offset, to: frame.offset + FRAME_HEADER_SIZE + claimed + FRAME_CRC_SIZE } };
}

describe('Link over readLog chunks', () => {
  it('reports what readLog reports, the damaged tail included, and delivers the same ticks', () => {
    const bytes = damagedLog(800);
    const { model, report } = read(bytes);
    expect(report.damagedTailBytes).toBeGreaterThan(0);
    expect(report.gaps.length).toBe(2);
    const { link, telemetry } = playThrough(model.chunks(), { log: model });
    expect(link.report).toEqual(report);
    expect(telemetry.ticks).toEqual(ticksOf(model));
  });

  it('reports over the first segment of a concatenation what readLog reports for it alone', () => {
    const a = damagedLog(300);
    const b = simLog({ ticks: 30, start: logStart({ sessionId: 0xb0b }) });
    const { model } = read(concat(a, b));
    const { link } = playThrough(model.chunks(), { log: model });
    expect(link.report).toEqual(read(a).report);
  });

  it('delivers ARM and DISARM to the TelemetryModel as markers, and no reserved type', () => {
    const bytes = writeLog([...simMessages({ ticks: 3 }), { message: { type: MESSAGE_TYPE_ARM, payload: { mode: ARM_MODE_BENCH } }, timeUs: 6000 }, { message: { type: MESSAGE_TYPE_DISARM }, timeUs: 7000 }]);
    const { model, report } = read(concat(bytes, rawFrame(MESSAGE_TYPE_LOG, framesOf(bytes).length, 8000, new Uint8Array())));
    expect(report.reserved).toEqual({ MESSAGE_TYPE_LOG: 1 });
    const { link, telemetry } = playThrough(model.chunks(), { log: model });
    expect(link.report.reserved).toEqual(report.reserved);
    expect(telemetry.markers).toEqual([
      { timeUs: 6000, kind: 'arm' },
      { timeUs: 7000, kind: 'disarm' },
    ]);
    expect(model.markers).toEqual(telemetry.markers);
  });

  it('decodes the bench and HIL messages', () => {
    const types: number[] = [
      MESSAGE_TYPE_HEARTBEAT,
      MESSAGE_TYPE_ARM,
      MESSAGE_TYPE_DISARM,
      MESSAGE_TYPE_ERROR,
      MESSAGE_TYPE_HEADER_REQUEST,
      MESSAGE_TYPE_DEVICE_INFO,
      MESSAGE_TYPE_DIAG_STATUS,
      MESSAGE_TYPE_IMU_SAMPLE,
      MESSAGE_TYPE_IMU_STREAM,
      MESSAGE_TYPE_I2C_SCAN,
      MESSAGE_TYPE_I2C_SCAN_RESULT,
      MESSAGE_TYPE_SERVO_SET,
      MESSAGE_TYPE_LED_SET,
      MESSAGE_TYPE_HIL_STATUS,
      MESSAGE_TYPE_HIL_TICK,
    ];
    const sent = types.map((type, i): Message => {
      const { payload } = MESSAGES.find((row) => row.type === type)!;
      return (payload === null ? { type } : { type, payload: sample(payload, i + 1) }) as Message;
    });
    const { model, report } = read(writeLog(sent.map((message, i) => ({ message, timeUs: 1000 * i }))));
    expect(report).toMatchObject({ wrongLength: 0, unknownType: 0, reserved: {} });
    const decoded: Message[] = [];
    const { replay, link } = player(model.chunks(), { log: model });
    link.listen({ onMessage: (message) => void (types.includes(message.type) && decoded.push(message as Message)) });
    replay.seek(replay.endUs);
    expect(decoded).toEqual(sent);
  });
});

describe('Link start states', () => {
  const bytes = simLog({ ticks: 100 });
  const frames = framesOf(bytes);

  it('at a file start counts a lost first frame as a gap of one', () => {
    expect(feed([bytes.subarray(frames[1]!.offset)], { header: logStart() }).link.report.gaps).toEqual([{ sequence: 1, lost: 1 }]);
  });

  it('in its reset state takes its first frame as the baseline, with no gap', () => {
    const { link, telemetry } = feed([bytes.subarray(frames[100]!.offset)], { header: logStart(), fileStart: false });
    expect(link.report.gaps).toEqual([]);
    expect(telemetry.ticks.length).toBeGreaterThan(20);
  });

  it('in its reset state, starting at 2^32 − 3 and running through 0, counts no gap', () => {
    const sequences = [2 ** 32 - 3, 2 ** 32 - 2, 2 ** 32 - 1, 0, 1];
    const pieces = sequences.map((sequence, tick) => encodeFrame(MESSAGE_TYPE_SENSOR_FRAME, sequence, tick * DT_US, encodeMessage({ type: MESSAGE_TYPE_SENSOR_FRAME, payload: tickInput(tick) })));
    const { link, telemetry } = feed(pieces, { header: logStart(), fileStart: false });
    expect(link.report.gaps).toEqual([]);
    expect(link.report.repeats + link.report.duplicates).toBe(0);
    expect(telemetry.ticks.map((t) => t.tick)).toEqual([0, 1, 2, 3, 4]);
  });

  it('unwraps a timestamp wrapping at 2^32 µs, and reports a step back', () => {
    const times = [2 ** 32 - 2 * DT_US, 2 ** 32 - DT_US, 0, DT_US, 0, 2 * DT_US];
    const pieces = times.map((timeUs, i) => encodeFrame(MESSAGE_TYPE_SENSOR_FRAME, i, timeUs, encodeMessage({ type: MESSAGE_TYPE_SENSOR_FRAME, payload: tickInput(i) })));
    const { link, telemetry } = feed(pieces, { header: logStart(), fileStart: false });
    expect(link.report.timestampStepsBack).toBe(1);
    expect(telemetry.ticks.map((t) => t.timeUs - 2 ** 32)).toEqual([-2, -1, 0, 1, 1, 2].map((n) => n * DT_US));
  });
});

describe('Link given a header', () => {
  it('refuses a restart into a newer format version, and delivers nothing after it', () => {
    const a = simLog({ ticks: 40 });
    const b = simLog({ ticks: 30, start: logStart({ sessionId: 0xb0b, formatVersion: 2 }) });
    const { link, telemetry } = feed([a, b], { header: logStart() });
    expect(link.report).toMatchObject({ restarts: 1, repeats: 0, duplicates: 0, gaps: [], frames: framesOf(a).length + framesOf(b).length });
    expect(link.report.refusal).toMatch(/version 2 is newer/);
    expect(telemetry.ticks).toEqual(ticksOf(read(a).model));
  });

  const bytes = simLog({ ticks: 1500, targetChanges: [700] });
  const frames = framesOf(bytes);

  it.each([1, 2, 3, 4, 5, 6])('over a faulty MockTransport, duplicates included, reports what readLog reports for the same bytes (seed %i)', (seed) => {
    const [a, b] = MockTransport.pair({ seed, faults: { drop: 0.01, flip: 2e-5, split: 0.3, duplicate: 0.03 } });
    const received: Uint8Array[] = [];
    b.listen({ onBytes: (piece) => received.push(piece.slice()) });
    const link = new Link(b, { header: logStart() });
    const telemetry = new TelemetryModel(link);
    const rng = createRng(seed);
    for (let i = 0; i < frames.length; ) {
      const count = 1 + (rng.uint32() % 4);
      a.send(concat(...frames.slice(i, i + count).map((f) => bytesOf(bytes, f))));
      i += count;
    }
    a.close();
    const { model, report } = read(concat(...received));
    expect(report.duplicates + report.repeats).toBeGreaterThan(0);
    expect(report.gaps.length).toBeGreaterThan(0);
    expect(link.report).toEqual(report);
    expect(telemetry.ticks).toEqual(ticksOf(model));
  });

  it('refuses a header of a newer format version', () => {
    const [, b] = MockTransport.pair();
    expect(() => new Link(b, { header: logStart({ formatVersion: 2 }) })).toThrow(/version 2 is newer/);
  });
});

describe('Link without a header', () => {
  it('decodes the frames before a late header copy within one interval, and drops and counts the rest', () => {
    const bytes = simLog({ ticks: 12_501 });
    const frames = framesOf(bytes);
    const reference = read(bytes);
    const starts = frames.filter((f) => f.type === MESSAGE_TYPE_LOG_START);
    expect(starts.map((f) => f.timestampUs)).toEqual([0, 10_000_000, 20_000_000, 25_000_000]);
    const from = frames.findIndex((f) => f.timestampUs >= 500_000);
    const damaged = flipped(bytes, starts[1]!.offset + 20);
    const { link, telemetry } = feed([damaged.subarray(frames[from]!.offset)]);
    const late = frames.slice(from).filter((f) => f.timestampUs < 10_000_000 && f !== starts[1]);
    expect(link.report.heldDropped).toBe(late.length);
    expect(link.report.gaps).toEqual([]);
    expect(link.header).toEqual(logStart());
    expect(telemetry.start).toEqual(logStart());
    // The target came at the start, before anything the link kept.
    const untargeted = (ticks: readonly TickView[]) =>
      ticks.map((tick) => {
        const copy = { ...tick };
        delete copy.target;
        return copy;
      });
    expect(untargeted(telemetry.ticks)).toEqual(untargeted(ticksOf(reference.model).filter((t) => t.timeUs >= 10_000_000)));
    expect(telemetry.ticks[0]!.target).toBeUndefined();
  });

  it('drops what it holds when the stream ends without a header', () => {
    const bytes = simLog({ ticks: 20 });
    const frames = framesOf(bytes);
    const body = bytes.subarray(frames[8]!.offset, frames.filter((f) => f.type === MESSAGE_TYPE_LOG_START).at(-1)!.offset);
    const { link, telemetry } = feed([body]);
    expect(link.report.heldDropped).toBe(framesOf(body).length);
    expect(link.report.damagedTailBytes).toBe(body.length);
    expect(telemetry.ticks).toEqual([]);
  });

  it('refuses a log of a newer format version, and delivers nothing from it', () => {
    const { link, telemetry } = feed([simLog({ ticks: 10, start: logStart({ formatVersion: 2 }) })]);
    expect(link.report.refusal).toMatch(/version 2 is newer/);
    expect(telemetry.ticks).toEqual([]);
  });

  it('drops what it held at a refusal, once, and holds nothing after it', () => {
    const bytes = simLog({ ticks: 20, start: logStart({ formatVersion: 2 }) });
    const frames = framesOf(bytes);
    const end = frames.map((f) => f.type).lastIndexOf(MESSAGE_TYPE_LOG_START);
    const { source, link, telemetry } = hand();
    source.bytes(bytes.subarray(frames[8]!.offset));
    expect(link.report.refusal).toMatch(/version 2 is newer/);
    expect(link.report.heldDropped).toBe(end - 8);
    source.end();
    expect(link.report.heldDropped).toBe(end - 8);
    expect(link.report.frames).toBe(frames.length - 8);
    expect(telemetry.ticks).toEqual([]);
  });

  it('drops the frames it holds of a session before a reboot, and reads the new one from its header', () => {
    const a = simLog({ ticks: 200 });
    const fa = framesOf(a);
    const b = simLog({ ticks: 50, start: logStart({ sessionId: 0xb0b }), outputSeed: 4 });
    const { link, telemetry } = feed([a.subarray(fa[300]!.offset, fa[400]!.offset), b]);
    const { model, report } = read(b);
    expect(link.report).toEqual({ ...report, frames: 100 + report.frames, heldDropped: 100 });
    expect(telemetry.ticks).toEqual(ticksOf(model));
  });

  it('keeps for a header copy only the frames before it in sequence, modulo 2^32', () => {
    const heldDropped = (sequences: number[]) => {
      const { source, link } = hand();
      for (const sequence of sequences) source.bytes(encodeFrame(MESSAGE_TYPE_RESET, sequence, 0, encodeMessage({ type: MESSAGE_TYPE_RESET })));
      source.bytes(encodeFrame(MESSAGE_TYPE_LOG_START, 5, 0, encodeMessage({ type: MESSAGE_TYPE_LOG_START, payload: logStart() })));
      return link.report.heldDropped;
    };
    // The steps from each frame to the copy's 5: 2^31 − 1 and 1 come before it; 0, 2^31 and
    // 2^32 − 1 do not.
    expect(heldDropped([2 ** 31 + 6, 4])).toBe(0);
    expect(heldDropped([5])).toBe(1);
    expect(heldDropped([2 ** 31 + 5])).toBe(1);
    expect(heldDropped([6])).toBe(1);
  });

  it('restarts at a LOG_START of another session, and the TelemetryModel holds only the new run', () => {
    const b = simLog({ ticks: 30, start: logStart({ sessionId: 0xb0b }), outputSeed: 4 });
    const { link, telemetry } = feed([simLog({ ticks: 40 }), b]);
    expect(link.report.restarts).toBe(1);
    expect(link.report.gaps).toEqual([]);
    expect(link.report.headers).toBe(startsIn(simLog({ ticks: 40 })) + startsIn(b));
    expect(telemetry.start).toEqual(logStart({ sessionId: 0xb0b }));
    expect(telemetry.ticks).toEqual(ticksOf(read(b).model));
  });
});

describe('Link holding frames without a header', () => {
  // The timestamps wrap at tick 10.
  const startUs = 2 ** 32 - 10 * DT_US;
  const bytes = simLog({ ticks: 20, startUs });
  const frames = framesOf(bytes);
  const end = frames.map((f) => f.type).lastIndexOf(MESSAGE_TYPE_LOG_START);
  const unwrapped = (f: ParsedFrame) => (f.timestampUs >= 2 ** 31 ? f.timestampUs : f.timestampUs + 2 ** 32);
  const held = frames.slice(8, end);
  const bodyOf = (fs: readonly ParsedFrame[]) => concat(...fs.map((f) => bytesOf(bytes, f)));
  const ticksAfter = (telemetry: TelemetryModel) => telemetry.ticks.map((t) => t.tick);

  it('drops those older than the hold window across a timestamp wrap, as they come', () => {
    const holdUs = 15_000;
    const { source, link, telemetry } = hand({ holdUs });
    source.bytes(bodyOf(held));
    const last = unwrapped(held.at(-1)!);
    expect(link.report.heldDropped).toBe(held.filter((f) => last - unwrapped(f) > holdUs).length);
    source.bytes(bytes.subarray(frames[end]!.offset));
    const now = unwrapped(frames[end]!);
    expect(link.report.heldDropped).toBe(held.filter((f) => now - unwrapped(f) > holdUs).length);
    expect(ticksAfter(telemetry)).toEqual([12, 13, 14, 15, 16, 17, 18, 19]);
  });

  it('drops every one it holds when all are older than the window at the header', () => {
    const early = held.filter((f) => unwrapped(f) <= startUs + 9 * DT_US);
    const { source, link, telemetry } = hand({ holdUs: 15_000 });
    source.bytes(concat(bodyOf(early), bytes.subarray(frames[end]!.offset)));
    expect(link.report.heldDropped).toBe(early.length);
    expect(telemetry.ticks).toEqual([]);
  });

  it('keeps only the frames at the header time with a window of 0', () => {
    const { source, telemetry } = hand({ holdUs: 0 });
    source.bytes(bytes.subarray(frames[8]!.offset));
    expect(ticksAfter(telemetry)).toEqual([19]);
  });

  it('keeps one 2^31 µs away, which it takes for a step back', () => {
    const input = (tick: number, timeUs: number) => encodeFrame(MESSAGE_TYPE_SENSOR_FRAME, tick, timeUs, encodeMessage({ type: MESSAGE_TYPE_SENSOR_FRAME, payload: tickInput(tick) }));
    const { source, link, telemetry } = hand();
    source.bytes(concat(input(0, 0), input(1, 2 ** 31), encodeFrame(MESSAGE_TYPE_LOG_START, 2, 2 ** 31, encodeMessage({ type: MESSAGE_TYPE_LOG_START, payload: logStart() }))));
    expect(link.report.heldDropped).toBe(0);
    expect(ticksAfter(telemetry)).toEqual([0, 1]);
  });
});

describe('Link at a discontinuity', () => {
  const bytes = simLog({ ticks: 30 });
  const frames = framesOf(bytes);

  it('drops a frame cut by it', () => {
    const { source, link } = hand({ header: logStart() });
    source.bytes(bytes.subarray(0, frames[40]!.offset + 20));
    source.discontinuity(frames[50]!.timestampUs);
    const rest = bytes.subarray(frames[50]!.offset);
    source.bytes(rest);
    source.end();
    const fresh = feed([rest], { header: logStart(), fileStart: false });
    expect(link.report).toEqual(fresh.link.report);
  });

  it('forgets the damaged bytes before it', () => {
    const { source, link } = hand({ header: logStart() });
    source.bytes(Uint8Array.of(1, 2, 3, 0xf5, 0xc1));
    source.discontinuity(0);
    source.end();
    expect(link.report.damagedTailBytes).toBe(0);
    expect(link.report.skippedBytes).toBe(0);
  });

  it('drops the frames held before it', () => {
    const { source, telemetry } = hand();
    source.bytes(bytes.subarray(frames[8]!.offset, frames[40]!.offset));
    source.discontinuity(frames[60]!.timestampUs);
    const rest = bytes.subarray(frames[60]!.offset);
    source.bytes(rest);
    expect(telemetry.ticks).toEqual(feed([rest]).telemetry.ticks);
  });

  it('reads whole times on after one at a fractional time', () => {
    const chunks = read(simLog({ ticks: 20 })).model.chunks();
    const straight = playThrough(chunks, { header: logStart() }).telemetry.ticks;
    const { replay, telemetry } = player(chunks, { header: logStart() });
    replay.seek(replay.endUs);
    replay.seek(5 * DT_US + 0.7);
    replay.seek(replay.endUs);
    replay.seek(10 * DT_US);
    replay.seek(replay.endUs);
    expect(telemetry.ticks).toEqual(straight);
  });

  it('unwraps the timestamps after it near its time', () => {
    const { source, telemetry } = hand({ header: logStart() });
    source.discontinuity(2 ** 32 + 5000);
    source.bytes(encodeFrame(MESSAGE_TYPE_SENSOR_FRAME, 7, 6000, encodeMessage({ type: MESSAGE_TYPE_SENSOR_FRAME, payload: tickInput(3) })));
    expect(telemetry.ticks.map((t) => t.timeUs)).toEqual([2 ** 32 + 6000]);
  });
});

describe('Link listeners', () => {
  const bytes = simLog({ ticks: 5 });
  const frames = framesOf(bytes);

  it('hear the end, and stop hearing once they stop listening', () => {
    const { source, link } = hand({ header: logStart() });
    const heard = { ends: 0, messages: 0, stopped: 0 };
    link.listen({ onEnd: () => heard.ends++, onMessage: () => heard.messages++ });
    const stop = link.listen({ onMessage: () => heard.stopped++ });
    source.bytes(bytesOf(bytes, frames[0]!));
    stop();
    source.bytes(bytesOf(bytes, frames[1]!));
    source.end();
    expect(heard).toEqual({ ends: 1, messages: 2, stopped: 1 });
  });

  it('do not hear a message once another listener stops them during its delivery', () => {
    const { source, link } = hand({ header: logStart() });
    let heard = 0;
    let stop = () => {};
    link.listen({ onMessage: () => stop() });
    stop = link.listen({ onMessage: () => heard++ });
    source.bytes(bytesOf(bytes, frames[0]!));
    expect(heard).toBe(0);
  });

  it('get nothing from a closed link, which stops listening to its source', () => {
    const { source, link } = hand({ header: logStart() });
    let messages = 0;
    link.listen({ onMessage: () => messages++ });
    source.bytes(bytesOf(bytes, frames[0]!));
    link.close();
    source.bytes(bytes.subarray(frames[1]!.offset));
    expect(messages).toBe(1);
    expect(link.report.frames).toBe(1);
  });
});

describe('TelemetryModel', () => {
  it("starts with the link's header, and follows the link no more once closed", () => {
    const bytes = simLog({ ticks: 6 });
    const frames = framesOf(bytes);
    const { source, link, telemetry } = hand({ header: logStart({ scenarioHash: 9 }) });
    expect(telemetry.start).toEqual(logStart({ scenarioHash: 9 }));
    source.bytes(bytes.subarray(0, frames[20]!.offset));
    const ticks = telemetry.ticks.length;
    expect(ticks).toBeGreaterThan(0);
    telemetry.close();
    source.bytes(bytes.subarray(frames[20]!.offset));
    expect(telemetry.ticks.length).toBe(ticks);
    expect(link.report.frames).toBe(frames.length);
  });

  it('keeps the header the link took when a copy of the same session differs from it', () => {
    const bytes = simLog({ ticks: 2 });
    const copy = encodeMessage({ type: MESSAGE_TYPE_LOG_START, payload: logStart({ scenarioHash: 7 }) });
    const { link, telemetry } = feed([bytes, rawFrame(MESSAGE_TYPE_LOG_START, framesOf(bytes).length, 4000, copy)], { header: logStart() });
    expect(link.report.headerMismatches).toBe(1);
    expect(telemetry.start).toEqual(logStart());
  });

  it('reads on after a discontinuity at the end of a log given it as a straight play past its end would', () => {
    const bytes = simLog({ ticks: 5 });
    const { model } = read(bytes);
    const chunks = model.chunks();
    const { source, link, telemetry } = hand({ log: model });
    source.bytes(bytes);
    const ticks = [...telemetry.ticks];
    source.discontinuity(chunks.at(-1)!.timeUs);
    source.bytes(concat(...chunks.slice(-4).map((c) => c.bytes)));
    expect(link.report.frames).toBe(4);
    expect(link.report.duplicates + link.report.repeats).toBe(4);
    expect(telemetry.ticks).toEqual(ticks);
  });

  it('counts the damaged tail after a discontinuity at the end of a log given it as a straight play past its end would', () => {
    const log = simLog({ ticks: 5 });
    const bytes = concat(log, rawFrame(MESSAGE_TYPE_FLIGHT_OUTPUT, framesOf(log).length, 10 * DT_US, new Uint8Array(3)), Uint8Array.of(0xf5, 1, 2));
    const { model, report } = read(bytes);
    expect(report.damagedTailBytes).toBe(FRAME_HEADER_SIZE + 3 + FRAME_CRC_SIZE + 3);
    const { source, link } = hand({ log: model });
    source.bytes(bytes);
    source.discontinuity(model.chunks().at(-1)!.timeUs);
    source.end();
    expect(link.report.damagedTailBytes).toBe(report.damagedTailBytes);
  });

  it("voids the ticks and markers after a discontinuity's time", () => {
    const startUs = 1000;
    const marker = (tick: number) => ({ message: { type: MESSAGE_TYPE_MARKER, payload: { ...sample<Marker>('Marker', tick), tick } }, timeUs: startUs + tick * DT_US }) as const;
    const messages = [...simMessages({ ticks: 10, startUs }), marker(3), marker(7)].sort((a, b) => a.timeUs - b.timeUs);
    const { source, telemetry } = hand({ header: logStart() });
    source.bytes(writeLog(messages));
    expect([telemetry.ticks.length, telemetry.markers.length]).toEqual([10, 2]);
    source.discontinuity(startUs + 5 * DT_US);
    expect(telemetry.ticks.map((t) => t.tick)).toEqual([0, 1, 2, 3, 4, 5]);
    expect(telemetry.markers.map((m) => m.tick)).toEqual([3]);
    source.discontinuity(startUs - 1);
    expect([telemetry.ticks.length, telemetry.markers.length]).toEqual([0, 0]);
  });
});

describe('seeking', () => {
  const bytes = damagedLog(2000);
  const { model } = read(bytes);
  const chunks = model.chunks();
  const straight = playThrough(chunks, { log: model }).telemetry.ticks;
  const damagedTimes = [60, 3, 400].map((i) => chunks[i]!.timeUs);

  it.each([1, 2, 3])('back and forth ends with the same ticks as a straight play, inside a corrupt region too (seed %i)', (seed) => {
    const rng = createRng(seed);
    const { replay, telemetry } = player(chunks, { log: model });
    const times = [...damagedTimes, ...Array.from({ length: 30 }, () => replay.startUs + (rng.uint32() % (replay.endUs - replay.startUs)))];
    for (const t of times) {
      replay.seek(t);
      for (let n = rng.uint32() % 3; n > 0; n--) replay.step();
    }
    replay.seek(replay.endUs);
    expect(telemetry.ticks).toEqual(straight);
  });

  it('reports after each seek what a straight play reports from there', () => {
    const rng = createRng(7);
    const { replay, link } = player(chunks, { log: model });
    replay.seek(replay.endUs);
    for (const t of [...damagedTimes, ...Array.from({ length: 12 }, () => rng.uint32() % replay.endUs)]) {
      replay.seek(t);
      replay.seek(replay.endUs);
      expect(link.report).toEqual(reportAfter(model, t));
      expect(link.report.restarts + link.report.repeats + link.report.duplicates + link.report.timestampStepsBack).toBe(0);
    }
  });

  it('reports no gap after a seek into a clean stretch', () => {
    const { replay, link } = player(chunks, { log: model });
    replay.seek(chunks[1000]!.timeUs);
    replay.seek(chunks[500]!.timeUs);
    replay.seek(chunks[900]!.timeUs);
    expect(link.report.gaps).toEqual([]);
  });
});

describe('seeking where a damaged length holds the frame layer across chunk times', () => {
  it.each([
    ['SENSOR_FRAME', MESSAGE_TYPE_SENSOR_FRAME, 0x02],
    ['FLIGHT_OUTPUT', MESSAGE_TYPE_FLIGHT_OUTPUT, 0x01],
  ])('ends with the ticks, markers and report of a straight play, seeking into the hold and back (%s)', (_, type, mask) => {
    const { bytes, hold } = heldByDamage(type, mask);
    const { model } = read(bytes);
    const chunks = model.chunks();
    const straight = playThrough(chunks, { log: model }).telemetry;
    const times = new Set<number>();
    let at = 0;
    for (const chunk of chunks) {
      if (at < hold.to && at + chunk.bytes.length > hold.from) times.add(chunk.timeUs);
      at += chunk.bytes.length;
    }
    expect(times.size).toBeGreaterThan(1);
    const backTo = [...times].flatMap((t) => [t - 1, t]);
    for (const a of [...times].flatMap((t) => [t, t + DT_US / 4])) {
      for (const b of backTo.filter((b) => b < a)) {
        const { replay, link, telemetry } = player(chunks, { log: model });
        replay.seek(a);
        replay.seek(b);
        replay.seek(replay.endUs);
        expect(telemetry.ticks, `${a} µs, back to ${b} µs`).toEqual(straight.ticks);
        expect(telemetry.markers, `${a} µs, back to ${b} µs`).toEqual(straight.markers);
        expect(link.report, `${a} µs, back to ${b} µs`).toEqual(reportAfter(model, b));
      }
    }
  });
});

// Tick 2 comes again, with other values, before tick 3.
function repeatedTick(): Uint8Array {
  const messages: Timed[] = simMessages({ ticks: 3 });
  messages.push({ message: { type: MESSAGE_TYPE_SENSOR_FRAME, payload: { ...tickInput(77), tick: 2 } }, timeUs: 3 * DT_US });
  messages.push({ message: { type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload: { ...tickOutput(77), tick: 2 } }, timeUs: 3 * DT_US });
  for (let tick = 3; tick < 8; tick++) {
    messages.push({ message: { type: MESSAGE_TYPE_SENSOR_FRAME, payload: tickInput(tick) }, timeUs: tick * DT_US });
    messages.push({ message: { type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload: tickOutput(tick) }, timeUs: tick * DT_US });
  }
  return writeLog(messages);
}

// After a RESET the ticks start again from 0, with other values.
function ticksAgain(): Uint8Array {
  const messages: Timed[] = simMessages({ ticks: 5 });
  const at = 5 * DT_US;
  messages.push({ message: { type: MESSAGE_TYPE_RESET }, timeUs: at });
  for (let tick = 0; tick < 5; tick++) {
    messages.push({ message: { type: MESSAGE_TYPE_SENSOR_FRAME, payload: { ...tickInput(tick + 100), tick } }, timeUs: at + tick * DT_US });
    messages.push({ message: { type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload: tickOutput(tick, 50) }, timeUs: at + tick * DT_US });
  }
  return writeLog(messages);
}

// Fifty frames come again.
const repeatedStretch = () => rearranged(simLog({ ticks: 100 }), (fs) => [...fs.slice(0, 200), ...fs.slice(150, 200), ...fs.slice(200)]);

// The last frame of tick 5 is lost, so tick 6's first frame shows the gap.
function lostBeforeTick(): Uint8Array {
  const bytes = simLog({ ticks: 20 });
  const frames = framesOf(bytes);
  const tick6 = frames.findIndex((f) => f.type === MESSAGE_TYPE_SENSOR_FRAME && f.timestampUs === 6 * DT_US);
  return rearranged(bytes, (fs) => fs.filter((_, i) => i !== tick6 - 1));
}

describe('seeking over a log with anomalies', () => {
  // Each with how much of its anomaly readLog finds.
  const logs: [string, Uint8Array, (read: { model: LogModel; report: LogReport }) => number][] = [
    ['a repeated tick', repeatedTick(), ({ report }) => report.tickRepeats],
    ['ticks again after a RESET', ticksAgain(), ({ report }) => report.tickRepeats],
    ['a repeated stretch', repeatedStretch(), ({ report }) => report.repeats],
    ['a frame lost before a tick', lostBeforeTick(), ({ report }) => report.lostFrames],
    ['a timestamp wrap', simLog({ ticks: 20, startUs: 2 ** 32 - 10 * DT_US }), ({ model }) => model.tick(model.tickCount - 1).timeUs - 2 ** 32],
    ['ticks 1 µs apart', writeLog(simMessages({ ticks: 20 }).map(({ message, timeUs }) => ({ message, timeUs: timeUs / DT_US }))), ({ model }) => Number(model.tick(1).timeUs - model.tick(0).timeUs === 1)],
    ['a damaged SENSOR_FRAME length holding the frame layer', heldByDamage(MESSAGE_TYPE_SENSOR_FRAME, 0x02).bytes, ({ report }) => report.badCrc],
    ['a damaged FLIGHT_OUTPUT length holding the frame layer', heldByDamage(MESSAGE_TYPE_FLIGHT_OUTPUT, 0x01).bytes, ({ report }) => report.badCrc],
  ];

  it.each(logs)('ends with the ticks and the report of a straight play from wherever it seeks (%s)', (_, bytes, anomaly) => {
    const { model, report } = read(bytes);
    expect(anomaly({ model, report })).toBeGreaterThan(0);
    const chunks = model.chunks();
    const straight = playThrough(chunks, { log: model }).telemetry;
    expect(straight.ticks).toEqual(ticksOf(model));
    const end = chunks.at(-1)!.timeUs;
    for (const t of [chunks[0]!.timeUs - 1, ...new Set(chunks.map((c) => c.timeUs).filter((t) => t < end))]) {
      const { replay, link, telemetry } = player(chunks, { log: model });
      replay.seek(replay.endUs);
      replay.seek(t);
      replay.seek(replay.endUs);
      expect(telemetry.ticks, `${t} µs`).toEqual(straight.ticks);
      expect(telemetry.markers).toEqual(straight.markers);
      expect(link.report, `${t} µs`).toEqual(reportAfter(model, t));
    }
  });

  it.each(logs)('back and forth ends with the ticks of a straight play (%s)', (_, bytes) => {
    const { model } = read(bytes);
    const chunks = model.chunks();
    const straight = playThrough(chunks, { log: model }).telemetry.ticks;
    const rng = createRng(11);
    const { replay, telemetry } = player(chunks, { log: model });
    for (let i = 0; i < 40; i++) {
      replay.seek(replay.startUs + (rng.uint32() % (replay.endUs - replay.startUs + 1)));
      for (let n = rng.uint32() % 3; n > 0; n--) replay.step();
    }
    replay.seek(replay.endUs);
    expect(telemetry.ticks).toEqual(straight);
  });
});
