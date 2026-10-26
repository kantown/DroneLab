import { describe, expect, it } from 'vitest';

import {
  crc32,
  decodeMessage,
  encodeFrame,
  encodeMessage,
  FRAME_CRC_SIZE,
  FRAME_HEADER_SIZE,
  FRAME_MAX_PAYLOAD,
  FRAME_SYNC_FIRST,
  FRAME_SYNC_SECOND,
  FrameParser,
  MARKER_KIND_KICK,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_HEARTBEAT,
  MESSAGE_TYPE_MARKER,
  MESSAGE_TYPE_SCHEMA,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SIM_TRUTH,
  type ParseResult,
} from '../src/index';
import { tickMessages } from './messages';

const ascii = (text: string) => new TextEncoder().encode(text);
const concat = (...parts: Uint8Array[]) => {
  const out = new Uint8Array(parts.reduce((n, p) => n + p.length, 0));
  parts.reduce((at, p) => (out.set(p, at), at + p.length), 0);
  return out;
};

// By hand from the layout table, so it can carry what encodeFrame refuses.
function rawFrame(type: number, payload: Uint8Array, { sequence = 0, timestampUs = 0, version = 1 } = {}) {
  const frame = new Uint8Array(FRAME_HEADER_SIZE + payload.length + FRAME_CRC_SIZE);
  const view = new DataView(frame.buffer);
  frame.set([0xf5, 0xc1, version, type]);
  view.setUint16(4, payload.length, true);
  view.setUint32(6, sequence, true);
  view.setUint32(10, timestampUs, true);
  frame.set(payload, 14);
  view.setUint32(14 + payload.length, crc32(frame.subarray(2, 14 + payload.length)), true);
  return frame;
}

type Seen =
  | { kind: 'frame'; type: number; sequence: number; timestampUs: number; payload: number[] }
  | { kind: 'fault'; fault: string; skipped: number }
  | { kind: 'truncated'; bytes: number };

const seen = (result: ParseResult): Seen =>
  result.kind === 'frame' ? { kind: 'frame', ...result.frame, payload: [...result.frame.payload] } : { ...result };

function drain(parser: FrameParser, into: Seen[]) {
  for (let result = parser.next(); result !== undefined; result = parser.next()) into.push(seen(result));
  return into;
}

// Pushes `bytes` in pieces cut at `cuts`, draining after each, then finishes.
function parse(bytes: Uint8Array, cuts: number[] = []) {
  const parser = new FrameParser();
  const results: Seen[] = [];
  [0, ...cuts, bytes.length].reduce((from, to) => {
    parser.push(bytes.subarray(from, to));
    drain(parser, results);
    return to;
  });
  parser.finish();
  drain(parser, results);
  return { results, counters: { ...parser.counters } };
}

const frames = (results: Seen[]) => results.filter((r) => r.kind === 'frame');
const bytesOf = (results: Seen[]) =>
  results.reduce((n, r) => n + (r.kind === 'frame' ? FRAME_HEADER_SIZE + r.payload.length + FRAME_CRC_SIZE : r.kind === 'fault' ? r.skipped : r.bytes), 0);
const asFrame = (frame: Uint8Array): Seen => {
  const view = new DataView(frame.buffer, frame.byteOffset);
  const length = view.getUint16(4, true);
  return { kind: 'frame', type: frame[3] ?? 0, sequence: view.getUint32(6, true), timestampUs: view.getUint32(10, true), payload: [...frame.subarray(14, 14 + length)] };
};

// One tick as the sim writes it: SENSOR_FRAME 90, FLIGHT_OUTPUT 206 and SIM_TRUTH 94 bytes.
function tick(n: number, sequence = 3 * n) {
  return tickMessages(n).map((message, i) => encodeFrame(message.type, sequence + i, n * 2000, encodeMessage(message)));
}

describe('crc32', () => {
  it('is the zlib CRC-32: "123456789" gives 0xCBF43926', () => {
    expect(crc32(ascii('123456789'))).toBe(0xcbf43926);
    expect(crc32(new Uint8Array(0))).toBe(0);
  });

  it('runs incrementally', () => {
    const bytes = ascii('123456789');
    for (let cut = 0; cut <= bytes.length; cut++) expect(crc32(bytes.subarray(cut), crc32(bytes.subarray(0, cut)))).toBe(0xcbf43926);
  });
});

describe('a frame', () => {
  // A MARKER: tick 7, a kick of (1, -2, 0.5) rad/s, sequence 0x01020304 at 0x0a0b0c0d us.
  const golden = Uint8Array.from([
    0xf5, 0xc1, 0x01, 0x0b, 0x14, 0x00, 0x04, 0x03, 0x02, 0x01, 0x0d, 0x0c, 0x0b, 0x0a,
    0x07, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3f, 0x00, 0x00, 0x00, 0xc0, 0x00, 0x00, 0x00, 0x3f,
    0xd6, 0xcf, 0x3e, 0x74,
  ]);
  const marker = { type: MESSAGE_TYPE_MARKER, payload: { tick: 7, kind: MARKER_KIND_KICK, deltaBodyRateRadS: { x: 1, y: -2, z: 0.5 } } } as const;

  it('encodes to the bytes the layout table gives, and parses back', () => {
    expect([...encodeFrame(MESSAGE_TYPE_MARKER, 0x01020304, 0x0a0b0c0d, encodeMessage(marker))]).toEqual([...golden]);
    const { results, counters } = parse(golden);
    expect(results).toEqual([{ kind: 'frame', type: MESSAGE_TYPE_MARKER, sequence: 0x01020304, timestampUs: 0x0a0b0c0d, payload: [...golden.subarray(14, 34)] }]);
    expect(decodeMessage(MESSAGE_TYPE_MARKER, golden.subarray(14, 34))).toEqual(marker);
    expect(counters).toEqual({ frames: 1, skippedBytes: 0, badVersion: 0, badLength: 0, badCrc: 0, truncatedBytes: 0 });
  });

  it('takes a sequence and a timestamp of up to 2^32 - 1', () => {
    const frame = encodeFrame(MESSAGE_TYPE_MARKER, 0xffffffff, 0xffffffff, encodeMessage(marker));
    expect(parse(frame).results[0]).toMatchObject({ sequence: 0xffffffff, timestampUs: 0xffffffff });
  });
});

describe('FrameParser', () => {
  const garbage = ascii('boot banner\r\n');
  const stream = concat(garbage, ...tick(0), ascii('x'), ...tick(1), Uint8Array.of(FRAME_SYNC_FIRST, 0x00, FRAME_SYNC_FIRST), ...tick(2), ascii('trailing'));
  const whole = parse(stream);

  it('delivers every frame, and skips and counts the garbage before, between and after them', () => {
    expect(frames(whole.results)).toEqual([...tick(0), ...tick(1), ...tick(2)].map(asFrame));
    expect(whole.results.filter((r) => r.kind === 'fault')).toEqual([
      { kind: 'fault', fault: 'noSync', skipped: garbage.length },
      { kind: 'fault', fault: 'noSync', skipped: 1 },
      { kind: 'fault', fault: 'noSync', skipped: 3 },
      { kind: 'fault', fault: 'noSync', skipped: 8 },
    ]);
    expect(whole.counters).toEqual({ frames: 9, skippedBytes: garbage.length + 12, badVersion: 0, badLength: 0, badCrc: 0, truncatedBytes: 0 });
    expect(bytesOf(whole.results)).toBe(stream.length);
  });

  it('gives the same results however the stream is split', () => {
    for (let cut = 0; cut <= stream.length; cut++) expect(parse(stream, [cut])).toEqual(whole);
    expect(parse(stream, Array.from({ length: stream.length - 1 }, (_, i) => i + 1))).toEqual(whole);
  });

  it.each([0, 1, 2])('loses only frame %i of a tick for a flipped bit anywhere in it, the last in the stream included', (k) => {
    const sent = [...tick(0), ...tick(1)];
    const victim = 3 + k;
    for (let bit = 0; bit < 8 * (sent[victim]?.length ?? 0); bit++) {
      const copy = sent.map((f) => f.slice());
      const flipped = copy[victim] ?? new Uint8Array(0);
      flipped[bit >> 3] = (flipped[bit >> 3] ?? 0) ^ (1 << (bit & 7));
      const { results } = parse(concat(...copy));
      expect(frames(results), `bit ${bit}`).toEqual(sent.filter((_, i) => i !== victim).map(asFrame));
    }
  });

  it('loses no later frame to a corrupt frame whose payload holds the sync pair', () => {
    // A false header in the payload claiming 256 bytes swallows the frames after it until its CRC fails.
    const items = Uint8Array.from([0x41, FRAME_SYNC_FIRST, FRAME_SYNC_SECOND, 0x01, 0x08, 0x00, 0x01, 0x42]);
    const corrupt = encodeFrame(MESSAGE_TYPE_SCHEMA, 0, 0, encodeMessage({ type: MESSAGE_TYPE_SCHEMA, payload: { offset: 0, totalLength: 8 }, items }));
    corrupt[corrupt.length - 1] = (corrupt[corrupt.length - 1] ?? 0) ^ 0x80;
    const after = [...tick(1), ...tick(2)];
    const { results, counters } = parse(concat(corrupt, ...after));
    expect(frames(results)).toEqual(after.map(asFrame));
    expect(counters.badCrc).toBe(2);
  });

  it('yields the bad CRC, then every frame the rescan finds, from the one push that ends the candidate', () => {
    const inner = tick(4).slice(0, 2);
    const items = concat(...inner);
    const outer = encodeFrame(MESSAGE_TYPE_SCHEMA, 0, 0, encodeMessage({ type: MESSAGE_TYPE_SCHEMA, payload: { offset: 0, totalLength: items.length }, items }));
    outer[outer.length - 1] = (outer[outer.length - 1] ?? 0) ^ 1;
    const parser = new FrameParser();
    parser.push(outer.subarray(0, outer.length - 1));
    expect(drain(parser, [])).toEqual([]);
    parser.push(outer.subarray(outer.length - 1));
    expect(drain(parser, [])).toEqual([
      { kind: 'fault', fault: 'badCrc', skipped: 1 },
      { kind: 'fault', fault: 'noSync', skipped: FRAME_HEADER_SIZE + 8 - 1 },
      ...inner.map(asFrame),
    ]);
  });

  it('resyncs at once on a length over the maximum, and counts a wrong version', () => {
    const parser = new FrameParser();
    parser.push(Uint8Array.of(FRAME_SYNC_FIRST, FRAME_SYNC_SECOND, 1, 8, (FRAME_MAX_PAYLOAD + 1) & 0xff, (FRAME_MAX_PAYLOAD + 1) >> 8));
    expect(parser.next()).toEqual({ kind: 'fault', fault: 'badLength', skipped: 1 });
    expect(parser.counters.badLength).toBe(1);

    for (const version of [0, 2]) {
      const wrongVersion = rawFrame(MESSAGE_TYPE_SENSOR_FRAME, new Uint8Array(72), { version });
      const { results, counters } = parse(concat(wrongVersion, ...tick(1)));
      expect(results[0]).toEqual({ kind: 'fault', fault: 'badVersion', skipped: 1 });
      expect(frames(results)).toEqual(tick(1).map(asFrame));
      expect(counters).toMatchObject({ badVersion: 1, badLength: 0, badCrc: 0 });
    }
  });

  it('passes up a frame of any type and any length within the maximum', () => {
    const sent = [
      rawFrame(0, new Uint8Array(0)),
      rawFrame(0xee, new Uint8Array(FRAME_MAX_PAYLOAD).fill(7)),
      rawFrame(MESSAGE_TYPE_HEARTBEAT, Uint8Array.of(1, 2, 3)),
      rawFrame(MESSAGE_TYPE_FLIGHT_OUTPUT, new Uint8Array(188 + 4)),
    ];
    const { results } = parse(concat(...sent));
    expect(results).toEqual(sent.map(asFrame));
  });

  it('takes another stream once a finished one is drained, and refuses a push before', () => {
    const parser = new FrameParser();
    parser.push(concat(...tick(0)));
    parser.finish();
    expect(() => parser.push(Uint8Array.of(1))).toThrow('the stream is finished');
    expect(drain(parser, [])).toHaveLength(3);
    parser.push(concat(...tick(1)));
    expect(drain(parser, [])).toEqual(tick(1).map(asFrame));
  });
});

describe('the end of a stream', () => {
  it('still yields the last tick after a SENSOR_FRAME whose flipped length claims 602 bytes where 390 remain', () => {
    const last = tick(1);
    const sensor = (last[0] ?? new Uint8Array(0)).slice();
    // 72 becomes 584: a 602-byte frame.
    sensor[5] = (sensor[5] ?? 0) ^ 0x02;
    const { results, counters } = parse(concat(...tick(0), sensor, last[1] ?? new Uint8Array(0), last[2] ?? new Uint8Array(0)));
    expect(frames(results)).toEqual([...tick(0), last[1], last[2]].map((f) => asFrame(f ?? new Uint8Array(0))));
    expect(counters.skippedBytes).toBe(90);
    expect(counters.truncatedBytes).toBe(0);
    expect(results.some((r) => r.kind === 'truncated')).toBe(false);
  });

  it('takes a frame that ends the stream as one that still follows', () => {
    const last = tick(1);
    const sensor = (last[0] ?? new Uint8Array(0)).slice();
    sensor[5] = (sensor[5] ?? 0) ^ 0x02;
    const { results, counters } = parse(concat(sensor, last[2] ?? new Uint8Array(0)));
    expect(frames(results)).toEqual([asFrame(last[2] ?? new Uint8Array(0))]);
    expect(counters).toMatchObject({ skippedBytes: 90, truncatedBytes: 0 });
  });

  it('counts a corrupt or wrong-version frame after a candidate that cannot complete as part of the truncated tail', () => {
    const [sensor, output] = tick(1).map((f) => f.slice());
    if (sensor === undefined || output === undefined) throw new Error('no tick');
    sensor[5] = (sensor[5] ?? 0) ^ 0x02;
    output[20] = (output[20] ?? 0) ^ 0x01;
    const wrongVersion = rawFrame(MESSAGE_TYPE_SIM_TRUTH, new Uint8Array(76), { version: 2 });
    for (const after of [output, wrongVersion]) {
      const { results } = parse(concat(...tick(0), sensor, after));
      expect(results).toEqual([...tick(0).map(asFrame), { kind: 'truncated', bytes: sensor.length + after.length }]);
    }
  });

  it('reads no byte past the end for a later header claiming more than remains, which in C would be an out-of-bounds read', () => {
    const sensor = (tick(1)[0] ?? new Uint8Array(0)).slice();
    sensor[5] = (sensor[5] ?? 0) ^ 0x02;
    const { results } = parse(concat(sensor, Uint8Array.of(0xf5, 0xc1, 0x01, 0x08, 0xff, 0xff, 0x00, 0x00)));
    expect(results).toEqual([{ kind: 'truncated', bytes: sensor.length + 8 }]);
  });

  it('calls the bytes left that hold no complete frame a truncated tail, however few', () => {
    const cut = encodeFrame(MESSAGE_TYPE_SIM_TRUTH, 9, 0, encodeMessage(tickMessages(3)[2] ?? tickMessages(0)[0]!));
    for (let kept = 1; kept < cut.length; kept++) {
      const { results, counters } = parse(concat(...tick(0), ascii('zz'), cut.subarray(0, kept)));
      expect(results.slice(-2), `${kept} bytes`).toEqual([
        { kind: 'fault', fault: 'noSync', skipped: 2 },
        { kind: 'truncated', bytes: kept },
      ]);
      expect(counters.truncatedBytes).toBe(kept);
      expect(frames(results)).toEqual(tick(0).map(asFrame));
    }
  });

  it('has no truncated tail at a clean end', () => {
    const { results, counters } = parse(concat(...tick(0), ...tick(1)));
    expect(results).toEqual([...tick(0), ...tick(1)].map(asFrame));
    expect(counters.truncatedBytes).toBe(0);
  });
});
