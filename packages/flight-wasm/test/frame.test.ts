import { readFile } from 'node:fs/promises';
import { describe, expect, it } from 'vitest';

import {
  checkMessage,
  CONTRACT_MESSAGE_TABLE,
  crc32,
  createCoreFrameCodec,
  decodeMessage,
  encodeFrame,
  encodeMessage,
  FRAME_CRC_SIZE,
  FRAME_HEADER_SIZE,
  FRAME_MAX_PAYLOAD,
  FRAME_SYNC_FIRST,
  FRAME_SYNC_SECOND,
  FrameParser,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_SCHEMA,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SIM_TRUTH,
  MESSAGES,
  STRUCT_SIZE,
  type ParseResult,
  type ParserCounters,
} from '../src/index';

const codec = await createCoreFrameCodec(await readFile(new URL('../wasm/flight_core.wasm', import.meta.url)));

// mulberry32: the streams are seeded, so a failing one is reproduced by its seed.
function generator(seed: number) {
  let state = seed >>> 0;
  return () => {
    state = (state + 0x6d2b79f5) >>> 0;
    let t = state;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 2 ** 32;
  };
}

const concat = (parts: Uint8Array[]) => {
  const out = new Uint8Array(parts.reduce((n, p) => n + p.length, 0));
  parts.reduce((at, p) => (out.set(p, at), at + p.length), 0);
  return out;
};

// By hand from the layout table, so it can carry what the encoders refuse.
function rawFrame(type: number, payload: Uint8Array, sequence: number, version = 1) {
  const frame = new Uint8Array(FRAME_HEADER_SIZE + payload.length + FRAME_CRC_SIZE);
  const view = new DataView(frame.buffer);
  frame.set([FRAME_SYNC_FIRST, FRAME_SYNC_SECOND, version, type]);
  view.setUint16(4, payload.length, true);
  view.setUint32(6, sequence, true);
  frame.set(payload, FRAME_HEADER_SIZE);
  view.setUint32(FRAME_HEADER_SIZE + payload.length, crc32(frame.subarray(2, FRAME_HEADER_SIZE + payload.length)), true);
  return frame;
}

type Seen = ReturnType<typeof seen>;
const seen = (result: ParseResult) => (result.kind === 'frame' ? { ...result, frame: { ...result.frame, payload: [...result.frame.payload] } } : result);

interface Parsed {
  results: Seen[];
  counters: ParserCounters;
}

// The TS parser over `streams` one after another, each pushed in pieces cut at `cuts`.
function parseTs(streams: Uint8Array[], cuts: number[] = []): Parsed {
  const parser = new FrameParser();
  const results: Seen[] = [];
  const drain = () => {
    for (let r = parser.next(); r !== undefined; r = parser.next()) results.push(seen(r));
  };
  for (const bytes of streams) {
    [0, ...cuts.filter((c) => c < bytes.length), bytes.length].reduce((from, to) => {
      parser.push(bytes.subarray(from, to));
      drain();
      return to;
    });
    parser.finish();
    drain();
  }
  return { results, counters: { ...parser.counters } };
}

// The C parser through WASM, each byte pushed and drained, as an interrupt handler would.
function parseC(streams: Uint8Array[]): Parsed {
  const parser = codec.parser();
  const results: Seen[] = [];
  const drain = () => {
    for (let r = parser.next(); r !== undefined; r = parser.next()) results.push(seen(r));
  };
  for (const bytes of streams) {
    for (const byte of bytes) {
      if (!parser.push(byte)) throw new Error('the C parser refused a byte though drained');
      drain();
    }
    parser.finish();
    drain();
  }
  return { results, counters: parser.counters() };
}

// A stream of frames of any type and length, some of the contract's messages, with seeded flips,
// drops, insertions, duplicates, lengths claiming too much, garbage and a truncated end.
function faultyStream(seed: number): Uint8Array {
  const random = generator(seed);
  const below = (n: number) => Math.floor(random() * n);
  const bytes = (n: number) => Uint8Array.from({ length: n }, () => (random() < 0.05 ? FRAME_SYNC_FIRST : below(256)));
  const encodable = MESSAGES.filter((row) => !row.reserved);
  const parts: Uint8Array[] = [];
  let sequence = below(2 ** 32);
  for (let n = 5 + below(25); n > 0; n--) {
    if (random() < 0.15) parts.push(random() < 0.5 ? bytes(below(24)) : Uint8Array.of(FRAME_SYNC_FIRST, FRAME_SYNC_SECOND, ...bytes(below(8))));
    let frame: Uint8Array;
    const kind = random();
    if (kind < 0.7) {
      const row = encodable[below(encodable.length)] ?? encodable[0]!;
      const items = row.itemSize === 0 ? 0 : below(row.maxItems + 1);
      frame = encodeFrame(row.type, sequence, below(2 ** 32), bytes(row.size + items * row.itemSize));
    } else {
      frame = rawFrame(below(256), bytes(below(64)), sequence, kind < 0.9 ? 1 : below(4));
    }
    sequence = (sequence + 1) >>> 0;
    const fault = random();
    const at = below(frame.length);
    const bit = below(8 * frame.length);
    if (fault < 0.1) frame[bit >> 3] = (frame[bit >> 3] ?? 0) ^ (1 << (bit & 7));
    else if (fault < 0.15) frame = concat([frame.subarray(0, at), frame.subarray(at + 1)]);
    else if (fault < 0.2) frame = concat([frame.subarray(0, at), Uint8Array.of(random() < 0.5 ? FRAME_SYNC_FIRST : below(256)), frame.subarray(at)]);
    else if (fault < 0.25) new DataView(frame.buffer, frame.byteOffset).setUint16(4, random() < 0.5 ? below(FRAME_MAX_PAYLOAD + 1) : below(2 ** 16), true);
    parts.push(frame);
    if (random() < 0.08) parts.push(frame);
  }
  const stream = concat(parts);
  return random() < 0.4 ? stream.subarray(0, stream.length - 1 - below(Math.min(stream.length - 1, 200))) : stream;
}

function randomCuts(seed: number, length: number) {
  const random = generator(seed ^ 0x9e3779b9);
  return Array.from({ length: Math.floor(random() * 20) }, () => Math.floor(random() * length)).sort((a, b) => a - b);
}

describe('the C parser through WASM', () => {
  it('gives the TS results in the same order, and the same counters, for seeded faulty streams', () => {
    const kinds = new Set<string>();
    for (let seed = 1; seed <= 1000; seed++) {
      const stream = faultyStream(seed);
      const ts = parseTs([stream], randomCuts(seed, stream.length));
      expect(parseC([stream]), `seed ${seed}`).toEqual(ts);
      for (const r of ts.results) kinds.add(r.kind === 'fault' ? r.fault : r.kind);
    }
    // The streams reach every result the parsers give.
    expect([...kinds].sort()).toEqual(['badCrc', 'badLength', 'badVersion', 'frame', 'incomplete', 'noSync', 'truncated']);
  });

  const tick = (n: number) =>
    [MESSAGE_TYPE_SENSOR_FRAME, MESSAGE_TYPE_FLIGHT_OUTPUT, MESSAGE_TYPE_SIM_TRUTH].map((type, i) => {
      const size = CONTRACT_MESSAGE_TABLE.get(type)?.size ?? 0;
      return encodeFrame(type, 3 * n + i, n * 2000, Uint8Array.from({ length: size }, (_, b) => (n * 37 + i * 101 + b * 11) & 0xff));
    });

  it('agrees on a bad CRC followed by the frames its rescan finds, all from the byte that ends the candidate', () => {
    const inner = concat(tick(4).slice(0, 2));
    const chunk = new Uint8Array(STRUCT_SIZE.SchemaChunk + inner.length);
    chunk.set(inner, STRUCT_SIZE.SchemaChunk);
    const outer = encodeFrame(MESSAGE_TYPE_SCHEMA, 0, 0, chunk);
    outer[outer.length - 1] = (outer[outer.length - 1] ?? 0) ^ 1;
    const ts = parseTs([outer]);
    expect(ts.results.slice(0, 2)).toEqual([
      { kind: 'fault', fault: 'badCrc', skipped: 1 },
      { kind: 'fault', fault: 'noSync', skipped: FRAME_HEADER_SIZE + STRUCT_SIZE.SchemaChunk - 1 },
    ]);
    expect(ts.counters.frames).toBe(2);
    expect(parseC([outer])).toEqual(ts);
  });

  it("agrees at the end of a stream, after a SENSOR_FRAME whose flipped length claims 602 bytes where 390 remain", () => {
    const last = tick(1);
    const sensor = (last[0] ?? new Uint8Array(0)).slice();
    sensor[5] = (sensor[5] ?? 0) ^ 0x02;
    const stream = concat([...tick(0), sensor, ...last.slice(1)]);
    const ts = parseTs([stream]);
    expect(ts.counters).toMatchObject({ frames: 5, skippedBytes: 90, truncatedBytes: 0 });
    expect(parseC([stream])).toEqual(ts);
  });

  it('agrees on a stream after one that left a whole frame in the buffer past where it ends', () => {
    const [sensor, , truth] = tick(1).map((f) => f.slice());
    if (sensor === undefined || truth === undefined) throw new Error('no tick');
    sensor[5] = (sensor[5] ?? 0) ^ 0x02;
    const kept = FRAME_HEADER_SIZE + FRAME_CRC_SIZE + 2;
    const streams = [concat([sensor, truth]), concat([sensor, truth.subarray(0, kept)])];
    const ts = parseTs(streams);
    expect(ts.results.at(-1)).toEqual({ kind: 'truncated', bytes: sensor.length + kept });
    expect(parseC(streams)).toEqual(ts);
  });

  it('refuses a byte while full and after finish, until drained', () => {
    const parser = codec.parser();
    const pushed = Array.from({ length: FRAME_HEADER_SIZE + FRAME_MAX_PAYLOAD + FRAME_CRC_SIZE + 1 }, () => parser.push(0x55));
    expect(pushed.indexOf(false)).toBe(pushed.length - 1);
    // Garbage is reported once a sync pair or the end comes, so this only empties the buffer.
    expect(parser.next()).toBeUndefined();
    expect(parser.push(FRAME_SYNC_FIRST)).toBe(true);
    parser.finish();
    expect(parser.push(FRAME_SYNC_SECOND)).toBe(false);
    expect(parser.next()).toEqual({ kind: 'fault', fault: 'noSync', skipped: pushed.length - 1 });
    expect(parser.next()).toEqual({ kind: 'truncated', bytes: 1 });
    expect(parser.next()).toBeUndefined();
    expect(parser.push(FRAME_SYNC_SECOND)).toBe(true);
  });

  it("leaves a frame's payload as it was once the parser reuses the bytes it came in", () => {
    const parser = codec.parser();
    const frames = tick(2);
    const results: ParseResult[] = [];
    for (const byte of concat(frames)) {
      parser.push(byte);
      for (let r = parser.next(); r !== undefined; r = parser.next()) results.push(r);
    }
    const payloads = results.map((r) => (r.kind === 'frame' ? [...r.frame.payload] : r));
    expect(payloads).toEqual(frames.map((f) => [...f.subarray(FRAME_HEADER_SIZE, f.length - FRAME_CRC_SIZE)]));
  });
});

describe('the C encoder through WASM', () => {
  it('frames every message byte for byte as the TS encoder does, and refuses what it refuses', () => {
    const random = generator(7);
    const below = (n: number) => Math.floor(random() * n);
    let encoded = 0;
    for (let type = 0; type <= 256; type++) {
      const row = CONTRACT_MESSAGE_TABLE.get(type);
      const size = row?.size ?? 0;
      const step = row?.itemSize ?? 0;
      const lengths = [0, 3, size, size - 1, size + 1, size + step, size + step * (row?.maxItems ?? 0), size + step * ((row?.maxItems ?? 0) + 1), FRAME_MAX_PAYLOAD + 1];
      for (const length of lengths.filter((l) => l >= 0)) {
        const payload = Uint8Array.from({ length }, () => below(256));
        const [sequence, timestampUs] = [below(2 ** 32), below(2 ** 32)];
        let expected: Uint8Array | null;
        try {
          expected = encodeFrame(type, sequence, timestampUs, payload);
          encoded++;
        } catch {
          expected = null;
        }
        expect(codec.encode(type, sequence, timestampUs, payload), `type ${type}, ${length} bytes`).toEqual(expected);
      }
    }
    expect(encoded).toBeGreaterThan(20);
  });

  it('gives null for a type, sequence or timestamp out of range or fractional, exactly where the TS encoder throws', () => {
    const type = MESSAGE_TYPE_SENSOR_FRAME;
    const payload = new Uint8Array(CONTRACT_MESSAGE_TABLE.get(type)?.size ?? 0).fill(7);
    const types = [type, type + 0.5, type + 256, type + 2 ** 32, type - 2 ** 32, -1, Number.NaN];
    const words = [0, 1, 2 ** 32 - 1, 2 ** 32, -1, 0.5, 2 ** 53, Number.NaN, Number.POSITIVE_INFINITY];
    let refused = 0;
    for (const t of types) {
      for (const sequence of words) {
        for (const timestampUs of words) {
          let expected: Uint8Array | null;
          try {
            expected = encodeFrame(t, sequence, timestampUs, payload);
          } catch {
            expected = null;
            refused++;
          }
          expect(codec.encode(t, sequence, timestampUs, payload), `type ${t}, sequence ${sequence}, timestamp ${timestampUs}`).toEqual(expected);
        }
      }
    }
    expect(refused).toBeGreaterThan(0);
    expect(refused).toBeLessThan(types.length * words.length ** 2);
  });

  it("refuses a payload over the maximum without copying it in, even one larger than the module's memory", () => {
    expect(codec.encode(MESSAGE_TYPE_SCHEMA, 0, 0, new Uint8Array(2 ** 21))).toBeNull();
  });
});

describe('the C codec through WASM', () => {
  it('carries every message: framed and parsed in C, it decodes to what was sent', () => {
    const random = generator(11);
    for (const row of MESSAGES.filter((r) => !r.reserved)) {
      // No byte at 0x7f or over, so no f32 is a NaN, whose bits a decode need not keep.
      const message = decodeMessage(row.type, Uint8Array.from({ length: row.size + row.itemSize }, () => Math.floor(random() * 0x7f)));
      const parser = codec.parser();
      for (const byte of codec.encode(row.type, 7, 9, encodeMessage(message))!) parser.push(byte);
      const result = parser.next();
      expect(result?.kind === 'frame' && decodeMessage(result.frame.type, result.frame.payload), row.name).toEqual(message);
    }
  });
});

describe('the C message check through WASM', () => {
  it('gives the TS verdict for every id from 0 to 255, at the right length and at wrong ones', () => {
    const verdicts = new Set<string>();
    for (let type = 0; type < 256; type++) {
      const row = CONTRACT_MESSAGE_TABLE.get(type);
      const size = row?.size ?? 0;
      const step = row?.itemSize ?? 0;
      for (const length of [size, size + 1, size + step * ((row?.maxItems ?? 0) + 1)]) {
        const verdict = checkMessage(CONTRACT_MESSAGE_TABLE, type, length);
        expect(codec.checkMessage(type, length), `type ${type}, ${length} bytes`).toBe(verdict);
        verdicts.add(verdict);
      }
    }
    expect([...verdicts].sort()).toEqual(['ok', 'reserved', 'unknown', 'wrongLength']);
  });
});
