import { CONTRACT_SCHEMA, FRAME_SCHEMA_CHUNK_MAX, MESSAGE_TYPE_SCHEMA, encodeFrame, encodeMessage } from '@dronelab/protocol';
import { describe, expect, it } from 'vitest';

import { DESCRIPTION_BYTES } from '../src';
import { LogStream } from '../src/log/stream';
import { bytesOf, concat, framesOf, logStart, simLog } from './logs';

const TOTAL = DESCRIPTION_BYTES.length;

function chunk(offset: number, bytes: Uint8Array, totalLength = TOTAL) {
  return { type: MESSAGE_TYPE_SCHEMA, payload: { offset, totalLength }, items: bytes } as const;
}

const real = (offset: number) => chunk(offset, DESCRIPTION_BYTES.subarray(offset, offset + FRAME_SCHEMA_CHUNK_MAX));
const offsets = Array.from({ length: Math.ceil(TOTAL / FRAME_SCHEMA_CHUNK_MAX) }, (_, i) => i * FRAME_SCHEMA_CHUNK_MAX);

function described(chunks: readonly ReturnType<typeof chunk>[]): string | undefined {
  const stream = new LogStream({ header: logStart(), start: 'baseline' });
  stream.push(concat(...chunks.map((message, i) => encodeFrame(message.type, i, 0, encodeMessage(message)))));
  stream.finish();
  return stream.description;
}

describe('LogStream description', () => {
  it('is the chunks put together, when they hash to the contract', () => {
    expect(described(offsets.map(real))).toBe(CONTRACT_SCHEMA);
    expect(described(offsets.slice(1).map(real))).toBeUndefined();
    expect(described(offsets.map((offset, i) => (i === 2 ? chunk(offset, real(offset).items.map((byte) => byte ^ 1)) : real(offset))))).toBeUndefined();
  });

  it('skips an empty chunk, one under another total, one past the total and a second one at an offset', () => {
    const [first, second, ...rest] = offsets.map(real);
    const last = offsets.at(-1)!;
    expect(
      described([
        chunk(0, new Uint8Array()),
        first!,
        chunk(second!.payload.offset, second!.items.map((byte) => byte ^ 1), TOTAL + 1),
        chunk(last, new Uint8Array(TOTAL - last + 1)),
        second!,
        ...rest,
        chunk(0, new Uint8Array(first!.items.length)),
      ]),
    ).toBe(CONTRACT_SCHEMA);
  });
});

describe('LogStream reset', () => {
  it('counts frame offsets from the reset', () => {
    const bytes = simLog({ ticks: 3 });
    const frames = framesOf(bytes);
    const seen: number[] = [];
    const stream = new LogStream({ header: logStart(), start: 'file', onFrame: (frame) => seen.push(frame.offset) });
    stream.push(bytes.subarray(0, frames[3]!.offset));
    stream.reset();
    stream.push(concat(bytesOf(bytes, frames[5]!), bytesOf(bytes, frames[6]!)));
    expect(seen).toEqual([0, frames[1]!.offset, frames[2]!.offset, 0, frames[5]!.size]);
  });
});
