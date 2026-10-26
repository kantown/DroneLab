import { describe, expect, it } from 'vitest';

import { MockTransport, type MockTransportOptions } from '../src';

function bytes(...values: number[]) {
  return Uint8Array.from(values);
}

function frames(count: number, length: number) {
  return Array.from({ length: count }, (_, i) => Uint8Array.from({ length }, (_, j) => (i * 7 + j * 13) & 0xff));
}

// Sends each message from a to b and returns what b received, piece by piece.
function through(options: MockTransportOptions, sent: Uint8Array[]) {
  const [a, b] = MockTransport.pair(options);
  const received: Uint8Array[] = [];
  b.listen({ onBytes: (piece) => received.push(piece.slice()) });
  for (const message of sent) a.send(message);
  return received;
}

function joined(pieces: Uint8Array[]) {
  const out = new Uint8Array(pieces.reduce((n, piece) => n + piece.length, 0));
  let at = 0;
  for (const piece of pieces) {
    out.set(piece, at);
    at += piece.length;
  }
  return out;
}

function equal(x: Uint8Array, y: Uint8Array) {
  return x.length === y.length && x.every((byte, i) => byte === y[i]);
}

function popcount(byte: number) {
  let n = 0;
  for (let b = byte; b; b >>= 1) n += b & 1;
  return n;
}

describe('MockTransport', () => {
  it('delivers the bytes sent on one end to the other, in order, both ways', () => {
    const [a, b] = MockTransport.pair();
    const atA: number[][] = [];
    const atB: number[][] = [];
    a.listen({ onBytes: (piece) => atA.push([...piece]) });
    b.listen({ onBytes: (piece) => atB.push([...piece]) });
    a.send(bytes(1, 2, 3));
    b.send(bytes(9));
    a.send(bytes(4, 5));
    expect(atB).toEqual([[1, 2, 3], [4, 5]]);
    expect(atA).toEqual([[9]]);
  });

  it('with zero fault rates delivers each send whole and unchanged, whatever the seed', () => {
    const sent = frames(200, 40);
    for (const seed of [0, 1, 0xffffffff]) {
      const faults = { drop: 0, flip: 0, split: 0, duplicate: 0 };
      expect(through({ seed, faults }, sent)).toEqual(sent);
    }
  });

  it('delivers a copy, so the sender may reuse its buffer', () => {
    const [a, b] = MockTransport.pair();
    const received: Uint8Array[] = [];
    b.listen({ onBytes: (piece) => received.push(piece) });
    const buffer = bytes(1, 2, 3);
    a.send(buffer);
    buffer.fill(0);
    expect([...received[0]!]).toEqual([1, 2, 3]);
  });

  it('repeats its faults exactly under one seed, and another seed gives others', () => {
    const sent = frames(300, 24);
    const faults = { drop: 0.1, flip: 0.01, split: 0.3, duplicate: 0.1 };
    const first = through({ seed: 42, faults }, sent);
    expect(through({ seed: 42, faults }, sent)).toEqual(first);
    expect(through({ seed: 43, faults }, sent)).not.toEqual(first);
  });

  it('draws each direction from its own generator, so traffic one way never changes the faults the other way', () => {
    const sent = frames(100, 16);
    const options = { seed: 7, faults: { drop: 0.2, flip: 0.02, split: 0.5, duplicate: 0.2 } };
    const alone = through(options, sent);

    const [a, b] = MockTransport.pair(options);
    const received: Uint8Array[] = [];
    b.listen({ onBytes: (piece) => received.push(piece.slice()) });
    for (const message of sent) {
      b.send(bytes(0xaa, 0xbb, 0xcc));
      a.send(message);
    }
    expect(received).toEqual(alone);
  });

  it('drops whole sends at the drop rate', () => {
    const sent = frames(2000, 4);
    expect(through({ faults: { drop: 1 } }, sent)).toEqual([]);
    const kept = through({ seed: 3, faults: { drop: 0.1 } }, sent);
    expect(kept.length).toBeGreaterThan(1700);
    expect(kept.length).toBeLessThan(1900);
    let at = 0;
    for (const piece of kept) {
      while (at < sent.length && !equal(sent[at]!, piece)) at++;
      expect(at++).toBeLessThan(sent.length);
    }
  });

  it('flips one bit of a byte at the flip rate, any of the eight', () => {
    const sent = frames(200, 50);
    const all = through({ seed: 5, faults: { flip: 1 } }, sent);
    const bits = new Set<number>();
    all.forEach((piece, i) => {
      expect(piece.length).toBe(sent[i]!.length);
      piece.forEach((byte, j) => {
        const diff = byte ^ sent[i]![j]!;
        expect(popcount(diff)).toBe(1);
        bits.add(diff);
      });
    });
    expect(bits.size).toBe(8);

    const some = joined(through({ seed: 5, faults: { flip: 0.1 } }, sent));
    const original = joined(sent);
    const flipped = some.reduce((n, byte, i) => n + (byte === original[i] ? 0 : 1), 0);
    expect(flipped).toBeGreaterThan(800);
    expect(flipped).toBeLessThan(1200);
  });

  it('splits a send in two non-empty pieces at the split rate, at any cut', () => {
    const sent = frames(400, 4);
    const pieces = through({ seed: 9, faults: { split: 1 } }, sent);
    expect(pieces).toHaveLength(800);
    const cuts = new Set<number>();
    sent.forEach((message, i) => {
      const [head, tail] = [pieces[2 * i]!, pieces[2 * i + 1]!];
      expect(head.length).toBeGreaterThan(0);
      expect(tail.length).toBeGreaterThan(0);
      expect(joined([head, tail])).toEqual(message);
      cuts.add(head.length);
    });
    expect([...cuts].sort()).toEqual([1, 2, 3]);

    expect(through({ seed: 9, faults: { split: 1 } }, [bytes(1)])).toEqual([bytes(1)]);
    const some = through({ seed: 9, faults: { split: 0.1 } }, frames(2000, 4));
    expect(some.length - 2000).toBeGreaterThan(100);
    expect(some.length - 2000).toBeLessThan(300);
  });

  it('delivers a send twice at the duplicate rate, the copy right after it', () => {
    const sent = frames(100, 6);
    const all = through({ seed: 11, faults: { duplicate: 1 } }, sent);
    expect(all).toEqual(sent.flatMap((message) => [message, message]));

    const [a, b] = MockTransport.pair({ seed: 11, faults: { duplicate: 1 } });
    const received: Uint8Array[] = [];
    b.listen({ onBytes: (piece) => received.push(piece) });
    a.send(bytes(1, 2));
    received[0]![0] = 99;
    expect([...received[1]!]).toEqual([1, 2]);

    const some = through({ seed: 11, faults: { duplicate: 0.1 } }, frames(2000, 4));
    expect(some.length - 2000).toBeGreaterThan(100);
    expect(some.length - 2000).toBeLessThan(300);
  });

  it('duplicates both pieces of a split send, in order', () => {
    const message = bytes(1, 2, 3, 4, 5);
    const pieces = through({ seed: 2, faults: { split: 1, duplicate: 1 } }, [message]);
    expect(pieces).toHaveLength(4);
    expect(joined(pieces.slice(0, 2))).toEqual(message);
    expect(pieces.slice(2)).toEqual(pieces.slice(0, 2));
  });

  it.each(['drop', 'flip', 'split', 'duplicate'] as const)('refuses a %s rate that is not a probability', (name) => {
    for (const rate of [-0.01, 1.01, NaN]) {
      expect(() => MockTransport.pair({ faults: { [name]: rate } })).toThrow(`${name} must be a probability in [0, 1], got ${rate}`);
    }
    expect(() => MockTransport.pair({ faults: { [name]: 0 } })).not.toThrow();
    expect(() => MockTransport.pair({ faults: { [name]: 1 } })).not.toThrow();
  });

  it('refuses a seed the generator does not take', () => {
    expect(() => MockTransport.pair({ seed: -1 })).toThrow('seed must be a whole number');
  });

  it('closes both ends at once: each end hears it once, and neither sends again', () => {
    const [a, b] = MockTransport.pair();
    const ends: string[] = [];
    a.listen({ onEnd: () => ends.push('a') });
    b.listen({ onEnd: () => ends.push('b') });
    b.close();
    a.close();
    expect(ends).toEqual(['b', 'a']);
    expect(() => a.send(bytes(1))).toThrow('the transport is closed');
    expect(() => b.send(bytes(1))).toThrow('the transport is closed');
  });

  it('stops delivering to a listener that stops listening, and goes on delivering to the rest', () => {
    const [a, b] = MockTransport.pair();
    const first: number[] = [];
    const second: number[] = [];
    const stop = b.listen({ onBytes: (piece) => first.push(...piece) });
    b.listen({ onBytes: (piece) => second.push(...piece) });
    a.send(bytes(1));
    stop();
    a.send(bytes(2));
    expect(first).toEqual([1]);
    expect(second).toEqual([1, 2]);
  });

  it('gives a listener that starts listening during a delivery only the bytes after it', () => {
    const [a, b] = MockTransport.pair();
    const late: number[] = [];
    let added = false;
    b.listen({
      onBytes: () => {
        if (!added) b.listen({ onBytes: (piece) => late.push(...piece) });
        added = true;
      },
    });
    a.send(bytes(1));
    a.send(bytes(2));
    expect(late).toEqual([2]);
  });

  it('gives a listener that starts listening during the end no end of its own', () => {
    const [a, b] = MockTransport.pair();
    const late: string[] = [];
    b.listen({ onEnd: () => b.listen({ onEnd: () => late.push('end') }) });
    a.close();
    expect(late).toEqual([]);
  });

  it('delivers nothing after the end, even to the rest of the listeners of the send that closed it', () => {
    const [a, b] = MockTransport.pair();
    const heard: string[] = [];
    b.listen({ onBytes: () => b.close() });
    b.listen({ onBytes: (piece) => heard.push(`bytes ${[...piece]}`), onEnd: () => heard.push('end') });
    a.send(bytes(1));
    expect(heard).toEqual(['end']);
  });

  it('delivers no later piece or duplicate of a send once a listener closes on its first piece', () => {
    const [a, b] = MockTransport.pair({ seed: 1, faults: { split: 1, duplicate: 1 } });
    const heard: string[] = [];
    b.listen({
      onBytes: (piece) => {
        heard.push(`bytes ${[...piece]}`);
        b.close();
      },
      onEnd: () => heard.push('end'),
    });
    a.send(bytes(1, 2, 3, 4));
    expect(heard).toHaveLength(2);
    expect(heard[0]).toMatch(/^bytes [\d,]+$/);
    expect(heard[1]).toBe('end');
  });

  it('delivers nothing more to a listener stopped by another during the same send', () => {
    const [a, b] = MockTransport.pair();
    const heard: number[] = [];
    let stop = () => {};
    b.listen({ onBytes: () => stop() });
    stop = b.listen({ onBytes: (piece) => heard.push(...piece) });
    a.send(bytes(1));
    a.send(bytes(2));
    expect(heard).toEqual([]);
  });

  it('gives no end to a listener stopped by another during the end', () => {
    const [a, b] = MockTransport.pair();
    const heard: string[] = [];
    let stop = () => {};
    b.listen({ onEnd: () => stop() });
    stop = b.listen({ onEnd: () => heard.push('end') });
    a.close();
    expect(heard).toEqual([]);
  });

  it('ends each end once when a listener closes again during the end', () => {
    const [a, b] = MockTransport.pair();
    const ends: string[] = [];
    a.listen({ onEnd: () => (ends.push('a'), b.close()) });
    b.listen({ onEnd: () => (ends.push('b'), a.close()) });
    a.close();
    expect(ends).toEqual(['a', 'b']);
  });
});
