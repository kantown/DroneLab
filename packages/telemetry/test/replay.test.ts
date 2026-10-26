import { describe, expect, it } from 'vitest';

import { REPLAY_SPEED_MAX, REPLAY_SPEED_MIN, ReplayTransport, type TimedChunk } from '../src';

const SPEEDS = [0.1, 0.5, 1, 2, 10];

function chunk(timeUs: number, ...values: number[]): TimedChunk {
  return { timeUs, bytes: Uint8Array.from(values) };
}

// Ticks of 2 ms, each a group of chunks sharing its time: arbitrary bytes, not frames.
function ticks(count: number, perTick = 1): TimedChunk[] {
  return Array.from({ length: count * perTick }, (_, i) =>
    chunk(Math.floor(i / perTick) * 2000, ...Array.from({ length: 1 + (i % 5) }, (_, j) => (i * 31 + j) & 0xff)),
  );
}

type Event = { bytes: number[]; atUs: number } | { discontinuityUs: number } | 'end';

function record(replay: ReplayTransport) {
  const events: Event[] = [];
  replay.listen({
    onBytes: (bytes) => events.push({ bytes: [...bytes], atUs: replay.timeUs }),
    onDiscontinuity: (discontinuityUs) => events.push({ discontinuityUs }),
    onEnd: () => events.push('end'),
  });
  return events;
}

function delivered(events: Event[]) {
  return events.flatMap((event) => (typeof event === 'object' && 'bytes' in event ? [event.bytes] : []));
}

function contents(chunks: TimedChunk[]) {
  return chunks.map((c) => [...c.bytes]);
}

describe('ReplayTransport', () => {
  it.each(SPEEDS)('at %s× delivers every chunk unchanged and in order once the playhead passes its time', (speed) => {
    const chunks = ticks(50, 3);
    const replay = new ReplayTransport(chunks);
    const events = record(replay);
    replay.speed = speed;
    replay.play();
    const wallDtS = 0.0007;
    let before = replay.timeUs;
    let steps = 0;
    const arrivals: { before: number; after: number }[] = [];
    while (!replay.ended && steps < 1e5) {
      const count = delivered(events).length;
      replay.advance(wallDtS);
      steps++;
      expect(replay.timeUs).toBeCloseTo(Math.min(replay.endUs, steps * wallDtS * speed * 1e6), 6);
      for (let i = count; i < delivered(events).length; i++) arrivals.push({ before, after: replay.timeUs });
      before = replay.timeUs;
    }
    expect(delivered(events)).toEqual(contents(chunks));
    chunks.forEach((c, i) => {
      expect(arrivals[i]!.after).toBeGreaterThanOrEqual(c.timeUs);
      // Not a step late: the playhead had not reached the chunk before this advance, except at the
      // very first advance, which also delivers what sits at the start.
      if (c.timeUs > chunks[0]!.timeUs) expect(arrivals[i]!.before).toBeLessThan(c.timeUs);
    });
    expect(events.at(-1)).toBe('end');
  });

  it('delivers a chunk exactly at its time, not before', () => {
    const replay = new ReplayTransport([chunk(0, 1), chunk(1000, 2)]);
    const events = record(replay);
    replay.play();
    replay.advance(0.000999);
    expect(delivered(events)).toEqual([[1]]);
    replay.advance(0.000001);
    expect(delivered(events)).toEqual([[1], [2]]);
  });

  it('starts at the first chunk and delivers nothing before the first advance, step or seek', () => {
    const replay = new ReplayTransport([chunk(5000, 1), chunk(5000, 2), chunk(7000, 3)]);
    const events = record(replay);
    expect(replay.startUs).toBe(5000);
    expect(replay.endUs).toBe(7000);
    expect(replay.timeUs).toBe(5000);
    expect(events).toEqual([]);
    replay.advance(0);
    expect(delivered(events)).toEqual([[1], [2]]);
  });

  it('refuses a chunk list whose times decrease, or a time that is not finite', () => {
    expect(() => new ReplayTransport([chunk(0), chunk(2000), chunk(1999)])).toThrow(
      'chunk 2 at 1999 µs comes before chunk 1 at 2000 µs',
    );
    expect(() => new ReplayTransport([chunk(0), chunk(NaN)])).toThrow('chunk 1 has time NaN µs');
    expect(() => new ReplayTransport([chunk(Infinity)])).toThrow('chunk 0 has time Infinity µs');
    expect(() => new ReplayTransport([chunk(0), chunk(0), chunk(3)])).not.toThrow();
  });

  it('holds while paused, and goes on from the same place when played again', () => {
    const chunks = ticks(10);
    const replay = new ReplayTransport(chunks);
    const events = record(replay);
    expect(replay.playing).toBe(false);
    replay.advance(1);
    expect(delivered(events)).toEqual(contents(chunks.slice(0, 1)));
    replay.play();
    replay.advance(0.003);
    expect(replay.timeUs).toBe(3000);
    replay.pause();
    replay.advance(1);
    expect(replay.timeUs).toBe(3000);
    expect(delivered(events)).toEqual(contents(chunks.slice(0, 2)));
    replay.play();
    replay.advance(0.001);
    expect(delivered(events)).toEqual(contents(chunks.slice(0, 3)));
  });

  it('steps exactly one group of chunks sharing a time, and moves the playhead to it', () => {
    const chunks = ticks(4, 3);
    const replay = new ReplayTransport(chunks);
    const events = record(replay);
    for (let tick = 0; tick < 4; tick++) {
      replay.step();
      expect(replay.timeUs).toBe(tick * 2000);
      expect(delivered(events)).toEqual(contents(chunks.slice(0, 3 * (tick + 1))));
    }
    expect(events.at(-1)).toBe('end');
    replay.step();
    expect(events.filter((event) => event === 'end')).toHaveLength(1);
  });

  it('steps from the middle of a tick to the next group', () => {
    const chunks = ticks(4, 2);
    const replay = new ReplayTransport(chunks);
    const events = record(replay);
    replay.play();
    replay.advance(0.0021);
    replay.pause();
    expect(delivered(events)).toEqual(contents(chunks.slice(0, 4)));
    replay.step();
    expect(replay.timeUs).toBe(4000);
    expect(delivered(events)).toEqual(contents(chunks.slice(0, 6)));
  });

  it('seeks forward by delivering everything skipped, in order, with no discontinuity', () => {
    const chunks = ticks(20, 2);
    const replay = new ReplayTransport(chunks);
    const events = record(replay);
    replay.step();
    replay.seek(25_000);
    expect(replay.timeUs).toBe(25_000);
    expect(events.every((event) => typeof event !== 'object' || 'bytes' in event)).toBe(true);
    expect(delivered(events)).toEqual(contents(chunks.filter((c) => c.timeUs <= 25_000)));
  });

  it('seeks back by signalling a discontinuity at the seek time, then resumes after it', () => {
    const chunks = ticks(20);
    const replay = new ReplayTransport(chunks);
    const events = record(replay);
    replay.seek(30_000);
    events.length = 0;
    replay.seek(9_000);
    expect(events).toEqual([{ discontinuityUs: 9_000 }]);
    expect(replay.timeUs).toBe(9_000);
    replay.step();
    expect(replay.timeUs).toBe(10_000);
    replay.seek(14_000);
    expect(delivered(events)).toEqual(contents(chunks.filter((c) => c.timeUs > 9_000 && c.timeUs <= 14_000)));
  });

  it('seeks back to a chunk time without delivering that chunk again', () => {
    const chunks = ticks(10);
    const replay = new ReplayTransport(chunks);
    const events = record(replay);
    replay.seek(10_000);
    events.length = 0;
    replay.seek(4_000);
    replay.step();
    expect(events).toEqual([{ discontinuityUs: 4_000 }, { bytes: [...chunks[3]!.bytes], atUs: 6_000 }]);
  });

  it('after any seeks, has delivered exactly what a straight play to the same time would', () => {
    const chunks = ticks(30, 2);
    const straight = new ReplayTransport(chunks);
    const expected = record(straight);
    straight.seek(41_000);

    const replay = new ReplayTransport(chunks);
    const events = record(replay);
    const kept: number[][] = [];
    replay.listen({
      onBytes: (bytes) => kept.push([...bytes]),
      // The consumer truncates to what had come up to the seek time.
      onDiscontinuity: (timeUs) => kept.splice(chunks.filter((c) => c.timeUs <= timeUs).length),
    });
    for (const timeUs of [12_000, 50_000, 3_000, 3_000, 58_000, 0, -5_000, 20_500, 41_000]) replay.seek(timeUs);
    expect(kept).toEqual(delivered(expected));
    expect(events.filter((event) => typeof event === 'object' && 'discontinuityUs' in event)).toHaveLength(3);
  });

  it('seeks back before the start, and plays everything from there', () => {
    const chunks = ticks(3);
    const replay = new ReplayTransport(chunks);
    const events = record(replay);
    replay.seek(4_000);
    events.length = 0;
    replay.seek(-1);
    expect(events).toEqual([{ discontinuityUs: -1 }]);
    replay.seek(4_000);
    expect(delivered(events)).toEqual(contents(chunks));
  });

  it('clamps the playhead to the end', () => {
    const replay = new ReplayTransport(ticks(3));
    replay.seek(1e9);
    expect(replay.timeUs).toBe(4_000);
    replay.seek(0);
    replay.play();
    replay.advance(10);
    expect(replay.timeUs).toBe(4_000);
  });

  it('delivers the last chunk before the end signal, and signals the end once a pass', () => {
    const chunks = ticks(5);
    const replay = new ReplayTransport(chunks);
    const events = record(replay);
    replay.seek(8_000);
    expect(events.at(-2)).toEqual({ bytes: [...chunks[4]!.bytes], atUs: 8_000 });
    expect(events.at(-1)).toBe('end');
    expect(replay.ended).toBe(true);
    replay.seek(8_000);
    replay.play();
    replay.advance(1);
    expect(events.filter((event) => event === 'end')).toHaveLength(1);

    replay.seek(2_000);
    expect(replay.ended).toBe(false);
    replay.seek(8_000);
    expect(events.filter((event) => event === 'end')).toHaveLength(2);
    expect(events.at(-2)).toEqual({ bytes: [...chunks[4]!.bytes], atUs: 8_000 });
  });

  it('gives a listener that starts listening during a discontinuity only what comes after it', () => {
    const chunks = ticks(5);
    const replay = new ReplayTransport(chunks);
    const late: Event[] = [];
    let added = false;
    replay.listen({
      onDiscontinuity: () => {
        if (added) return;
        added = true;
        replay.listen({
          onBytes: (bytes) => late.push({ bytes: [...bytes], atUs: replay.timeUs }),
          onDiscontinuity: (discontinuityUs) => late.push({ discontinuityUs }),
        });
      },
    });
    replay.seek(6_000);
    replay.seek(2_000);
    replay.step();
    expect(late).toEqual([{ bytes: [...chunks[2]!.bytes], atUs: 4_000 }]);
  });

  it('gives a listener that starts listening during the end no end of its own', () => {
    const replay = new ReplayTransport(ticks(2));
    const late: string[] = [];
    replay.listen({ onEnd: () => replay.listen({ onEnd: () => late.push('end') }) });
    replay.seek(2_000);
    expect(late).toEqual([]);
  });

  it('signals the end once when a listener steps again during it', () => {
    const replay = new ReplayTransport(ticks(2));
    const events = record(replay);
    replay.listen({ onEnd: () => replay.step() });
    replay.seek(2_000);
    expect(events.filter((event) => event === 'end')).toHaveLength(1);
  });

  it('does not end before the last chunk', () => {
    const replay = new ReplayTransport(ticks(5));
    const events = record(replay);
    replay.seek(6_000);
    expect(events).not.toContain('end');
    expect(replay.ended).toBe(false);
  });

  it('ends at once with no chunks', () => {
    const replay = new ReplayTransport([]);
    const events = record(replay);
    expect(replay.startUs).toBe(0);
    expect(replay.endUs).toBe(0);
    replay.step();
    expect(events).toEqual(['end']);
    replay.seek(-1);
    replay.step();
    expect(events).toEqual(['end', { discontinuityUs: -1 }, 'end']);
  });

  it('takes the timeline speeds and refuses others', () => {
    const replay = new ReplayTransport(ticks(2));
    expect(replay.speed).toBe(1);
    for (const speed of [REPLAY_SPEED_MIN, ...SPEEDS, REPLAY_SPEED_MAX]) {
      replay.speed = speed;
      expect(replay.speed).toBe(speed);
    }
    for (const speed of [0, 0.09, 10.01, -1, NaN, Infinity]) {
      expect(() => {
        replay.speed = speed;
      }).toThrow(`speed must be in [0.1, 10], got ${speed}`);
    }
  });

  it('refuses a wall time or seek time that is negative or not finite', () => {
    const replay = new ReplayTransport(ticks(2));
    for (const wallDtS of [-0.001, NaN, Infinity]) {
      expect(() => replay.advance(wallDtS)).toThrow(`wall time must be finite and not negative, got ${wallDtS} s`);
    }
    for (const timeUs of [NaN, Infinity, -Infinity]) {
      expect(() => replay.seek(timeUs)).toThrow(`seek time must be finite, got ${timeUs} µs`);
    }
  });

  it('copies the chunk list, so a later change to it does not change the playback', () => {
    const chunks = ticks(3);
    const replay = new ReplayTransport(chunks);
    const events = record(replay);
    const expected = contents(chunks);
    chunks.length = 1;
    replay.seek(4_000);
    expect(delivered(events)).toEqual(expected);
  });

  it('cannot send: a log has no device behind it', () => {
    const replay = new ReplayTransport([]);
    // @ts-expect-error ReplayTransport is a ByteSource only.
    expect(replay.send).toBeUndefined();
    expect('send' in replay).toBe(false);
  });
});
