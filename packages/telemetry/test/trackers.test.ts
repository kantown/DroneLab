import { describe, expect, it } from 'vitest';

import { SequenceTracker, TimestampTracker } from '../src';

const U32 = 2 ** 32;
const HALF = 2 ** 31;

describe('SequenceTracker', () => {
  it('at a file start expects 0, and tells the next frame, a gap, a duplicate and a repeat apart', () => {
    const tracker = new SequenceTracker('file');
    expect([0, 1, 4, 4, 2, 3, 5].map((s) => tracker.see(s))).toEqual([
      { kind: 'next' },
      { kind: 'next' },
      { kind: 'gap', lost: 2 },
      { kind: 'duplicate' },
      { kind: 'repeat' },
      { kind: 'repeat' },
      { kind: 'next' },
    ]);
  });

  it('at a file start counts a lost first frame as a gap of one', () => {
    expect(new SequenceTracker('file').see(1)).toEqual({ kind: 'gap', lost: 1 });
  });

  it('from a baseline takes the first frame as it comes', () => {
    const tracker = new SequenceTracker('baseline');
    expect(tracker.see(123_456)).toEqual({ kind: 'next' });
    expect(tracker.see(123_457)).toEqual({ kind: 'next' });
  });

  it('runs through the wrap at 2^32 with no gap', () => {
    const tracker = new SequenceTracker('baseline');
    expect([U32 - 2, U32 - 1, 0, 1].map((s) => tracker.see(s).kind)).toEqual(['next', 'next', 'next', 'next']);
    expect(tracker.see(U32 - 1)).toEqual({ kind: 'repeat' });
  });

  it('reads a step below 2^31 as a gap and one of 2^31 or more as a step back', () => {
    const gap = new SequenceTracker('baseline');
    gap.see(10);
    expect(gap.see(10 + HALF - 1)).toEqual({ kind: 'gap', lost: HALF - 2 });
    const back = new SequenceTracker('baseline');
    back.see(10);
    expect(back.see(10 + HALF)).toEqual({ kind: 'repeat' });
    expect(back.see(11)).toEqual({ kind: 'next' });
  });

  it('shows the highest sequence, and takes one to read on from', () => {
    const tracker = new SequenceTracker('baseline');
    expect(tracker.highest).toBeUndefined();
    tracker.see(7);
    tracker.see(5);
    expect(tracker.highest).toBe(7);
    const resumed = new SequenceTracker('baseline');
    resumed.highest = tracker.highest;
    expect([resumed.see(7), resumed.see(9)]).toEqual([{ kind: 'duplicate' }, { kind: 'gap', lost: 1 }]);
  });

  it('starts again on a reset', () => {
    const tracker = new SequenceTracker('file');
    tracker.see(0);
    tracker.see(1);
    tracker.reset('baseline');
    expect(tracker.see(0)).toEqual({ kind: 'next' });
    tracker.reset('file');
    expect(tracker.see(0)).toEqual({ kind: 'next' });
  });
});

describe('TimestampTracker', () => {
  it('unwraps across 2^32 µs', () => {
    const tracker = new TimestampTracker();
    expect([U32 - 3, U32 - 1, 1, 4].map((t) => tracker.see(t))).toEqual([U32 - 3, U32 - 1, U32 + 1, U32 + 4].map((timeUs) => ({ timeUs, stepBack: false })));
  });

  it('keeps the time at a step back, and measures the next frame from the last good one', () => {
    const tracker = new TimestampTracker();
    tracker.see(1000);
    tracker.see(5000);
    expect(tracker.see(2000)).toEqual({ timeUs: 5000, stepBack: true });
    expect(tracker.see(6000)).toEqual({ timeUs: 6000, stepBack: false });
  });

  it('reads a step of 2^31 µs or more as a step back', () => {
    const tracker = new TimestampTracker();
    tracker.see(0);
    expect(tracker.see(HALF - 1)).toEqual({ timeUs: HALF - 1, stepBack: false });
    expect(tracker.see(U32 - 1)).toEqual({ timeUs: HALF - 1, stepBack: true });
  });

  it('shows where the clock stands, and reads on from it as the tracker that gave it', () => {
    const tracker = new TimestampTracker();
    expect(tracker.timeUs).toBeUndefined();
    tracker.see(U32 - 10);
    tracker.see(5);
    tracker.see(1);
    expect(tracker.timeUs).toBe(U32 + 5);
    const resumed = new TimestampTracker();
    resumed.reset(tracker.timeUs);
    expect([resumed.see(3), resumed.see(9)]).toEqual([tracker.see(3), tracker.see(9)]);
  });

  it('unwraps after a reset near a time past a wrap', () => {
    const tracker = new TimestampTracker();
    tracker.reset(U32 + 5000.7);
    expect(tracker.see(6000)).toEqual({ timeUs: U32 + 6000, stepBack: false });
    tracker.reset();
    expect(tracker.see(7)).toEqual({ timeUs: 7, stepBack: false });
  });

  it('after a reset near a fractional time stands at the whole µs before it, and reads whole times on', () => {
    const tracker = new TimestampTracker();
    tracker.reset(10_000.7);
    expect(tracker.timeUs).toBe(10_000);
    expect([tracker.see(10_000), tracker.see(12_000)]).toEqual([
      { timeUs: 10_000, stepBack: false },
      { timeUs: 12_000, stepBack: false },
    ]);
    tracker.reset(U32 + 5000.7);
    expect(tracker.see(5000)).toEqual({ timeUs: U32 + 5000, stepBack: false });
  });
});
