import { describe, expect, it } from 'vitest';

import { advanceClock, MAX_FRAME_S, progressPercent, simTimeS, SPEEDS } from '../src/clock';

const DT = 0.002;

describe('advanceClock', () => {
  it('runs the whole ticks that are due and carries the rest', () => {
    expect(advanceClock(0, 0.005, 1, DT)).toEqual({ ticks: 2, carry: expect.closeTo(0.5, 9) });
    expect(advanceClock(0.5, 0.003, 1, DT)).toEqual({ ticks: 2, carry: expect.closeTo(0, 9) });
  });

  it('scales wall time by the speed', () => {
    expect(advanceClock(0, 0.02, 10, DT).ticks).toBe(100);
    expect(advanceClock(0, 0.02, 0.1, DT).ticks).toBe(1);
  });

  it('runs exactly speed x wall time over many frames', () => {
    for (const speed of SPEEDS) {
      let carry = 0;
      let ticks = 0;
      for (let i = 0; i < 600; i++) {
        const advanced = advanceClock(carry, 1 / 60, speed, DT);
        carry = advanced.carry;
        ticks += advanced.ticks;
      }
      expect(ticks).toBe((10 * speed) / DT);
    }
  });

  it('does not lose a tick to float division', () => {
    expect((0.086 * 1) / DT).toBeLessThan(43);
    expect(advanceClock(0, 0.086, 1, DT).ticks).toBe(43);
    expect(advanceClock(0, 0.043, 2, DT).ticks).toBe(43);
  });

  it('keeps the carry in [0, 1)', () => {
    expect(advanceClock(0, 0.086, 1, DT).carry).toBe(0);
    for (const speed of SPEEDS) {
      for (let ms = 1; ms <= 100; ms++) {
        const { carry } = advanceClock(0, ms / 1000, speed, DT);
        expect(carry).toBeGreaterThanOrEqual(0);
        expect(carry).toBeLessThan(1);
      }
    }
  });

  it('counts at most MAX_FRAME_S of wall time per frame and none for a clock that ran backwards', () => {
    expect(advanceClock(0, 30, 1, DT).ticks).toBe(MAX_FRAME_S / DT);
    expect(advanceClock(0, 30, 10, DT).ticks).toBe((10 * MAX_FRAME_S) / DT);
    expect(advanceClock(0.25, -1, 1, DT)).toEqual({ ticks: 0, carry: 0.25 });
  });
});

describe('simTimeS', () => {
  it('is the time of the next tick, held at the duration once the last tick has run', () => {
    expect(simTimeS(0, DT, 10)).toBe(0);
    expect(simTimeS(1, DT, 10)).toBe(DT);
    expect(simTimeS(5000, DT, 10)).toBe(10);
    expect(simTimeS(5001, DT, 10)).toBe(10);
  });
});

describe('progressPercent', () => {
  it('counts ticks done out of the run and reaches 100 only when the last tick has run', () => {
    expect(progressPercent(0, DT, 10)).toBe(0);
    expect(progressPercent(2501, DT, 10)).toBe(50);
    expect(progressPercent(5000, DT, 10)).toBe(99);
    expect(progressPercent(5001, DT, 10)).toBe(100);
  });
});
