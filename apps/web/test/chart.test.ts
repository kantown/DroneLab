import { describe, expect, it } from 'vitest';

import { crosshairKey, everyNth, formatDeg, linePath, linearScale, nearestIndex, niceTicks } from '../src/chart';

describe('linearScale', () => {
  const scale = linearScale([0, 10], [50, 250]);

  it('maps the domain onto the range', () => {
    expect([scale(0), scale(5), scale(10)]).toEqual([50, 150, 250]);
  });

  it('maps a reversed range, as used for y', () => {
    expect(linearScale([0, 10], [300, 0])(10)).toBe(0);
  });

  it('inverts pixels back to values', () => {
    expect(scale.invert(150)).toBe(5);
  });

  it('collapses a zero-width domain onto its start', () => {
    const flat = linearScale([3, 3], [0, 100]);
    expect(flat(3)).toBe(0);
    expect(flat.invert(40)).toBe(3);
  });
});

describe('niceTicks', () => {
  it('uses 1/2/5 steps', () => {
    expect(niceTicks(-2, 21, 5)).toEqual([0, 5, 10, 15, 20]);
    expect(niceTicks(0, 10, 5)).toEqual([0, 2, 4, 6, 8, 10]);
    expect(niceTicks(0, 10, 10)).toEqual([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10]);
  });

  it('includes negative ticks', () => {
    expect(niceTicks(-12, 3, 3)).toEqual([-10, -5, 0]);
  });

  it('returns the single value for an empty span or no requested ticks', () => {
    expect(niceTicks(4, 4, 5)).toEqual([4]);
    expect(niceTicks(-5, 5, 0)).toEqual([-5]);
  });

  it('keeps the end tick despite float division and prints it round', () => {
    expect(niceTicks(0, 0.3, 3)).toEqual([0, 0.1, 0.2, 0.3]);
  });
});

describe('linePath', () => {
  it('starts with M and continues with L', () => {
    expect(
      linePath([
        [0, 1],
        [2.25, 3],
      ]),
    ).toBe('M0.0,1.0L2.3,3.0');
  });
});

describe('nearestIndex', () => {
  const xs = [0, 1, 2, 3];

  it('picks the closest sample', () => {
    expect(nearestIndex(xs, 1.4)).toBe(1);
    expect(nearestIndex(xs, 1.6)).toBe(2);
  });

  it('clamps outside the range', () => {
    expect(nearestIndex(xs, -5)).toBe(0);
    expect(nearestIndex(xs, 99)).toBe(3);
  });
});

describe('everyNth', () => {
  it('keeps the first item and every nth after it', () => {
    expect(everyNth([0, 1, 2, 3, 4, 5, 6], 3)).toEqual([0, 3, 6]);
  });
});

describe('crosshairKey', () => {
  it('steps right from nothing to the first sample, then by step', () => {
    expect(crosshairKey('ArrowRight', null, 10, 3)).toBe(0);
    expect(crosshairKey('ArrowRight', 0, 10, 3)).toBe(3);
    expect(crosshairKey('ArrowRight', 8, 10, 3)).toBe(9);
  });

  it('steps left from nothing to the last sample, then by step', () => {
    expect(crosshairKey('ArrowLeft', null, 10, 3)).toBe(9);
    expect(crosshairKey('ArrowLeft', 9, 10, 3)).toBe(6);
    expect(crosshairKey('ArrowLeft', 1, 10, 3)).toBe(0);
  });

  it('jumps with Home/End, hides with Escape, ignores other keys', () => {
    expect(crosshairKey('Home', 5, 10, 3)).toBe(0);
    expect(crosshairKey('End', 5, 10, 3)).toBe(9);
    expect(crosshairKey('Escape', 5, 10, 3)).toBeNull();
    expect(crosshairKey('a', 5, 10, 3)).toBeUndefined();
  });
});

describe('formatDeg', () => {
  it('formats with a degree sign and never shows -0', () => {
    expect(formatDeg(20)).toBe('20°');
    expect(formatDeg(-0.001, 2)).toBe('0.00°');
    expect(formatDeg(-0)).toBe('0°');
    expect(formatDeg(1.234, 2)).toBe('1.23°');
  });
});
