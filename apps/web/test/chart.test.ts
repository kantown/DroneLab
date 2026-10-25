import { describe, expect, it, vi } from 'vitest';

import {
  crosshairKey,
  everyNth,
  formatDeg,
  formatSigned,
  growPath,
  linePath,
  linearScale,
  nearestIndex,
  niceStep,
  niceTicks,
  stableDomain,
} from '../src/chart';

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

  it('returns just the ends of a span too small for its step to be printed or counted', () => {
    // Neighbouring doubles near 5.7e16 (a 1e15 rad roll, in degrees) are 8 apart.
    expect(niceTicks(5.7e16, 5.7e16 + 16, 6)).toEqual([5.7e16, 5.7e16 + 16]);
    expect(niceTicks(0, 1e-200, 2)).toEqual([0, 1e-200]);
  });
});

describe('niceStep', () => {
  it('rounds up to 1, 2 or 5 x 10^n', () => {
    expect([0.3, 1, 1.5, 4.6, 5, 7, 23].map(niceStep)).toEqual([0.5, 1, 2, 5, 5, 10, 50]);
  });
});

describe('stableDomain', () => {
  const none = [Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY] as const;

  it('rounds the base out to whole units with some headroom', () => {
    expect(stableDomain([-1, 20], ...none)).toEqual([-5, 25]);
    const [lo, hi] = stableDomain([-0.1, 0.1], ...none);
    expect(lo).toBeCloseTo(-0.15, 9);
    expect(hi).toBeCloseTo(0.15, 9);
  });

  it('holds still while the data stays inside it', () => {
    expect(stableDomain([-1, 20], -3.5, 23)).toEqual([-5, 25]);
  });

  it('grows by whole units of the base once the data leaves it', () => {
    expect(stableDomain([-1, 20], -4, 20)).toEqual([-10, 25]);
    expect(stableDomain([-1, 20], -1, 61)).toEqual([-5, 65]);
  });

  it('gives an empty base a unit to work with', () => {
    const [lo, hi] = stableDomain([0, 0], ...none);
    expect(lo).toBeLessThan(0);
    expect(hi).toBeGreaterThan(0);
  });
});

describe('growPath', () => {
  const items = [0, 1, 2, 3, 4].map((v) => ({ v }));
  const point = (item: { v: number }) => [item.v, item.v * 2] as const;

  it('draws the same path as linePath', () => {
    expect(growPath(null, items, point)?.d).toBe(linePath(items.map(point)));
    expect(growPath(null, [], point)).toBeNull();
  });

  it('maps only the new items when the list grew at its end', () => {
    const prev = growPath(null, items.slice(0, 3), point);
    const spy = vi.fn(point);
    expect(growPath(prev, items, spy)?.d).toBe(linePath(items.map(point)));
    expect(spy).toHaveBeenCalledTimes(2);
  });

  it('starts over for a new list or a shorter one', () => {
    const prev = growPath(null, items, point);
    const fresh = items.map(({ v }) => ({ v: v + 10 }));
    expect(growPath(prev, fresh, point)?.d).toBe(linePath(fresh.map(point)));
    expect(growPath(prev, items.slice(0, 2), point)?.d).toBe(linePath(items.slice(0, 2).map(point)));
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

  it('breaks the line at a point that is not finite and starts it again after', () => {
    expect(
      linePath([
        [0, NaN],
        [1, 1],
        [2, 2],
        [3, NaN],
        [4, Infinity],
        [5, 5],
        [Infinity, 6],
        [7, 7],
      ]),
    ).toBe('M1.0,1.0L2.0,2.0M5.0,5.0M7.0,7.0');
    expect(linePath([[0, NaN]])).toBe('');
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

  it('keeps every item for an n under 1', () => {
    expect(everyNth([0, 1, 2], 0)).toEqual([0, 1, 2]);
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

describe('formatSigned', () => {
  it('signs both directions and leaves a value that rounds to zero unsigned', () => {
    expect(formatSigned(3.2, 1)).toBe('+3.2');
    expect(formatSigned(-0.3449, 2)).toBe('-0.34');
    expect(formatSigned(0, 2)).toBe('0.00');
    expect(formatSigned(-0.0004, 3)).toBe('0.000');
    expect(formatSigned(0.0004, 3)).toBe('0.000');
    expect(formatSigned(-0, 0)).toBe('0');
  });
});
