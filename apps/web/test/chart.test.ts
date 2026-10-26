import { describe, expect, it, vi } from 'vitest';

import {
  crosshairKey,
  everyNth,
  extendPaths,
  extendValues,
  formatDeg,
  formatSigned,
  growPath,
  linePath,
  linearScale,
  nearestIndex,
  niceStep,
  niceTicks,
  roundedDomain,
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

interface Item {
  tS: number;
  a: number;
  b: number;
}

const items: Item[] = [
  { tS: 0, a: 1, b: -2 },
  { tS: 1, a: NaN, b: 3 },
  { tS: 2, a: 4, b: Infinity },
  { tS: 3, a: -5, b: 0.5 },
  { tS: 4, a: 2, b: NaN },
  { tS: 5, a: 3, b: 1 },
];
const lines = [{ value: (i: Item) => i.a }, { value: (i: Item) => i.b }];
const fresh = (list: readonly Item[]) => extendValues(null, list, lines);
const plain = (v: ReturnType<typeof fresh>) => ({ count: v.count, last: v.last, times: [...v.times], values: v.values.map((a) => [...a]), lo: v.lo, hi: v.hi });

describe('extendValues', () => {
  it('holds each series at each item, with the extremes of the finite values', () => {
    expect(plain(fresh(items))).toEqual({
      count: 6,
      last: items[5],
      times: [0, 1, 2, 3, 4, 5],
      values: [
        [1, NaN, 4, -5, 2, 3],
        [-2, 3, Infinity, 0.5, NaN, 1],
      ],
      lo: -5,
      hi: 4,
    });
    expect(plain(fresh([]))).toMatchObject({ count: 0, lo: Infinity, hi: -Infinity });
  });

  it('computes only the new items of a list that grew, ending as a fresh computation would', () => {
    const value = vi.fn((i: Item) => i.a);
    const counted = [{ value }];
    let cache = extendValues(null, items.slice(0, 2), counted);
    for (const n of [2, 4, 6]) cache = extendValues(cache, items.slice(0, n), counted);
    expect(value).toHaveBeenCalledTimes(6);
    expect(plain(cache)).toEqual(plain(extendValues(null, items, counted)));
  });

  it('starts afresh on other series, other items or fewer of them', () => {
    const cache = fresh(items.slice(0, 4));
    expect(extendValues(cache, items.slice(0, 5), [lines[1]!]).values).toEqual([[-2, 3, Infinity, 0.5, NaN]]);
    const others = items.map((i) => ({ ...i, a: i.a * 10 }));
    expect(plain(extendValues(cache, others.slice(0, 5), lines))).toEqual(plain(fresh(others.slice(0, 5))));
    expect(plain(extendValues(cache, items.slice(0, 3), lines))).toEqual(plain(fresh(items.slice(0, 3))));
  });

  it('stays aligned when extended from a cache that a thrown-away render already ran ahead of', () => {
    const cache = fresh(items.slice(0, 3));
    extendValues(cache, items, lines);
    expect(plain(extendValues(cache, items.slice(0, 4), lines))).toEqual(plain(fresh(items.slice(0, 4))));
  });
});

describe('extendPaths', () => {
  const x = linearScale([0, 5], [0, 50]);
  const y = linearScale([-5, 5], [100, 0]);
  const expected = (list: readonly Item[], line: (i: Item) => number) => linePath(list.map((i) => [x(i.tS), y(line(i))]));

  it('draws each series as linePath does, broken at values that are not finite', () => {
    const paths = extendPaths(null, fresh(items), x, y);
    expect(paths.d).toEqual([expected(items, (i) => i.a), expected(items, (i) => i.b)]);
  });

  it('appends while the values grow under the same scales, a break carried across frames', () => {
    let values = fresh(items.slice(0, 2));
    let paths = extendPaths(null, values, x, y);
    // Item 1 is a gap in the first series, so its next point starts a new line in the next frame.
    expect(paths.broken).toEqual([true, false]);
    const before = paths.d[0]!;
    for (const n of [3, 5, 6]) {
      values = extendValues(values, items.slice(0, n), lines);
      paths = extendPaths(paths, values, x, y);
    }
    expect(paths.d[0]!.startsWith(before)).toBe(true);
    expect(paths.d).toEqual([expected(items, (i) => i.a), expected(items, (i) => i.b)]);
  });

  it('draws afresh on a new scale or new values', () => {
    const values = fresh(items);
    const paths = extendPaths(null, values, x, y);
    const taller = linearScale([-10, 10], [100, 0]);
    expect(extendPaths(paths, values, x, taller).d[0]).toBe(linePath(items.map((i) => [x(i.tS), taller(i.a)])));
    const wider = linearScale([0, 5], [0, 80]);
    expect(extendPaths(paths, values, wider, y).d[0]).toBe(linePath(items.map((i) => [wider(i.tS), y(i.a)])));
    const others = fresh(items.map((i) => ({ ...i, a: -i.a })));
    expect(extendPaths(paths, others, x, y).d[0]).toBe(expected(items, (i) => -i.a));
    const fewer = fresh(items.slice(0, 2));
    expect(extendPaths(extendPaths(null, values, x, y), { ...values, count: 2 }, x, y).d).toEqual(extendPaths(null, fewer, x, y).d);
  });

  it('breaks a series with a period where it jumps by more than half of it, across frames too', () => {
    const turn = [170, 179, -179, -170, -100, 0, 179].map((v, i) => ({ tS: i * 0.5, a: v, b: v }));
    const wide = linearScale([-180, 180], [100, 0]);
    const all = fresh(turn);
    const paths = extendPaths(null, all, x, wide, [360]);
    const segments = (d: string) => d.split('M').filter(Boolean).length;
    // 179 to -179 wraps; -100 to 0 and 0 to 179 are under half a turn.
    expect(segments(paths.d[0]!)).toBe(2);
    expect(paths.d[1]).toBe(linePath(turn.map((i) => [x(i.tS), wide(i.b)])));
    const early = fresh(turn.slice(0, 2));
    const first = extendPaths(null, early, x, wide, [360]);
    const grown = extendPaths(first, extendValues(early, turn, lines), x, wide, [360]);
    expect(grown.d[0]!.startsWith(first.d[0]!)).toBe(true);
    expect(grown.d[0]).toBe(paths.d[0]);
    expect(segments(extendPaths(null, all, x, wide, [720]).d[0]!)).toBe(1);
  });
});

describe('roundedDomain', () => {
  it('pads by a twentieth of the span and rounds out to whole steps of about a twentieth of it', () => {
    expect(roundedDomain(0, 10)).toEqual([-1, 11]);
    const [lo, hi] = roundedDomain(-3, 0);
    expect(lo).toBeCloseTo(-3.2, 9);
    expect(hi).toBeCloseTo(0.2, 9);
  });

  it('holds still while the data grows inside a step', () => {
    expect(roundedDomain(0, 10.3)).toEqual(roundedDomain(0, 10));
    expect(roundedDomain(-0.3, 10)).toEqual(roundedDomain(0, 10));
  });

  it('keeps an all-zero run from collapsing the axis', () => {
    const [lo, hi] = roundedDomain(0, 0);
    expect(lo).toBeLessThan(0);
    expect(hi).toBeGreaterThan(0);
  });
});
