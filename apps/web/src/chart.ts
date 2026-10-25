export type Interval = readonly [number, number];

export interface Scale {
  (value: number): number;
  invert(pixel: number): number;
}

export function linearScale(domain: Interval, range: Interval): Scale {
  const [d0, d1] = domain;
  const [r0, r1] = range;
  const k = d1 === d0 ? 0 : (r1 - r0) / (d1 - d0);
  const scale = ((value: number) => r0 + (value - d0) * k) as Scale;
  scale.invert = (pixel) => (k === 0 ? d0 : d0 + (pixel - r0) / k);
  return scale;
}

// The smallest 1, 2 or 5 x 10^n that is at least `raw`, so tick labels stay round.
export function niceStep(raw: number): number {
  const magnitude = 10 ** Math.floor(Math.log10(raw));
  return [1, 2, 5, 10].map((m) => m * magnitude).find((s) => s >= raw) ?? 10 * magnitude;
}

export function niceTicks(min: number, max: number, approxCount: number): number[] {
  const span = max - min;
  if (!(span > 0) || approxCount < 1) return [min];
  const step = niceStep(span / approxCount);
  const first = Math.ceil(min / step);
  const last = Math.floor(max / step + 1e-9);
  // Rounding to the step's decimals turns 3 * 0.1 = 0.30000000000000004 back into 0.3, and -0 into 0.
  const decimals = Math.max(0, -Math.floor(Math.log10(step)));
  // Past 2^52 steps from 0 neighbouring multiples of the step round to the same double, so i++ would
  // stop moving, and toFixed takes at most 100 decimals: a span that small next to its values (or that
  // small at all) gets just its ends.
  if (!(Math.max(Math.abs(first), Math.abs(last)) < 2 ** 52 && decimals <= 100)) return [min, max];
  const ticks: number[] = [];
  for (let i = first; i <= last; i++) ticks.push(Number((i * step).toFixed(decimals)));
  return ticks;
}

// Covers `base` and the data, rounded out to whole units sized from `base` alone: the domain holds
// still while the data stays inside it and then grows by whole units, so a live run does not rescale
// every frame. No data is dataMin = Infinity, dataMax = -Infinity.
export function stableDomain(base: Interval, dataMin: number, dataMax: number): Interval {
  const span = base[1] - base[0];
  const unit = niceStep((span > 0 ? span : 1) / 8);
  const pad = unit / 4;
  return [
    Math.floor((Math.min(base[0], dataMin) - pad) / unit) * unit,
    Math.ceil((Math.max(base[1], dataMax) + pad) / unit) * unit,
  ];
}

const segment = (x: number, y: number, first: boolean) => `${first ? 'M' : 'L'}${x.toFixed(1)},${y.toFixed(1)}`;

// A point that is not finite (a value with nothing to show yet, or a float32 overflow) breaks the
// line there, and the next finite point starts it again.
export function linePath(points: readonly (readonly [number, number])[]): string {
  let d = '';
  let broken = true;
  for (const [x, y] of points) {
    if (!Number.isFinite(x) || !Number.isFinite(y)) {
      broken = true;
      continue;
    }
    d += segment(x, y, broken);
    broken = false;
  }
  return d;
}

export interface GrowingPath<T> {
  d: string;
  count: number;
  last: T;
}

// linePath that appends to `prev` when `items` only grew at its end, so a run growing every frame
// costs only its new points. A new run brings new item objects, and a shorter list has no item at the
// old last index, so either fails the identity check and is drawn afresh.
export function growPath<T extends object>(
  prev: GrowingPath<T> | null,
  items: readonly T[],
  point: (item: T) => readonly [number, number],
): GrowingPath<T> | null {
  const last = items[items.length - 1];
  if (last === undefined) return null;
  const extend = prev !== null && items[prev.count - 1] === prev.last;
  let d = extend ? prev.d : '';
  for (const item of items.slice(extend ? prev.count : 0)) {
    const [x, y] = point(item);
    d += segment(x, y, d === '');
  }
  return { d, count: items.length, last };
}

export function nearestIndex(sorted: readonly number[], value: number): number {
  let lo = 0;
  let hi = sorted.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if ((sorted[mid] ?? 0) < value) lo = mid;
    else hi = mid;
  }
  return Math.abs((sorted[hi] ?? 0) - value) < Math.abs((sorted[lo] ?? 0) - value) ? hi : lo;
}

// An n under 1, as from a controller slower than the table's interval, keeps every item.
export function everyNth<T>(items: readonly T[], n: number): T[] {
  const step = Math.max(1, n);
  return items.filter((_, i) => i % step === 0);
}

// Arrow keys move the crosshair by `step` samples, Home/End jump to the ends, Escape hides it.
export function crosshairKey(key: string, current: number | null, length: number, step: number): number | null | undefined {
  const last = length - 1;
  switch (key) {
    case 'ArrowRight':
      return Math.min(last, (current ?? -step) + step);
    case 'ArrowLeft':
      return Math.max(0, (current ?? last + step) - step);
    case 'Home':
      return 0;
    case 'End':
      return last;
    case 'Escape':
      return null;
    default:
      return undefined;
  }
}

export function formatDeg(deg: number, digits = 0): string {
  const text = deg.toFixed(digits);
  return `${/^-0(\.0+)?$/.test(text) ? text.slice(1) : text}°`;
}

// Always signed, as in the spec's controller readout (+3.20, -0.34), except a value that rounds to 0.
export function formatSigned(value: number, digits: number): string {
  const text = Math.abs(value).toFixed(digits);
  if (/^0(\.0+)?$/.test(text)) return text;
  return `${value < 0 ? '-' : '+'}${text}`;
}
