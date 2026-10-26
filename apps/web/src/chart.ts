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

// Padded, and rounded out to whole steps of about a twentieth of the span: the domain holds still while
// new data stays inside it, so a live run redraws its paths only when it grows past a step, and the
// steps are fine enough that the data still fills most of the plot.
export function roundedDomain(lo: number, hi: number): Interval {
  // A floor on the padding keeps an all-zero run (or no samples yet) from collapsing the axis.
  const pad = Math.max(0.05 * (hi - lo), 0.01);
  const step = niceStep((hi - lo + 2 * pad) / 20);
  return [Math.floor((lo - pad) / step) * step, Math.ceil((hi + pad) / step) * step];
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

// Each series' value at each item, kept as a run grows so that a frame computes its new items alone.
// A new run brings new item objects, and a shorter or other list has no item at the old last index,
// so either fails the identity check and is computed afresh, as is a new list of series.
export interface SeriesValues<T, L> {
  series: readonly L[];
  count: number;
  last: T | undefined;
  times: number[];
  values: number[][];
  // Over the finite values only, so a float32 overflow in the core leaves the rest of a chart readable;
  // Infinity and -Infinity while there are none.
  lo: number;
  hi: number;
}

export function extendValues<T extends { tS: number }, L extends { value(item: T): number }>(
  prev: SeriesValues<T, L> | null,
  items: readonly T[],
  series: readonly L[],
): SeriesValues<T, L> {
  const extend = prev !== null && prev.series === series && items[prev.count - 1] === prev.last;
  const next: SeriesValues<T, L> = extend
    ? { ...prev }
    : { series, count: 0, last: undefined, times: [], values: series.map(() => []), lo: Infinity, hi: -Infinity };
  // Written by index and cut to length, so arrays left ahead by a render React threw away stay aligned.
  for (let i = next.count; i < items.length; i++) {
    const item = items[i]!;
    next.times[i] = item.tS;
    series.forEach((line, k) => {
      const v = line.value(item);
      next.values[k]![i] = v;
      if (!Number.isFinite(v)) return;
      next.lo = Math.min(next.lo, v);
      next.hi = Math.max(next.hi, v);
    });
  }
  next.times.length = items.length;
  for (const values of next.values) values.length = items.length;
  next.count = items.length;
  next.last = items[items.length - 1];
  return next;
}

// linePath of each series in `data`, appending to `prev` while the values only grew and the scales
// held, so a frame formats its new points alone. A series with a period, an angle wrapped into one
// turn, also breaks where it jumps by more than half of it, rather than drawing across the plot.
export interface SeriesPaths {
  values: number[][];
  x: Scale;
  y: Scale;
  count: number;
  d: string[];
  broken: boolean[];
}

export function extendPaths(
  prev: SeriesPaths | null,
  data: Pick<SeriesValues<unknown, unknown>, 'count' | 'times' | 'values'>,
  x: Scale,
  y: Scale,
  periods: readonly (number | undefined)[] = [],
): SeriesPaths {
  const extend = prev !== null && prev.values === data.values && prev.x === x && prev.y === y && data.count >= prev.count;
  const start = extend ? prev.count : 0;
  const d = extend ? [...prev.d] : data.values.map(() => '');
  const broken = extend ? [...prev.broken] : data.values.map(() => true);
  data.values.forEach((values, k) => {
    const period = periods[k];
    for (let i = start; i < data.count; i++) {
      const v = values[i]!;
      const px = x(data.times[i]!);
      const py = y(v);
      if (!Number.isFinite(px) || !Number.isFinite(py)) {
        broken[k] = true;
        continue;
      }
      const wrapped = period !== undefined && Math.abs(v - values[i - 1]!) > period / 2;
      d[k] += segment(px, py, broken[k]! || wrapped);
      broken[k] = false;
    }
  });
  return { values: data.values, x, y, count: data.count, d, broken };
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
