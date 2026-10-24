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

// Steps of 1, 2 or 5 x 10^n, so tick labels stay round.
export function niceTicks(min: number, max: number, approxCount: number): number[] {
  const span = max - min;
  if (!(span > 0) || approxCount < 1) return [min];
  const raw = span / approxCount;
  const magnitude = 10 ** Math.floor(Math.log10(raw));
  const step = [1, 2, 5, 10].map((m) => m * magnitude).find((s) => s >= raw) ?? 10 * magnitude;
  // Rounding to the step's decimals turns 3 * 0.1 = 0.30000000000000004 back into 0.3, and -0 into 0.
  const decimals = Math.max(0, -Math.floor(Math.log10(step)));
  const ticks: number[] = [];
  for (let i = Math.ceil(min / step); i <= Math.floor(max / step + 1e-9); i++) {
    ticks.push(Number((i * step).toFixed(decimals)));
  }
  return ticks;
}

export function linePath(points: readonly (readonly [number, number])[]): string {
  return points.map(([x, y], i) => `${i === 0 ? 'M' : 'L'}${x.toFixed(1)},${y.toFixed(1)}`).join('');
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

export function everyNth<T>(items: readonly T[], n: number): T[] {
  return items.filter((_, i) => i % n === 0);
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
