import type { AxisEventAt, AxisSample } from '@dronelab/scenarios';
import { rollRecovery } from '@dronelab/scenarios';
import { renderToStaticMarkup } from 'react-dom/server';
import { expect, it } from 'vitest';

import { PidChartView } from '../src/PidChart';
import { levelEstimate, levelImu } from './samples';

const DURATION_S = 4;
const CONTROL_DT_S = 0.5;
// Halfway through the run: t = 0..2 s of 4 s.
const samples: AxisSample[] = [0, 1, 2, 3, 4].map((k) => ({
  tS: k * CONTROL_DT_S,
  rollRad: 0,
  rollRateRadS: 0,
  targetRollRad: 0,
  imu: levelImu,
  output: { motorLeft: 0.5, motorRight: 0.5, rollPid: { p: -0.1 * k, i: 0.01 * k, d: 0.02, out: 0 }, flags: 0, ...levelEstimate },
}));
const retune = (tick: number, kp: number): AxisEventAt => ({
  tick,
  event: { kind: 'params', flight: { ...rollRecovery.flight, roll: { ...rollRecovery.flight.roll, kp } } },
});

// The plot spans x = 48..584 for t = 0..4 s.
const xAt = (tS: number) => 48 + (536 * tS) / DURATION_S;

const render = ({ hoverS = null, events = [], data = samples }: { hoverS?: number | null; events?: AxisEventAt[]; data?: AxisSample[] } = {}) =>
  renderToStaticMarkup(
    <PidChartView
      samples={data}
      events={events}
      durationS={DURATION_S}
      controlDtS={CONTROL_DT_S}
      width={600}
      hoverS={hoverS}
      onHover={() => {}}
    />,
  );

const path = (html: string, term: string) => new RegExp(`class="line series-${term}" d="([^"]*)"`).exec(html)?.[1];

it('draws P, I and D as paths through every sample', () => {
  const html = render();
  for (const term of ['p', 'i', 'd']) {
    const d = path(html, term) ?? '';
    expect(d.startsWith('M')).toBe(true);
    expect(d.split('L')).toHaveLength(samples.length);
  }
});

it('keeps x on [0, durationS] while the run is in progress, so it lines up with the roll chart', () => {
  const html = render();
  const lastX = Number(/L([\d.]+),[\d.]+$/.exec(path(html, 'p') ?? '')?.[1]);
  expect(lastX).toBeCloseTo(xAt(2), 0);
  expect(html).toContain('>4 s<');
});

it('has its own y axis in output units, with 0 on it and no degrees', () => {
  const html = render();
  expect(html).toContain('>0<');
  expect(html).toContain('>-0.4<');
  expect(html).not.toContain('°');
});

it('marks each tick with a params event once, at tick * controlDtS, and ignores disturbances', () => {
  const events: AxisEventAt[] = [
    retune(1, 0.3),
    retune(1, 0.31),
    { tick: 3, event: { kind: 'disturb', deltaRollRateRadS: 0.1 } },
    retune(4, 0.2),
  ];
  const html = render({ events });
  const markers = [...html.matchAll(/class="gain-change-marker" x1="([\d.]+)" x2="([\d.]+)"/g)];
  expect(markers.map((m) => Number(m[1]))).toEqual([xAt(0.5), xAt(2)]);
  expect(markers.every((m) => m[1] === m[2])).toBe(true);
  expect(html).toContain('with 2 gain changes marked');
  expect(render({ events: [retune(1, 0.3)] })).toContain('with 1 gain change marked');
});

it('leaves an infinite term out of the y axis, so the rest of the chart still draws', () => {
  const data = samples.map((s, k) => (k === 3 ? { ...s, output: { ...s.output, rollPid: { ...s.output.rollPid, p: -Infinity } } } : s));
  const html = render({ data });
  expect(html).toContain('>0<');
  expect(path(html, 'i')).not.toMatch(/NaN|Infinity/);
  expect(path(html, 'd')).not.toMatch(/NaN|Infinity/);
});

it('draws axes and empty paths before the first tick', () => {
  const html = render({ data: [] });
  expect(path(html, 'p')).toBe('');
  expect(html).toContain('>0<');
  expect(html).toContain('>4 s<');
  expect(html).toContain('with 0 gain changes marked');
});

it.each<[string, AxisSample[]]>([
  ['before the first tick', []],
  ['when every term is zero', samples.map((s) => ({ ...s, output: { ...s.output, rollPid: { p: 0, i: 0, d: 0, out: 0 } } }))],
])('keeps the y axis open %s instead of collapsing it onto the bottom axis', (_, data) => {
  const html = render({ data });
  expect([...html.matchAll(/text-anchor="end">[^<]+</g)].length).toBeGreaterThan(2);

  // The plot spans y = 12..168, with the bottom axis at 168.
  const zeroY = Number(/y="([\d.]+)" dy="0.32em" text-anchor="end">0</.exec(html)?.[1]);
  expect(zeroY).toBeGreaterThan(12 + 20);
  expect(zeroY).toBeLessThan(168 - 20);
  for (const term of ['p', 'i', 'd']) {
    const ys = [...(path(html, term) ?? '').matchAll(/,([\d.]+)/g)].map((m) => Number(m[1]));
    expect(ys).toHaveLength(data.length);
    expect(ys.every((y) => Math.abs(y - zeroY) < 0.1)).toBe(true);
  }
});

it('draws a run as long as a recording may hold, with more values than a call takes as arguments', () => {
  // The recording cap of 300000 ticks, plus the sample at tick 0.
  const n = 300_001;
  const data = Array.from({ length: n }, (_, k) => ({
    tS: 0,
    rollRad: 0,
    rollRateRadS: 0,
    targetRollRad: 0,
    imu: levelImu,
    output: { motorLeft: 0.5, motorRight: 0.5, rollPid: { p: -k / (n - 1), i: 0, d: 0, out: 0 }, flags: 0, ...levelEstimate },
  }));
  expect(render({ data })).toContain('>-1<');
});

it('shows no readout without hover', () => {
  expect(render()).not.toContain('tooltip');
});

it('shows every term at the hovered sample, signed, on the side with room', () => {
  const left = render({ hoverS: 0.5 });
  expect(left).toContain('t = 0.500 s');
  expect(left).toContain('<strong>-0.100</strong> P');
  expect(left).toContain('<strong>+0.010</strong> I');
  expect(left).toContain('<strong>+0.020</strong> D');
  expect(left).toMatch(/class="tooltip"[^>]*style="left:/);
  expect(left.match(/class="dot series-/g)).toHaveLength(3);

  // t = 2 s is past the middle of the 4 s axis.
  expect(render({ hoverS: 2 })).toMatch(/class="tooltip"[^>]*style="right:/);
});
