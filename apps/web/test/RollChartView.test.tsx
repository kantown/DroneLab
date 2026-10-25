import type { AxisSample } from '@dronelab/scenarios';
import { renderToStaticMarkup } from 'react-dom/server';
import { expect, it } from 'vitest';

import { RollChartView, type RollChartProps } from '../src/RollChart';
import { levelEstimate, levelImu } from './samples';

const DEG = Math.PI / 180;
const output = { motorLeft: 0.5, motorRight: 0.5, rollPid: { p: 0, i: 0, d: 0, out: 0 }, flags: 0, ...levelEstimate };
const samples: AxisSample[] = [0, 1, 2, 3, 4].map((k) => ({
  tS: k,
  rollRad: (20 - 5 * k) * DEG,
  rollRateRadS: 0,
  targetRollRad: 0,
  imu: levelImu,
  output,
}));

const scenario: RollChartProps['scenario'] = {
  durationS: 4,
  initial: { rollRad: 20 * DEG, rollRateRadS: 0 },
  targetRollRad: 0,
  criteria: { settledFromS: 2, maxSettledErrorRad: 1 * DEG },
};

const view = (props: Partial<RollChartProps> & { hoverS?: number | null } = {}) =>
  renderToStaticMarkup(
    <RollChartView samples={samples} scenario={scenario} width={600} hoverS={null} onHover={() => {}} {...props} />,
  );
const render = (hoverS: number | null) => view({ hoverS });

const yTicks = (html: string) => [...html.matchAll(/<line class="grid"[^>]* y1="([\d.]+)"[^>]*>.*?>([^<]+)<\/text>/g)].map((m) => `${m[2]}@${m[1]}`);

it('draws both series as paths through every sample', () => {
  const html = render(null);
  for (const series of ['series-roll', 'series-target']) {
    const d = new RegExp(`class="line ${series}" d="([^"]+)"`).exec(html)?.[1] ?? '';
    expect(d.startsWith('M')).toBe(true);
    expect(d.split('L')).toHaveLength(samples.length);
  }
});

it('labels the y axis in degrees and the x axis in seconds', () => {
  const html = render(null);
  expect(html).toContain('>20°<');
  expect(html).toContain('>0°<');
  expect(html).toContain('>4 s<');
});

it('draws the pass band from the settle time to the end', () => {
  const html = render(null);
  const band = /<rect class="band" x="([\d.]+)" width="([\d.]+)" y="([\d.]+)" height="([\d.]+)"/.exec(html);
  expect(band).not.toBeNull();
  const [, x, w, , h] = band!.map(Number);
  expect(x).toBeCloseTo(48 + (600 - 64) / 2, 6);
  expect(w).toBeCloseTo((600 - 64) / 2, 6);
  expect(h).toBeGreaterThan(0);
  expect(html).toContain('pass band ±1° from 2 s');
});

it('centres the pass band on the target', () => {
  const html = view({
    samples: samples.map((s) => ({ ...s, targetRollRad: 5 * DEG })),
    scenario: { ...scenario, targetRollRad: 5 * DEG },
  });
  const band = /<rect class="band"[^>]* y="([\d.]+)" height="([\d.]+)"/.exec(html);
  const y = Number(band?.[1]);
  const h = Number(band?.[2]);
  const targetY = Number(/class="line series-target" d="M[\d.]+,([\d.]+)/.exec(html)?.[1]);
  expect(y + h / 2).toBeCloseTo(targetY, 0);
});

it('shows no readout without hover', () => {
  expect(render(null)).not.toContain('tooltip');
});

it('shows every series at the sample nearest the hovered time, on the side with room', () => {
  expect(render(1.4)).toContain('t = 1.000 s');
  const left = render(1);
  expect(left).toContain('t = 1.000 s');
  expect(left).toContain('<strong>15.00°</strong> Roll');
  expect(left).toContain('<strong>0.00°</strong> Target');
  expect(left).toMatch(/class="tooltip"[^>]*style="left:/);

  expect(render(4)).toMatch(/class="tooltip"[^>]*style="right:/);
});

it('fixes the x axis to the run duration while the run is still short', () => {
  const html = view({ samples: samples.slice(0, 3) });
  expect(html).toContain('>4 s<');
  const lastX = Number(/class="line series-roll" d="[^"]*L([\d.]+),[\d.]+"/.exec(html)?.[1]);
  expect(lastX).toBeCloseTo(48 + (600 - 64) / 2, 0);
});

it('draws the axes and the pass band before the first sample', () => {
  const html = view({ samples: [] });
  expect(html).toContain('class="line series-roll" d=""');
  expect(html).toContain('>4 s<');
  expect(html).toContain('>20°<');
  expect(html).toContain('pass band ±1° from 2 s');
});

it('keeps the y axis still while the run stays inside the initial angle, target and pass band', () => {
  const overshoot = [20, 5, -2, -1, 0].map((deg, k) => ({ ...samples[0]!, tS: k, rollRad: deg * DEG }));
  const first = yTicks(view({ samples: overshoot.slice(0, 1) }));
  expect(first.length).toBeGreaterThan(2);
  for (let n = 0; n <= overshoot.length; n++) {
    expect(yTicks(view({ samples: overshoot.slice(0, n) }))).toEqual(first);
  }
});

it('widens the y axis for a sample outside it', () => {
  const kicked = [...samples, { ...samples[0]!, tS: 4, rollRad: -30 * DEG }];
  const html = view({ samples: kicked });
  expect(html).toContain('>-30°<');
  const kickY = Number(/class="line series-roll" d="[^"]*,([\d.]+)"/.exec(html)?.[1]);
  expect(kickY).toBeGreaterThan(12);
  expect(kickY).toBeLessThan(320 - 32);
});

it('leaves a non-finite sample out of the y axis', () => {
  const clean = yTicks(view());
  const broken = view({ samples: samples.map((s, k) => (k === 2 ? { ...s, rollRad: Number.NaN } : s)) });
  expect(broken).not.toContain('NaN°');
  expect(yTicks(broken)).toEqual(clean);
});
