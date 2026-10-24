import type { AxisSample } from '@dronelab/scenarios';
import { renderToStaticMarkup } from 'react-dom/server';
import { expect, it } from 'vitest';

import { RollChartView } from '../src/RollChart';

const DEG = Math.PI / 180;
const output = { motorLeft: 0.5, motorRight: 0.5, rollPid: { p: 0, i: 0, d: 0, out: 0 }, flags: 0 };
const samples: AxisSample[] = [0, 1, 2, 3, 4].map((k) => ({
  tS: k,
  rollRad: (20 - 5 * k) * DEG,
  rollRateRadS: 0,
  targetRollRad: 0,
  output,
}));

const render = (hover: number | null) =>
  renderToStaticMarkup(
    <RollChartView
      samples={samples}
      settledFromS={2}
      maxSettledErrorRad={1 * DEG}
      width={600}
      hover={hover}
      onHover={() => {}}
    />,
  );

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
  const html = renderToStaticMarkup(
    <RollChartView
      samples={samples.map((s) => ({ ...s, targetRollRad: 5 * DEG }))}
      settledFromS={2}
      maxSettledErrorRad={1 * DEG}
      width={600}
      hover={null}
      onHover={() => {}}
    />,
  );
  const band = /<rect class="band"[^>]* y="([\d.]+)" height="([\d.]+)"/.exec(html);
  const y = Number(band?.[1]);
  const h = Number(band?.[2]);
  const targetY = Number(/class="line series-target" d="M[\d.]+,([\d.]+)/.exec(html)?.[1]);
  expect(y + h / 2).toBeCloseTo(targetY, 0);
});

it('shows no readout without hover', () => {
  expect(render(null)).not.toContain('tooltip');
});

it('shows every series at the hovered sample, on the side with room', () => {
  const left = render(1);
  expect(left).toContain('t = 1.000 s');
  expect(left).toContain('<strong>15.00°</strong> Roll');
  expect(left).toContain('<strong>0.00°</strong> Target');
  expect(left).toMatch(/class="tooltip"[^>]*style="left:/);

  expect(render(4)).toMatch(/class="tooltip"[^>]*style="right:/);
});
