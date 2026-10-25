import type { AxisEventAt, AxisSample } from '@dronelab/scenarios';
import { idealImuParams, mpu6050ImuParams, STANDARD_GRAVITY_MS2 } from '@dronelab/sim-sensors';
import { rollRecovery } from '@dronelab/scenarios';
import { renderToStaticMarkup } from 'react-dom/server';
import { describe, expect, it } from 'vitest';

import { ImuChartView, ImuTable } from '../src/ImuChart';
import { levelEstimate } from './samples';

const DURATION_S = 4;
const CONTROL_DT_S = 0.5;
const RAD = Math.PI / 180;
const g = STANDARD_GRAVITY_MS2;
// Halfway through the run: t = 0..2 s of 4 s. The rate climbs 10°/s a sample and the gyro reads it
// 2°/s high; the accelerometer tips from level by 0.1 g a sample on y.
const sample = (k: number, tS = k * CONTROL_DT_S): AxisSample => ({
  tS,
  rollRad: 0,
  rollRateRadS: 10 * k * RAD,
  targetRollRad: 0,
  imu: { gyroRadS: { x: (10 * k + 2) * RAD, y: 0, z: 0 }, accelMS2: { x: 0, y: -0.1 * k * g, z: -g } },
  output: { motorLeft: 0.5, motorRight: 0.5, rollPid: { p: 0, i: 0, d: 0, out: 0 }, flags: 0, ...levelEstimate },
});
const samples = [0, 1, 2, 3, 4].map((k) => sample(k));
const imuAt = (tick: number): AxisEventAt => ({ tick, event: { kind: 'imu', params: mpu6050ImuParams } });

// The plot spans x = 48..584 for t = 0..4 s.
const xAt = (tS: number) => 48 + (536 * tS) / DURATION_S;

const render = (
  panel: 'gyro' | 'accel',
  { hoverS = null, events = [], data = samples }: { hoverS?: number | null; events?: AxisEventAt[]; data?: AxisSample[] } = {},
) =>
  renderToStaticMarkup(
    <ImuChartView
      panel={panel}
      samples={data}
      events={events}
      durationS={DURATION_S}
      controlDtS={CONTROL_DT_S}
      width={600}
      hoverS={hoverS}
      onHover={() => {}}
    />,
  );

const path = (html: string, key: string) => new RegExp(`class="line series-${key}" d="([^"]*)"`).exec(html)?.[1];
const yTicks = (html: string) => [...html.matchAll(/text-anchor="end">([^<]+)</g)].map((m) => Number(m[1]));

it.each([
  ['gyro', ['gyro', 'rate']],
  ['accel', ['accel-y', 'accel-z']],
] as const)('draws the %s series as paths through every sample, the truth after the gyro', (panel, keys) => {
  const html = render(panel);
  for (const key of keys) {
    const d = path(html, key) ?? '';
    expect(d.startsWith('M')).toBe(true);
    expect(d.split('L')).toHaveLength(samples.length);
  }
  expect(html.indexOf(`series-${keys[0]}"`)).toBeLessThan(html.indexOf(`series-${keys[1]}"`));
});

it('keeps x on [0, durationS] while the run is in progress, so it lines up with the other charts', () => {
  const html = render('gyro');
  const lastX = Number(/L([\d.]+),[\d.]+$/.exec(path(html, 'rate') ?? '')?.[1]);
  expect(lastX).toBeCloseTo(xAt(2), 0);
  expect(html).toContain('>4 s<');
});

it('scales the gyro in degrees per second and the accelerometer in g, never in SI', () => {
  // The gyro tops out at 42°/s (0.73 rad/s); the accelerometer bottoms out at -1 g (-9.8 m/s²).
  const gyro = yTicks(render('gyro'));
  expect(gyro).toContain(0);
  expect(Math.max(...gyro)).toBeGreaterThanOrEqual(40);
  const accel = yTicks(render('accel'));
  expect(accel).toContain(0);
  expect(accel).toContain(-1);
  expect(Math.min(...accel)).toBeGreaterThan(-2);
});

it('labels each plot with its quantity and unit', () => {
  expect(render('gyro')).toContain('aria-label="Gyro x and the true roll rate over 4 s, in degrees per second, with 0 IMU changes marked.');
  expect(render('accel')).toContain('aria-label="Accelerometer y and z over 4 s, in g, with 0 IMU changes marked.');
});

it('marks each tick with an imu event once, at tick * controlDtS, and ignores gain changes and kicks', () => {
  const events: AxisEventAt[] = [
    imuAt(1),
    { tick: 1, event: { kind: 'imu', params: idealImuParams } },
    { tick: 2, event: { kind: 'params', flight: rollRecovery.flight } },
    { tick: 3, event: { kind: 'disturb', deltaRollRateRadS: 0.1 } },
    imuAt(4),
  ];
  for (const panel of ['gyro', 'accel'] as const) {
    const html = render(panel, { events });
    const markers = [...html.matchAll(/class="imu-change-marker" x1="([\d.]+)" x2="([\d.]+)"/g)];
    expect(markers.map((m) => Number(m[1]))).toEqual([xAt(0.5), xAt(2)]);
    expect(markers.every((m) => m[1] === m[2])).toBe(true);
    expect(html).toContain('with 2 IMU changes marked');
  }
  expect(render('gyro', { events: [imuAt(1)] })).toContain('with 1 IMU change marked');
});

it('leaves an infinite reading out of the y axis, so the rest of the chart still draws', () => {
  const data = samples.map((s, k) => (k === 3 ? { ...s, imu: { ...s.imu, gyroRadS: { x: Infinity, y: 0, z: 0 } } } : s));
  const html = render('gyro', { data });
  expect(Math.max(...yTicks(html))).toBeLessThan(100);
  expect(path(html, 'rate')).not.toMatch(/NaN|Infinity/);
});

it('draws axes and empty paths before the first tick', () => {
  const html = render('accel', { data: [] });
  expect(path(html, 'accel-z')).toBe('');
  expect(html).toContain('>0<');
  expect(html).toContain('>4 s<');
});

describe('readout', () => {
  it('shows none without hover', () => {
    expect(render('gyro')).not.toContain('tooltip');
  });

  it('shows the gyro and the true rate in °/s at the hovered sample', () => {
    const html = render('gyro', { hoverS: 0.5 });
    expect(html).toContain('t = 0.500 s');
    expect(html).toContain('<strong>+12.00°/s</strong> Gyro x');
    expect(html).toContain('<strong>+10.00°/s</strong> True rate');
    expect(html.match(/class="dot series-/g)).toHaveLength(2);
    expect(html).toMatch(/class="tooltip"[^>]*style="left:/);
  });

  it('shows the accelerometer in g at the hovered sample', () => {
    const html = render('accel', { hoverS: 2 });
    expect(html).toContain('t = 2.000 s');
    expect(html).toContain('<strong>-0.400 g</strong> Accel y');
    expect(html).toContain('<strong>-1.000 g</strong> Accel z');
    expect(html).toMatch(/class="tooltip"[^>]*style="right:/);
  });
});

describe('ImuTable', () => {
  // 0.05 s apart, so a row every 0.1 s is every other sample.
  const fine = [0, 1, 2, 3, 4].map((k) => sample(k, k * 0.05));
  const html = renderToStaticMarkup(<ImuTable samples={fine} controlDtS={0.05} />);
  const cells = (row: string) => [...row.matchAll(/<t[dh]>([^<]*)</g)].map((m) => m[1]);

  it('heads every column with its unit', () => {
    expect(cells(/<thead>(.*)<\/thead>/.exec(html)?.[1] ?? '')).toEqual([
      't (s)',
      'Gyro x (°/s)',
      'True rate (°/s)',
      'Accel y (g)',
      'Accel z (g)',
    ]);
  });

  it('lists a row every 0.1 s in °/s and g', () => {
    const rows = [...html.matchAll(/<tr>(.*?)<\/tr>/g)].slice(1).map((m) => cells(m[1] ?? ''));
    expect(rows).toEqual([
      ['0.0', '+2.00', '0.00', '0.000', '-1.000'],
      ['0.1', '+22.00', '+20.00', '-0.200', '-1.000'],
      ['0.2', '+42.00', '+40.00', '-0.400', '-1.000'],
    ]);
  });
});
