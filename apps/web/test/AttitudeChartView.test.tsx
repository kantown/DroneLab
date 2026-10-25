import { FLIGHT_FLAG_UNALIGNED } from '@dronelab/flight-wasm';
import type { AxisEvent, AxisEventAt, AxisSample } from '@dronelab/scenarios';
import { idealImuParams, STANDARD_GRAVITY_MS2 } from '@dronelab/sim-sensors';
import { renderToStaticMarkup } from 'react-dom/server';
import { describe, expect, it } from 'vitest';

import { AttitudeChart, AttitudeChartView, AttitudeTable } from '../src/AttitudeChart';
import { rollRecovery } from './axis-runs';

const DURATION_S = 4;
const CONTROL_DT_S = 0.5;
const RAD = Math.PI / 180;
const g = STANDARD_GRAVITY_MS2;
const ALIGNED_FROM = 2;

const quat = (rad: number) => ({ w: Math.cos(rad / 2), x: Math.sin(rad / 2), y: 0, z: 0 });

// Halfway through the run: t = 0..2 s of 4 s. The roll falls 5° a sample from 20°, the accelerometer
// reads it 1° high, and the core, aligned from the third sample, estimates it 0.25° low with a bias
// estimate of 0.4°/s more each sample. Before it aligns the output holds the same numbers, which the
// chart must not show.
const sample = (k: number, { tS = k * CONTROL_DT_S, rollDeg = 20 - 5 * k } = {}): AxisSample => {
  const tilt = (rollDeg + 1) * RAD;
  return {
    tS,
    rollRad: rollDeg * RAD,
    rollRateRadS: 0,
    targetRollRad: 0,
    imu: { gyroRadS: { x: 0, y: 0, z: 0 }, accelMS2: { x: 0, y: -g * Math.sin(tilt), z: -g * Math.cos(tilt) } },
    output: {
      motorLeft: 0.5,
      motorRight: 0.5,
      rollPid: { p: 0, i: 0, d: 0, out: 0 },
      flags: k < ALIGNED_FROM ? FLIGHT_FLAG_UNALIGNED : 0,
      attitude: quat((rollDeg - 0.25) * RAD),
      gyroBiasRadS: { x: 0.4 * k * RAD, y: 0, z: 0 },
    },
  };
};
const samples = [0, 1, 2, 3, 4].map((k) => sample(k));

const withGyroBias = (degS: number) => ({ ...idealImuParams, gyroBiasRadS: { x: degS * RAD, y: 0.1, z: 0.1 } });
const imuEvent = (degS: number): AxisEvent => ({ kind: 'imu', params: withGyroBias(degS) });
// 1°/s from the start, then 2.5°/s from tick 3, where the last of two changes wins.
const INITIAL_IMU = withGyroBias(1);
const EVENTS: AxisEventAt[] = [
  { tick: 1, event: { kind: 'params', flight: rollRecovery.flight } },
  { tick: 3, event: imuEvent(9) },
  { tick: 3, event: imuEvent(2.5) },
  { tick: 4, event: { kind: 'disturb', deltaRollRateRadS: 0.1 } },
];

// The plot spans x = 48..584 for t = 0..4 s.
const xAt = (tS: number) => 48 + (536 * tS) / DURATION_S;

type Panel = 'attitude' | 'error' | 'bias';
const render = (
  panel: Panel,
  { hoverS = null, data = samples, events = EVENTS }: { hoverS?: number | null; data?: AxisSample[]; events?: AxisEventAt[] } = {},
) =>
  renderToStaticMarkup(
    <AttitudeChartView
      panel={panel}
      samples={data}
      events={events}
      initialImu={INITIAL_IMU}
      durationS={DURATION_S}
      controlDtS={CONTROL_DT_S}
      width={600}
      hoverS={hoverS}
      onHover={() => {}}
    />,
  );

const path = (html: string, key: string) => new RegExp(`class="line series-${key}" d="([^"]*)"`).exec(html)?.[1] ?? '';
const yTicks = (html: string) => [...html.matchAll(/text-anchor="end">([^<]+)</g)].map((m) => Number(m[1]));
const firstX = (d: string) => Number(/^M([\d.]+),/.exec(d)?.[1]);
const readouts = (html: string) => [...html.matchAll(/<strong>([^<]*)<\/strong> ([^<]+)</g)].map((m) => [m[2], m[1]]);

describe('paths', () => {
  it('draws the true roll and the accelerometer tilt through every sample, under the estimate', () => {
    const html = render('attitude');
    for (const key of ['tilt', 'roll']) expect(path(html, key).split('L')).toHaveLength(samples.length);
    expect(html.indexOf('series-tilt"')).toBeLessThan(html.indexOf('series-roll"'));
    expect(html.indexOf('series-roll"')).toBeLessThan(html.indexOf('series-estimate"'));
  });

  it.each<[Panel, string]>([
    ['attitude', 'estimate'],
    ['error', 'estimate-error'],
    ['bias', 'bias-estimate'],
  ])('starts the %s panel\'s %s where the core aligned, with no line before', (panel, key) => {
    const d = path(render(panel), key);
    expect(d.match(/M/g)).toHaveLength(1);
    expect(d.split('L')).toHaveLength(samples.length - ALIGNED_FROM);
    expect(firstX(d)).toBeCloseTo(xAt(ALIGNED_FROM * CONTROL_DT_S), 0);
  });

  it('draws the true bias through every sample', () => {
    expect(path(render('bias'), 'bias-true').split('L')).toHaveLength(samples.length);
  });

  it('draws no estimate before the core has aligned', () => {
    const unaligned = samples.slice(0, ALIGNED_FROM);
    expect(path(render('attitude', { data: unaligned }), 'estimate')).toBe('');
    expect(path(render('attitude', { data: unaligned }), 'roll')).not.toBe('');
    expect(path(render('error', { data: unaligned }), 'estimate-error')).toBe('');
  });

  it('keeps x on [0, durationS] while the run is in progress, so it lines up with the other charts', () => {
    const html = render('attitude');
    expect(Number(/L([\d.]+),[\d.]+$/.exec(path(html, 'roll'))?.[1])).toBeCloseTo(xAt(2), 0);
    expect(html).toContain('>4 s<');
  });
});

it('scales the roll and the error in degrees and the bias in degrees per second, never in SI', () => {
  // A 21° tilt is 0.37 rad, a 0.25° error 0.0044 rad and a 2.5°/s bias 0.044 rad/s.
  const attitude = yTicks(render('attitude'));
  expect(attitude).toContain(0);
  expect(Math.max(...attitude)).toBeGreaterThanOrEqual(20);
  expect(Math.max(...attitude)).toBeLessThan(40);
  const error = yTicks(render('error'));
  expect(Math.min(...error)).toBeLessThanOrEqual(-0.2);
  expect(Math.min(...error)).toBeGreaterThan(-1);
  const bias = yTicks(render('bias'));
  expect(Math.max(...bias)).toBeGreaterThanOrEqual(2);
  expect(Math.max(...bias)).toBeLessThan(5);
});

it('draws the estimate and the tilt on the true roll’s turn, so a roll past 180° does not tear them away', () => {
  // atan2 puts a 191° tilt at -169° and a 189.75° estimate at -170.25°.
  const data = [sample(2, { tS: 1, rollDeg: 190 }), sample(3, { tS: 1.5, rollDeg: -190 })];
  expect(readouts(render('attitude', { data, hoverS: 1 }))).toEqual([
    ['Accel tilt', '+191.00°'],
    ['True roll', '+190.00°'],
    ['Estimate', '+189.75°'],
  ]);
  expect(readouts(render('attitude', { data, hoverS: 1.5 }))).toEqual([
    ['Accel tilt', '-189.00°'],
    ['True roll', '-190.00°'],
    ['Estimate', '-190.25°'],
  ]);
  expect(readouts(render('error', { data, hoverS: 1 }))).toEqual([['Estimate − true', '-0.250°']]);
  expect(Math.max(...yTicks(render('error', { data }))) - Math.min(...yTicks(render('error', { data })))).toBeLessThan(1);
});

describe('alignment marker', () => {
  it('marks the first aligned tick once, at tick * controlDtS, on every panel', () => {
    for (const panel of ['attitude', 'error', 'bias'] as const) {
      const html = render(panel);
      const markers = [...html.matchAll(/class="aligned-marker" x1="([\d.]+)" x2="([\d.]+)"/g)];
      expect(markers.map((m) => Number(m[1]))).toEqual([xAt(1)]);
      expect(markers.every((m) => m[1] === m[2])).toBe(true);
      expect(html).toContain(', with the alignment at t = 1.000 s marked. Arrow keys move the readout.');
    }
  });

  it('marks nothing and says so before the core has aligned', () => {
    const html = render('bias', { data: samples.slice(0, ALIGNED_FROM) });
    expect(html).not.toContain('aligned-marker');
    expect(html).toContain(', not aligned yet. Arrow keys move the readout.');
  });
});

it('labels each plot with its quantity and unit', () => {
  expect(render('attitude')).toContain('aria-label="True roll, its estimate and the accelerometer tilt over 4 s, in degrees, with');
  expect(render('error')).toContain('aria-label="Estimate error over 4 s, in degrees, with');
  expect(render('bias')).toContain('aria-label="Gyro x bias estimate and the true bias over 4 s, in degrees per second, with');
});

describe('readout', () => {
  it('shows none without hover', () => {
    expect(render('attitude')).not.toContain('tooltip');
  });

  it('shows a dash and no dot for the estimate before the core has aligned', () => {
    const html = render('attitude', { hoverS: 0.5 });
    expect(html).toContain('t = 0.500 s');
    expect(readouts(html)).toEqual([
      ['Accel tilt', '+16.00°'],
      ['True roll', '+15.00°'],
      ['Estimate', '–'],
    ]);
    expect(html.match(/class="dot series-/g)).toHaveLength(2);
    expect(html).not.toContain('dot series-estimate');
    expect(readouts(render('error', { hoverS: 0.5 }))).toEqual([['Estimate − true', '–']]);
    expect(render('error', { hoverS: 0.5 })).not.toContain('class="dot');
    expect(readouts(render('bias', { hoverS: 0.5 }))).toEqual([
      ['True gyro bias x', '+1.000°/s'],
      ['Bias estimate', '–'],
    ]);
  });

  it('shows the roll in degrees, the error to a thousandth and the bias in °/s once aligned', () => {
    const html = render('attitude', { hoverS: 1.5 });
    expect(readouts(html)).toEqual([
      ['Accel tilt', '+6.00°'],
      ['True roll', '+5.00°'],
      ['Estimate', '+4.75°'],
    ]);
    expect(html.match(/class="dot series-/g)).toHaveLength(3);
    expect(html).toMatch(/class="tooltip"[^>]*style="left:/);
    expect(readouts(render('error', { hoverS: 1.5 }))).toEqual([['Estimate − true', '-0.250°']]);
    expect(readouts(render('bias', { hoverS: 1.5 }))).toEqual([
      ['True gyro bias x', '+2.500°/s'],
      ['Bias estimate', '+1.200°/s'],
    ]);
  });

  it('takes the true bias from the initial IMU until the tick an IMU change was applied at', () => {
    expect(readouts(render('bias', { hoverS: 1 }))[0]).toEqual(['True gyro bias x', '+1.000°/s']);
    expect(readouts(render('bias', { hoverS: 2 }))[0]).toEqual(['True gyro bias x', '+2.500°/s']);
    expect(readouts(render('bias', { hoverS: 2, events: [] }))[0]).toEqual(['True gyro bias x', '+1.000°/s']);
  });
});

describe('AttitudeTable', () => {
  // 0.05 s apart, so a row every 0.1 s is every other sample, and the IMU change lands at tick 3.
  const fine = [0, 1, 2, 3, 4].map((k) => sample(k, { tS: k * 0.05 }));
  const html = renderToStaticMarkup(<AttitudeTable samples={fine} events={EVENTS} initialImu={INITIAL_IMU} controlDtS={0.05} />);
  const cells = (row: string) => [...row.matchAll(/<t[dh]>([^<]*)</g)].map((m) => m[1]);

  it('heads every column with its unit', () => {
    expect(html).toContain('<summary>Attitude table (every 0.1 s)</summary>');
    expect(cells(/<thead>(.*)<\/thead>/.exec(html)?.[1] ?? '')).toEqual([
      't (s)',
      'Accel tilt (°)',
      'True roll (°)',
      'Estimate (°)',
      'Estimate − true (°)',
      'True gyro bias x (°/s)',
      'Bias estimate (°/s)',
    ]);
  });

  it('lists a row every 0.1 s, with a dash for the estimate before the core has aligned', () => {
    const rows = [...html.matchAll(/<tr>(.*?)<\/tr>/g)].slice(1).map((m) => cells(m[1] ?? ''));
    expect(rows).toEqual([
      ['0.0', '+21.00', '+20.00', '–', '–', '+1.000', '–'],
      ['0.1', '+11.00', '+10.00', '+9.75', '-0.250', '+1.000', '+0.800'],
      ['0.2', '+1.00', '0.00', '-0.25', '-0.250', '+2.500', '+1.600'],
    ]);
  });
});

describe('a run recorded before the estimator', () => {
  const props = { samples: null, events: [], initialImu: INITIAL_IMU, durationS: DURATION_S, controlDtS: CONTROL_DT_S };

  it('says it has no estimate instead of drawing one', () => {
    expect(renderToStaticMarkup(<AttitudeChart {...props} />)).toBe(
      '<p class="pid-caption">This run was recorded before the core estimated its attitude, so it has no estimate to show.</p>',
    );
  });

  it('lists no table', () => {
    expect(renderToStaticMarkup(<AttitudeTable {...props} />)).toBe('');
  });
});

it('says when the core aligned, or that it has not yet', () => {
  const props = { events: EVENTS, initialImu: INITIAL_IMU, durationS: DURATION_S, controlDtS: CONTROL_DT_S };
  expect(renderToStaticMarkup(<AttitudeChart {...props} samples={samples} />)).toContain('The core aligned at t = 1.000 s.');
  expect(renderToStaticMarkup(<AttitudeChart {...props} samples={samples.slice(0, ALIGNED_FROM)} />)).toContain(
    'The core has not aligned yet.',
  );
});
