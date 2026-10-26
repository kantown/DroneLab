// @vitest-environment happy-dom
import { multiply } from '@dronelab/physics';
import { angleTarget, type QuadCriteria, type QuadEventAt, type QuadSample } from '@dronelab/scenarios';
import { idealImuParams } from '@dronelab/sim-sensors';
import { act, cleanup, fireEvent, render, screen } from '@testing-library/react';
import { useState } from 'react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { panelContext, QuadCharts, QuadTable, type QuadPanelName } from '../src/QuadCharts';
import { about, quadSample, unaligned } from './quad-samples';

const RAD = Math.PI / 180;
const CONTROL_DT_S = 0.05;
const criteria: QuadCriteria = { settledFromS: 0.5, maxTiltErrorRad: RAD, maxYawRateErrorRadS: RAD };

// A 1 s run, 0.05 s apart: unaligned for the first two ticks, held for four, pitched up k degrees on a
// heading of 30 degrees with the estimate a degree short of it.
const samples: QuadSample[] = Array.from({ length: 21 }, (_, k) => {
  const s = quadSample(k * CONTROL_DT_S, {
    held: k < 4,
    attitude: multiply(about('z', 30), about('y', k)),
    bodyRateRadS: { x: 0, y: 0, z: -0.01 * k },
    target: angleTarget({ rollRad: 0, pitchRad: 5 * RAD, yawRateRadS: 0, throttle: 0.5 }),
  });
  const sample = { ...s, output: { ...s.output, motorRearLeft: 0.02 * k, attitude: about('y', k - 1) } };
  return k < 2 ? unaligned(sample) : sample;
});

type ResizeCallback = (entries: { contentRect: { width: number } }[]) => void;
let resize: ResizeCallback | undefined;
const disconnect = vi.fn();

beforeEach(() => {
  vi.stubGlobal(
    'ResizeObserver',
    class {
      constructor(callback: ResizeCallback) {
        resize = callback;
      }
      observe() {}
      disconnect = disconnect;
    },
  );
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  disconnect.mockClear();
  onHover.mockClear();
  resize = undefined;
});

const onHover = vi.fn();

function Charts() {
  const [hoverS, setHoverS] = useState<number | null>(null);
  return (
    <QuadCharts
      samples={samples}
      events={[]}
      imu={idealImuParams}
      durationS={1}
      controlDtS={CONTROL_DT_S}
      criteria={criteria}
      hoverS={hoverS}
      onHover={(tS) => {
        onHover(tS);
        setHoverS(tS);
      }}
    />
  );
}

const charts = <Charts />;
const AXES = ['x (forward)', 'y (right)', 'z (down)'];
// Each group's plots and their legends; a plot of one line has none.
const GROUPS: { name: string; plots: RegExp[]; legends: string[][] }[] = [
  {
    name: 'Attitude',
    plots: [/^True roll, /, /^True pitch, /, /^True yaw rate /, /^Tilt error /],
    legends: [
      ['Target', 'True roll', 'Estimate'],
      ['Target', 'True pitch', 'Estimate'],
      ['Target', 'True yaw rate'],
    ],
  },
  {
    name: 'Rate loops',
    plots: [
      /^Roll rate setpoint /,
      /^P, I and D terms of the roll /,
      /^Pitch rate setpoint /,
      /^P, I and D terms of the pitch /,
      /^Yaw rate setpoint /,
      /^P, I and D terms of the yaw /,
    ],
    legends: [1, 2, 3].flatMap(() => [
      ['Setpoint', 'Measured'],
      ['P', 'I', 'D'],
    ]),
  },
  { name: 'Motors and altitude', plots: [/^Commands of the four motors /, /^Altitude /], legends: [['Front left', 'Front right', 'Rear right', 'Rear left']] },
  {
    name: 'IMU and estimator',
    plots: [/^Gyro reading /, /^Accelerometer reading /, /^Gyro bias estimate /],
    legends: [AXES, AXES, ['Estimate x', 'True x', 'Estimate y', 'True y', 'Estimate z', 'True z']],
  },
];
const MARKS = ['Released', 'Setpoint change', 'Kick'];
const ATTITUDE_PLOTS = GROUPS[0]!.plots.length;
const tab = (name: string) => fireEvent.click(screen.getByRole('tab', { name }));

function renderCharts() {
  const view = render(charts);
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  return view;
}

it('shows one group at a time, the first at once with its legends and captions, and its plots once the container has been measured', () => {
  const { container } = render(charts);
  const legends = () => [...container.querySelectorAll('ul.legend')].map((ul) => [...ul.querySelectorAll('li')].map((li) => li.textContent));
  expect(screen.getAllByRole('tab').map((t) => t.textContent)).toEqual(GROUPS.map((group) => group.name));
  expect(screen.getByRole('tab', { selected: true }).textContent).toBe('Attitude');
  expect(legends()).toEqual([MARKS, ...GROUPS[0]!.legends]);
  expect(container.querySelectorAll('.pid-caption')).toHaveLength(ATTITUDE_PLOTS);
  expect(container.querySelector('svg')).toBeNull();

  act(() => resize?.([{ contentRect: { width: 600 } }]));
  // The width measured on one group's first plot holds for the next, which is measured in turn.
  for (const { name, plots, legends: shown } of GROUPS) {
    tab(name);
    expect(screen.getByRole('tabpanel', { name })).toBeTruthy();
    expect(legends()).toEqual([MARKS, ...shown]);
    expect(container.querySelectorAll('svg')).toHaveLength(plots.length);
    for (const plot of plots) expect(screen.getByRole('img', { name: plot }).getAttribute('width')).toBe('600');
  }
  act(() => resize?.([{ contentRect: { width: 400 } }]));
  expect(screen.getByRole('img', { name: /^Gyro reading / }).getAttribute('width')).toBe('400');
});

it('stops observing the container on unmount', () => {
  const { unmount } = renderCharts();
  unmount();
  expect(disconnect).toHaveBeenCalledOnce();
});

it('reads every plot shown at the time one is hovered, those of another group too, and hides them all on leave', () => {
  const { container } = renderCharts();
  const pitch = screen.getByRole('img', { name: /^True pitch, / });
  pitch.getBoundingClientRect = () => ({ left: 100 }) as DOMRect;

  // The plot spans x = 48..584 for t = 0..1 s, so t = 0.5 s is 316 px into the svg.
  fireEvent.pointerMove(pitch, { clientX: 100 + 316 });
  expect(onHover).toHaveBeenLastCalledWith(0.5);
  const times = () => [...container.querySelectorAll('.tooltip-time')].map((el) => el.textContent);
  expect(times()).toEqual(Array(ATTITUDE_PLOTS).fill('t = 0.500 s'));
  const value = (label: string) => screen.getAllByText(label, { selector: '.tooltip-row' }).map((row) => row.querySelector('strong')?.textContent);
  expect(value('True pitch')).toEqual(['+10.00°']);
  expect(value('Estimate')).toEqual(['0.00°', '+9.00°']);

  tab('Motors and altitude');
  expect(times()).toEqual(['t = 0.500 s', 't = 0.500 s']);
  expect(value('Rear left')).toEqual(['0.200']);

  fireEvent.pointerLeave(screen.getByRole('img', { name: /^Commands of the four motors / }));
  expect(onHover).toHaveBeenLastCalledWith(null);
  expect(container.querySelector('.tooltip')).toBeNull();
});

// Stable, as useQuadSim keeps the live run's events while it adds none.
const noEvents: QuadEventAt[] = [];

// Each sample counts the reads of its output.
function countedSamples() {
  const reads = samples.map(() => 0);
  const counted = samples.map((s, k) => {
    const sample = { ...s };
    Object.defineProperty(sample, 'output', {
      get: () => {
        reads[k] = (reads[k] ?? 0) + 1;
        return s.output;
      },
    });
    return sample;
  });
  return { reads, counted };
}

it('reads only the hovered sample on a hover, redrawing no plot or table', () => {
  const { reads, counted } = countedSamples();
  function Counted() {
    const [hoverS, setHoverS] = useState<number | null>(null);
    return (
      <QuadCharts samples={counted} events={noEvents} imu={idealImuParams} durationS={1} controlDtS={CONTROL_DT_S} criteria={criteria} hoverS={hoverS} onHover={setHoverS} />
    );
  }
  render(<Counted />);
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  reads.fill(0);

  const pitch = screen.getByRole('img', { name: /^True pitch, / });
  pitch.getBoundingClientRect = () => ({ left: 100 }) as DOMRect;
  fireEvent.pointerMove(pitch, { clientX: 100 + 316 });
  expect(reads[10]).toBeGreaterThan(0);
  expect(reads.filter((n, k) => k !== 10 && n > 0)).toEqual([]);
});

it('reads only the new samples as the run grows', () => {
  const { reads, counted } = countedSamples();
  const charts = (n: number) => (
    <QuadCharts samples={counted.slice(0, n)} events={noEvents} imu={idealImuParams} durationS={1} controlDtS={CONTROL_DT_S} criteria={criteria} hoverS={null} onHover={onHover} />
  );
  const { rerender } = render(charts(11));
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  reads.fill(0);

  rerender(charts(21));
  expect(reads.slice(0, 10)).toEqual(Array(10).fill(0));
  expect(reads.slice(11).every((n) => n > 0)).toBe(true);
});

it('announces the readout of the plot in use alone, though every plot shows it', () => {
  const { container } = renderCharts();
  const pitch = screen.getByRole('img', { name: /^True pitch, / });
  pitch.getBoundingClientRect = () => ({ left: 100 }) as DOMRect;
  fireEvent.pointerMove(pitch, { clientX: 100 + 316 });
  expect(container.querySelectorAll('.tooltip')).toHaveLength(ATTITUDE_PLOTS);
  const announced = screen.getAllByRole('status');
  expect(announced).toHaveLength(1);
  expect(announced[0]?.parentElement).toBe(pitch.parentElement);

  fireEvent.pointerLeave(pitch);
  const tilt = screen.getByRole('img', { name: /^Tilt error / });
  fireEvent.keyDown(tilt, { key: 'ArrowRight' });
  expect(screen.getAllByRole('status').map((el) => el.parentElement)).toEqual([tilt.parentElement]);
  fireEvent.blur(tilt);
  expect(screen.queryAllByRole('status')).toEqual([]);
});

it('hands the announcement to the plot that last moved the readout', () => {
  renderCharts();
  const tilt = screen.getByRole('img', { name: /^Tilt error / });
  fireEvent.keyDown(tilt, { key: 'ArrowRight' });
  const pitch = screen.getByRole('img', { name: /^True pitch, / });
  pitch.getBoundingClientRect = () => ({ left: 100 }) as DOMRect;
  fireEvent.pointerMove(pitch, { clientX: 100 + 316 });
  expect(screen.getAllByRole('status').map((el) => el.parentElement)).toEqual([pitch.parentElement]);
  fireEvent.keyDown(tilt, { key: 'ArrowRight' });
  expect(screen.getAllByRole('status').map((el) => el.parentElement)).toEqual([tilt.parentElement]);
});

it('keeps a plot it has left quiet when another plot moves the readout back to its time', () => {
  renderCharts();
  const tilt = screen.getByRole('img', { name: /^Tilt error / });
  const pitch = screen.getByRole('img', { name: /^True pitch, / });
  fireEvent.keyDown(tilt, { key: 'ArrowRight' });
  fireEvent.blur(tilt);
  fireEvent.keyDown(pitch, { key: 'ArrowRight' });
  expect(screen.getAllByRole('status').map((el) => el.parentElement)).toEqual([pitch.parentElement]);
});

it('steps the shared readout 0.1 s per arrow key from any plot', () => {
  const { container } = renderCharts();
  tab('Motors and altitude');
  const motors = screen.getByRole('img', { name: /^Commands of the four motors / });
  fireEvent.keyDown(motors, { key: 'ArrowRight' });
  fireEvent.keyDown(motors, { key: 'ArrowRight' });
  expect([...container.querySelectorAll('.tooltip-time')].map((el) => el.textContent)).toEqual(['t = 0.100 s', 't = 0.100 s']);
});

const rows = (summary: string) => {
  const details = screen.getByText(summary, { selector: 'summary' }).closest('details');
  const head = [...(details?.querySelectorAll('th') ?? [])].map((th) => th.textContent);
  const body = [...(details?.querySelectorAll('tbody tr') ?? [])].map((tr) => [...tr.querySelectorAll('td')].map((td) => td.textContent));
  return { head, body };
};

it('lists a table under each plot, every 0.1 s, with the units in the headers', () => {
  renderCharts();
  const tables: [string, string[], string[]][] = [
    ['Roll table (every 0.1 s)', ['t (s)', 'Target (°)', 'True roll (°)', 'Estimate (°)'], ['0.0', '0.00', '0.00', '–']],
    ['Pitch table (every 0.1 s)', ['t (s)', 'Target (°)', 'True pitch (°)', 'Estimate (°)'], ['0.0', '+5.00', '0.00', '–']],
    ['Yaw rate table (every 0.1 s)', ['t (s)', 'Target (°/s)', 'True yaw rate (°/s)'], ['0.0', '0.00', '0.00']],
    ['Tilt error table (every 0.1 s)', ['t (s)', 'Tilt error (°)'], ['0.0', '5.000']],
  ];
  for (const [summary, head, first] of tables) {
    const table = rows(summary);
    expect(table.head).toEqual(head);
    expect(table.body).toHaveLength(11);
    expect(table.body[0]).toEqual(first);
  }
  expect(rows('Pitch table (every 0.1 s)').body[10]).toEqual(['1.0', '+5.00', '+20.00', '+19.00']);
  expect(rows('Yaw rate table (every 0.1 s)').body[10]).toEqual(['1.0', '0.00', (-0.2 / RAD).toFixed(2)]);
  expect(rows('Tilt error table (every 0.1 s)').body[10]).toEqual(['1.0', '15.000']);

  tab('Motors and altitude');
  const motors = rows('Motor table (every 0.1 s)');
  expect(motors.head).toEqual(['t (s)', 'Front left', 'Front right', 'Rear right', 'Rear left']);
  expect(motors.body).toHaveLength(11);
  expect(motors.body[0]).toEqual(['0.0', '0.500', '0.500', '0.500', '0.000']);
  expect(motors.body[10]).toEqual(['1.0', '0.500', '0.500', '0.500', '0.400']);

  const more: [string, [string, string[]][]][] = [
    [
      'Rate loops',
      [
        ['Roll rate loop table (every 0.1 s)', ['t (s)', 'Setpoint (°/s)', 'Measured (°/s)']],
        ['Roll rate PID table (every 0.1 s)', ['t (s)', 'P', 'I', 'D']],
        ['Pitch rate loop table (every 0.1 s)', ['t (s)', 'Setpoint (°/s)', 'Measured (°/s)']],
        ['Pitch rate PID table (every 0.1 s)', ['t (s)', 'P', 'I', 'D']],
        ['Yaw rate loop table (every 0.1 s)', ['t (s)', 'Setpoint (°/s)', 'Measured (°/s)']],
        ['Yaw rate PID table (every 0.1 s)', ['t (s)', 'P', 'I', 'D']],
      ],
    ],
    ['Motors and altitude', [['Altitude table (every 0.1 s)', ['t (s)', 'Altitude (m)']]]],
    [
      'IMU and estimator',
      [
        ['Gyro table (every 0.1 s)', ['t (s)', 'x (forward) (°/s)', 'y (right) (°/s)', 'z (down) (°/s)']],
        ['Accelerometer table (every 0.1 s)', ['t (s)', 'x (forward) (m/s²)', 'y (right) (m/s²)', 'z (down) (m/s²)']],
        [
          'Gyro bias table (every 0.1 s)',
          ['t (s)', 'Estimate x (°/s)', 'True x (°/s)', 'Estimate y (°/s)', 'True y (°/s)', 'Estimate z (°/s)', 'True z (°/s)'],
        ],
      ],
    ],
  ];
  for (const [group, groupTables] of more) {
    tab(group);
    for (const [summary, head] of groupTables) {
      const table = rows(summary);
      expect(table.head).toEqual(head);
      expect(table.body).toHaveLength(11);
    }
  }
  expect(rows('Accelerometer table (every 0.1 s)').body[0]).toEqual(['0.0', '0.00', '0.00', '-9.81']);
});

it.each<QuadPanelName>(['roll', 'yawLoop', 'gyroBias', 'altitude'])('keeps every sample of the %s table when the controller is slower than 0.1 s', (panel) => {
  const coarse = samples.slice(0, 3).map((s, k) => ({ ...s, tS: k * 0.5 }));
  const context = panelContext(idealImuParams, [], 0.5);
  const { container } = render(<QuadTable panel={panel} samples={coarse} context={context} controlDtS={0.5} />);
  expect(container.querySelectorAll('tbody tr')).toHaveLength(3);
});
