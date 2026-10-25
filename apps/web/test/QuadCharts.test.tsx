// @vitest-environment happy-dom
import { multiply } from '@dronelab/physics';
import type { QuadCriteria, QuadSample } from '@dronelab/scenarios';
import { act, cleanup, fireEvent, render, screen } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { QuadCharts, QuadTable, type QuadPanelName } from '../src/QuadCharts';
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
    target: { rollRad: 0, pitchRad: 5 * RAD, yawRateRadS: 0, throttle: 0.5 },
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
  resize = undefined;
});

const charts = <QuadCharts samples={samples} events={[]} durationS={1} controlDtS={CONTROL_DT_S} criteria={criteria} />;
const PLOTS = [/^True roll, /, /^True pitch, /, /^True yaw rate /, /^Tilt error /, /^Commands of the four motors /];

function renderCharts() {
  const view = render(charts);
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  return view;
}

it('shows the legends and captions at once and the plots only once the container has been measured', () => {
  const { container } = render(charts);
  const legends = [...container.querySelectorAll('ul.legend')].map((ul) => [...ul.querySelectorAll('li')].map((li) => li.textContent));
  expect(legends).toEqual([
    ['Released', 'Setpoint change', 'Kick'],
    ['Target', 'True roll', 'Estimate'],
    ['Target', 'True pitch', 'Estimate'],
    ['Target', 'True yaw rate'],
    ['Front left', 'Front right', 'Rear right', 'Rear left'],
  ]);
  expect(container.querySelector('svg')).toBeNull();

  act(() => resize?.([{ contentRect: { width: 600 } }]));
  for (const plot of PLOTS) expect(screen.getByRole('img', { name: plot }).getAttribute('width')).toBe('600');
});

it('stops observing the container on unmount', () => {
  const { unmount } = renderCharts();
  unmount();
  expect(disconnect).toHaveBeenCalledOnce();
});

it('reads every plot at the time one is hovered, and hides them all on leave', () => {
  const { container } = renderCharts();
  const pitch = screen.getByRole('img', { name: /^True pitch, / });
  pitch.getBoundingClientRect = () => ({ left: 100 }) as DOMRect;

  // The plot spans x = 48..584 for t = 0..1 s, so t = 0.5 s is 316 px into the svg.
  fireEvent.pointerMove(pitch, { clientX: 100 + 316 });
  const times = [...container.querySelectorAll('.tooltip-time')].map((el) => el.textContent);
  expect(times).toEqual(Array(5).fill('t = 0.500 s'));
  const value = (label: string) => screen.getAllByText(label, { selector: '.tooltip-row' }).map((row) => row.querySelector('strong')?.textContent);
  expect(value('True pitch')).toEqual(['+10.00°']);
  expect(value('Estimate')).toEqual(['0.00°', '+9.00°']);
  expect(value('Rear left')).toEqual(['0.200']);

  fireEvent.pointerLeave(pitch);
  expect(container.querySelector('.tooltip')).toBeNull();
});

it('steps the shared readout 0.1 s per arrow key from any plot', () => {
  const { container } = renderCharts();
  const motors = screen.getByRole('img', { name: /^Commands of the four motors / });
  fireEvent.keyDown(motors, { key: 'ArrowRight' });
  fireEvent.keyDown(motors, { key: 'ArrowRight' });
  expect(new Set([...container.querySelectorAll('.tooltip-time')].map((el) => el.textContent))).toEqual(new Set(['t = 0.100 s']));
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
    ['Motor table (every 0.1 s)', ['t (s)', 'Front left', 'Front right', 'Rear right', 'Rear left'], ['0.0', '0.500', '0.500', '0.500', '0.000']],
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
  expect(rows('Motor table (every 0.1 s)').body[10]).toEqual(['1.0', '0.500', '0.500', '0.500', '0.400']);
});

it.each<QuadPanelName>(['roll', 'pitch', 'yaw', 'tiltError', 'motors'])('keeps every sample of the %s table when the controller is slower than 0.1 s', (panel) => {
  const coarse = samples.slice(0, 3).map((s, k) => ({ ...s, tS: k * 0.5 }));
  const { container } = render(<QuadTable panel={panel} samples={coarse} controlDtS={0.5} />);
  expect(container.querySelectorAll('tbody tr')).toHaveLength(3);
});
