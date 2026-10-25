// @vitest-environment happy-dom
import type { AxisSample } from '@dronelab/scenarios';
import { act, cleanup, fireEvent, render, screen } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { PidChart } from '../src/PidChart';
import { levelEstimate, levelImu } from './samples';

const CONTROL_DT_S = 0.01;
// Half of a 1 s run, 0.01 s apart, so one 0.1 s key step is 10 samples.
const samples: AxisSample[] = Array.from({ length: 51 }, (_, k) => ({
  tS: k * CONTROL_DT_S,
  rollRad: 0,
  rollRateRadS: 0,
  targetRollRad: 0,
  imu: levelImu,
  output: { motorLeft: 0.5, motorRight: 0.5, rollPid: { p: -0.01 * k, i: 0, d: 0, out: 0 }, flags: 0, ...levelEstimate },
}));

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

const chart = <PidChart samples={samples} events={[]} durationS={1} controlDtS={CONTROL_DT_S} />;

function renderChart() {
  const view = render(chart);
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  const svg = view.container.querySelector('svg');
  if (!svg) throw new Error('chart not rendered');
  svg.getBoundingClientRect = () => ({ left: 100 }) as DOMRect;
  return { ...view, svg };
}

const readout = (container: HTMLElement) => container.querySelector('.tooltip-time')?.textContent ?? null;

it('shows the legend at once and the plot only once the container has been measured', () => {
  const { container } = render(chart);
  expect(screen.getAllByRole('listitem').map((li) => li.textContent)).toEqual(['P', 'I', 'D', 'Gain change']);
  expect(container.querySelector('svg')).toBeNull();

  act(() => resize?.([{ contentRect: { width: 600 } }]));
  expect(container.querySelector('svg')?.getAttribute('width')).toBe('600');
});

it('stops observing the container on unmount', () => {
  const { unmount } = renderChart();
  unmount();
  expect(disconnect).toHaveBeenCalledOnce();
});

it('snaps the readout to the sample nearest the pointer and hides it on leave', () => {
  const { container, svg } = renderChart();

  // The plot spans x = 48..584 for t = 0..1 s, so t = 0.25 s is 182 px into the svg.
  fireEvent.pointerMove(svg, { clientX: 100 + 182 });
  expect(readout(container)).toBe('t = 0.250 s');
  // Past the latest sample of a run in progress, the readout stays on that sample.
  fireEvent.pointerMove(svg, { clientX: 100 + 500 });
  expect(readout(container)).toBe('t = 0.500 s');

  fireEvent.pointerLeave(svg);
  expect(readout(container)).toBeNull();
});

it('steps 0.1 s per arrow key, jumps with Home/End, hides on Escape and blur', () => {
  const { container, svg } = renderChart();

  expect(fireEvent.keyDown(svg, { key: 'ArrowRight' })).toBe(false);
  expect(readout(container)).toBe('t = 0.000 s');
  fireEvent.keyDown(svg, { key: 'ArrowRight' });
  expect(readout(container)).toBe('t = 0.100 s');
  fireEvent.keyDown(svg, { key: 'End' });
  expect(readout(container)).toBe('t = 0.500 s');
  fireEvent.keyDown(svg, { key: 'Escape' });
  expect(readout(container)).toBeNull();

  fireEvent.keyDown(svg, { key: 'Home' });
  expect(readout(container)).toBe('t = 0.000 s');
  fireEvent.blur(svg);
  expect(readout(container)).toBeNull();
  expect(fireEvent.keyDown(svg, { key: 'Tab' })).toBe(true);
});

it('still steps by one sample when the control period is longer than the 0.1 s key step', () => {
  const coarse = samples.slice(0, 5).map((s, k) => ({ ...s, tS: k * 0.5 }));
  const { container } = render(<PidChart samples={coarse} events={[]} durationS={4} controlDtS={0.5} />);
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  const svg = container.querySelector('svg');
  if (!svg) throw new Error('chart not rendered');

  fireEvent.keyDown(svg, { key: 'ArrowRight' });
  fireEvent.keyDown(svg, { key: 'ArrowRight' });
  expect(readout(container)).toBe('t = 0.500 s');
});

it('moves the readout under a still pointer as the run grows beneath it', () => {
  const view = render(<PidChart samples={samples.slice(0, 11)} events={[]} durationS={1} controlDtS={CONTROL_DT_S} />);
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  const svg = view.container.querySelector('svg');
  if (!svg) throw new Error('chart not rendered');
  svg.getBoundingClientRect = () => ({ left: 100 }) as DOMRect;

  // The plot spans x = 48..584 for t = 0..1 s, so t = 0.4 s is 262.4 px into the svg.
  fireEvent.pointerMove(svg, { clientX: 100 + 262.4 });
  expect(readout(view.container)).toBe('t = 0.100 s');

  view.rerender(chart);
  expect(readout(view.container)).toBe('t = 0.400 s');
});
