// @vitest-environment happy-dom
import type { AxisSample } from '@dronelab/scenarios';
import { act, cleanup, fireEvent, render } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { RollChart, type RollChartProps } from '../src/RollChart';
import { levelEstimate, levelImu } from './samples';

const DEG = Math.PI / 180;
const output = { motorLeft: 0.5, motorRight: 0.5, rollPid: { p: 0, i: 0, d: 0, out: 0 }, flags: 0, ...levelEstimate };
// 0.01 s apart, so one 0.1 s key step is 10 samples.
const samples: AxisSample[] = Array.from({ length: 101 }, (_, k) => ({
  tS: k * 0.01,
  rollRad: (10 - k * 0.1) * DEG,
  rollRateRadS: 0,
  targetRollRad: 0,
  imu: levelImu,
  output,
}));

const scenario: RollChartProps['scenario'] = {
  durationS: 1,
  initial: { rollRad: 10 * DEG, rollRateRadS: 0 },
  targetRollRad: 0,
  criteria: { settledFromS: 0.5, maxSettledErrorRad: DEG },
};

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

function renderChart() {
  const view = render(<RollChart samples={samples} scenario={scenario} />);
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  const svg = view.container.querySelector('svg');
  if (!svg) throw new Error('chart not rendered');
  svg.getBoundingClientRect = () => ({ left: 100 }) as DOMRect;
  return { ...view, svg };
}

const readout = (container: HTMLElement) => container.querySelector('.tooltip-time')?.textContent ?? null;

it('renders the plot only once the container has been measured', () => {
  const { container } = render(<RollChart samples={samples} scenario={scenario} />);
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
  expect(readout(container)).toBe('t = 1.000 s');
  fireEvent.keyDown(svg, { key: 'Escape' });
  expect(readout(container)).toBeNull();

  fireEvent.keyDown(svg, { key: 'Home' });
  expect(readout(container)).toBe('t = 0.000 s');
  fireEvent.blur(svg);
  expect(readout(container)).toBeNull();
});

it('leaves other keys alone, so Tab still moves focus', () => {
  const { container, svg } = renderChart();
  fireEvent.keyDown(svg, { key: 'ArrowRight' });

  expect(fireEvent.keyDown(svg, { key: 'Tab' })).toBe(true);
  expect(readout(container)).toBe('t = 0.000 s');
});

it('moves the readout under a still pointer as the run grows beneath it', () => {
  const view = render(<RollChart samples={[]} scenario={scenario} />);
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  const svg = view.container.querySelector('svg');
  if (!svg) throw new Error('chart not rendered');
  svg.getBoundingClientRect = () => ({ left: 100 }) as DOMRect;

  // t = 0.8 s is 48 + 0.8 * 536 = 476.8 px into the svg.
  fireEvent.pointerMove(svg, { clientX: 100 + 476.8 });
  expect(readout(view.container)).toBeNull();
  view.rerender(<RollChart samples={samples.slice(0, 30)} scenario={scenario} />);
  expect(readout(view.container)).toBe('t = 0.290 s');
  view.rerender(<RollChart samples={samples} scenario={scenario} />);
  expect(readout(view.container)).toBe('t = 0.800 s');
});

it('keeps the readout on its sample while the run grows', () => {
  const view = render(<RollChart samples={samples.slice(0, 30)} scenario={scenario} />);
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  const svg = view.container.querySelector('svg');
  if (!svg) throw new Error('chart not rendered');

  fireEvent.keyDown(svg, { key: 'End' });
  expect(readout(view.container)).toBe('t = 0.290 s');
  view.rerender(<RollChart samples={samples} scenario={scenario} />);
  expect(readout(view.container)).toBe('t = 0.290 s');
  fireEvent.keyDown(svg, { key: 'End' });
  expect(readout(view.container)).toBe('t = 1.000 s');
});

it('extends the lines by the new samples instead of redrawing the run', () => {
  let reads = 0;
  const counted = samples.map((s) => {
    const { tS, ...rest } = s;
    return Object.defineProperty({ ...rest }, 'tS', {
      get: () => {
        reads++;
        return tS;
      },
    }) as AxisSample;
  });
  const view = render(<RollChart samples={counted.slice(0, 100)} scenario={scenario} />);
  act(() => resize?.([{ contentRect: { width: 600 } }]));

  reads = 0;
  view.rerender(<RollChart samples={counted} scenario={scenario} />);
  expect(reads).toBeLessThan(10);

  const grown = view.container.querySelector('path.series-roll')?.getAttribute('d');
  cleanup();
  const fresh = render(<RollChart samples={samples} scenario={scenario} />);
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  expect(fresh.container.querySelector('path.series-roll')?.getAttribute('d')).toBe(grown);
});

const rollPath = (container: HTMLElement) => container.querySelector('path.series-roll')?.getAttribute('d');

function freshRollPath(run: readonly AxisSample[], width: number) {
  const view = render(<RollChart samples={run} scenario={scenario} />);
  act(() => resize?.([{ contentRect: { width } }]));
  const d = rollPath(view.container);
  view.unmount();
  return d;
}

it('redraws the lines in full after a resize mid-run', () => {
  const view = render(<RollChart samples={samples.slice(0, 50)} scenario={scenario} />);
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  act(() => resize?.([{ contentRect: { width: 400 } }]));
  view.rerender(<RollChart samples={samples} scenario={scenario} />);
  const grown = rollPath(view.container);
  view.unmount();

  expect(grown).toBe(freshRollPath(samples, 400));
});

it('redraws the lines in full when the y axis widens mid-run', () => {
  const kicked = [...samples.slice(0, 50), ...samples.slice(50).map((s) => ({ ...s, rollRad: -40 * DEG }))];
  const view = render(<RollChart samples={kicked.slice(0, 50)} scenario={scenario} />);
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  view.rerender(<RollChart samples={kicked} scenario={scenario} />);
  const grown = rollPath(view.container);
  view.unmount();

  expect(grown).toBe(freshRollPath(kicked, 600));
});
