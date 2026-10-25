// @vitest-environment happy-dom
import type { AxisSample } from '@dronelab/scenarios';
import { idealImuParams } from '@dronelab/sim-sensors';
import { act, cleanup, fireEvent, render, screen } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { AttitudeChart } from '../src/AttitudeChart';
import { levelEstimate, levelImu } from './samples';

const CONTROL_DT_S = 0.01;
const samples: AxisSample[] = Array.from({ length: 51 }, (_, k) => ({
  tS: k * CONTROL_DT_S,
  rollRad: 0,
  rollRateRadS: 0,
  targetRollRad: 0,
  imu: levelImu,
  output: { motorLeft: 0.5, motorRight: 0.5, rollPid: { p: 0, i: 0, d: 0, out: 0 }, flags: 0, ...levelEstimate },
}));

type ResizeCallback = (entries: { contentRect: { width: number } }[]) => void;
let resize: ResizeCallback | undefined;

beforeEach(() => {
  vi.stubGlobal(
    'ResizeObserver',
    class {
      constructor(callback: ResizeCallback) {
        resize = callback;
      }
      observe() {}
      disconnect() {}
    },
  );
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  resize = undefined;
});

const chart = (
  <AttitudeChart samples={samples} events={[]} initialImu={idealImuParams} durationS={1} controlDtS={CONTROL_DT_S} />
);

it('shows both legends at once and every plot only once the container has been measured', () => {
  const { container } = render(chart);
  expect(screen.getAllByRole('listitem').map((li) => li.textContent)).toEqual([
    'Accel tilt',
    'True roll',
    'Estimate',
    'Aligned',
    'True gyro bias x',
    'Bias estimate',
    'Aligned',
  ]);
  expect(container.querySelector('svg')).toBeNull();

  act(() => resize?.([{ contentRect: { width: 600 } }]));
  expect([...container.querySelectorAll('svg')].map((svg) => svg.getAttribute('aria-label')?.split(' over ')[0])).toEqual([
    'True roll, its estimate and the accelerometer tilt',
    'Estimate error',
    'Gyro x bias estimate and the true bias',
  ]);
});

it('reads every plot at the same t from one pointer, and hides them all on leave', () => {
  const { container } = render(chart);
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  const [attitude, error, bias] = [...container.querySelectorAll('svg')];
  if (!attitude || !error || !bias) throw new Error('plots not rendered');
  bias.getBoundingClientRect = () => ({ left: 100 }) as DOMRect;
  const readouts = () => [...container.querySelectorAll('.tooltip-time')].map((el) => el.textContent);

  // The plot spans x = 48..584 for t = 0..1 s, so t = 0.25 s is 182 px into the svg.
  fireEvent.pointerMove(bias, { clientX: 100 + 182 });
  expect(readouts()).toEqual(['t = 0.250 s', 't = 0.250 s', 't = 0.250 s']);
  expect(screen.getAllByText('0.00°')).toHaveLength(3);
  expect(screen.getByText('0.000°')).toBeTruthy();
  expect(screen.getAllByText('0.000°/s')).toHaveLength(2);

  fireEvent.keyDown(error, { key: 'End' });
  expect(readouts()).toEqual(['t = 0.500 s', 't = 0.500 s', 't = 0.500 s']);
  fireEvent.pointerLeave(attitude);
  expect(readouts()).toEqual([]);
});
