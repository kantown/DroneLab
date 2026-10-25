// @vitest-environment happy-dom
import type { AxisSample } from '@dronelab/scenarios';
import { act, cleanup, fireEvent, render, screen } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { ImuChart } from '../src/ImuChart';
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

const chart = <ImuChart samples={samples} events={[]} durationS={1} controlDtS={CONTROL_DT_S} />;

it('shows both legends at once and both plots only once the container has been measured', () => {
  const { container } = render(chart);
  expect(screen.getAllByRole('listitem').map((li) => li.textContent)).toEqual([
    'Gyro x',
    'True rate',
    'IMU change',
    'Accel y',
    'Accel z',
    'IMU change',
  ]);
  expect(container.querySelector('svg')).toBeNull();

  act(() => resize?.([{ contentRect: { width: 600 } }]));
  expect([...container.querySelectorAll('svg')].map((svg) => svg.getAttribute('width'))).toEqual(['600', '600']);
});

it('reads both plots at the same t from one pointer, and hides both on leave', () => {
  const { container } = render(chart);
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  const [gyro, accel] = [...container.querySelectorAll('svg')];
  if (!gyro || !accel) throw new Error('plots not rendered');
  accel.getBoundingClientRect = () => ({ left: 100 }) as DOMRect;
  const readouts = () => [...container.querySelectorAll('.tooltip-time')].map((el) => el.textContent);

  // The plot spans x = 48..584 for t = 0..1 s, so t = 0.25 s is 182 px into the svg.
  fireEvent.pointerMove(accel, { clientX: 100 + 182 });
  expect(readouts()).toEqual(['t = 0.250 s', 't = 0.250 s']);
  expect(screen.getByText('-1.000 g')).toBeTruthy();
  expect(screen.getAllByText('0.00°/s')).toHaveLength(2);

  fireEvent.keyDown(gyro, { key: 'End' });
  expect(readouts()).toEqual(['t = 0.500 s', 't = 0.500 s']);
  fireEvent.pointerLeave(accel);
  expect(readouts()).toEqual([]);
});
