// @vitest-environment happy-dom
import { idealImuParams } from '@dronelab/sim-sensors';
import { act, cleanup, fireEvent, render, screen } from '@testing-library/react';
import { renderToStaticMarkup } from 'react-dom/server';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { panelContext, quadMarks, QuadChartView, QuadCharts, type Lacks } from '../src/QuadCharts';
import { periodClock } from '../src/tickClock';
import { DT_S, flightSamples, ORIGIN } from './logs';

const samples = flightSamples(100);
const place = { origin: ORIGIN, startAltitudeM: 1, mission: [] };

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

function renderCharts(lacks?: Lacks, withPlace = false) {
  const view = render(
    <QuadCharts
      samples={samples}
      events={[]}
      imu={idealImuParams}
      place={withPlace ? place : undefined}
      durationS={0.2}
      controlDtS={DT_S}
      lacks={lacks}
      hoverS={null}
      onHover={() => {}}
    />,
  );
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  return view;
}

// Each panel shown: its caption, the note on what it leaves out, its legend and its plot.
function panels(container: HTMLElement) {
  return [...container.querySelectorAll('.quad-panel')].map((panel) => ({
    note: panel.querySelector('.tool-hint')?.textContent ?? null,
    legend: [...panel.querySelectorAll('.legend li')].map((li) => li.textContent),
    plots: panel.querySelectorAll('svg').length,
  }));
}

const tab = (name: string) => fireEvent.click(screen.getByRole('tab', { name }));
const NO_TRUTH = 'The log has no truth, so the true values are not drawn.';
const NOTHING = 'The log has no truth, so this chart has nothing to draw.';

it('leaves the truth out of a log without it, and says so on each chart it leaves it out of', () => {
  const { container } = renderCharts({ truth: true, imuParams: true });
  expect(panels(container)).toEqual([
    { note: NO_TRUTH, legend: ['Target', 'Estimate'], plots: 1 },
    { note: NO_TRUTH, legend: ['Target', 'Estimate'], plots: 1 },
    { note: NO_TRUTH, legend: [], plots: 1 },
    { note: NOTHING, legend: [], plots: 0 },
  ]);
  expect(screen.queryByRole('img', { name: /^Tilt error / })).toBeNull();

  tab('Rate loops');
  expect(panels(container).every((panel) => panel.note === null && panel.plots === 1)).toBe(true);
  tab('Motors and altitude');
  expect(panels(container)).toEqual([
    { note: null, legend: ['Front left', 'Front right', 'Rear right', 'Rear left'], plots: 1 },
    { note: NOTHING, legend: [], plots: 0 },
  ]);
  tab('IMU and estimator');
  expect(panels(container).at(-1)).toEqual({ note: NO_TRUTH, legend: ['Estimate x', 'Estimate y', 'Estimate z'], plots: 1 });
});

it('keeps the mission’s waypoint, which the core gives, in a log without truth', () => {
  const { container } = renderCharts({ truth: true, imuParams: true }, true);
  expect(panels(container).map((panel) => panel.note)).toEqual([NO_TRUTH, NO_TRUTH, NO_TRUTH, NO_TRUTH, NO_TRUTH, NO_TRUTH, NO_TRUTH, null]);
  expect(panels(container)[0]!.legend).toEqual(['GPS', 'Estimate']);
  expect(screen.getByRole('img', { name: /^The waypoint flown next / })).toBeTruthy();
});

it('leaves only the true bias out of a log with truth, which holds no IMU params', () => {
  const { container } = renderCharts({ truth: false, imuParams: true });
  expect(panels(container).every((panel) => panel.note === null)).toBe(true);
  expect(panels(container)[0]!.legend).toEqual(['Target', 'True roll', 'Estimate']);
  tab('IMU and estimator');
  expect(panels(container).at(-1)).toEqual({
    note: 'The log holds no IMU params, so the true bias is not drawn.',
    legend: ['Estimate x', 'Estimate y', 'Estimate z'],
    plots: 1,
  });
});

it('leaves nothing out of a sim run', () => {
  for (const lacks of [undefined, { truth: false, imuParams: false }]) {
    const { container, unmount } = renderCharts(lacks);
    expect(panels(container).map((panel) => panel.legend.length)).toEqual([3, 3, 2, 0]);
    expect(container.querySelectorAll('.quad-panel .tool-hint')).toHaveLength(0);
    unmount();
  }
});

it('draws the tilt error without a pass band when there are no criteria', () => {
  const html = renderToStaticMarkup(
    <QuadChartView
      panel="tiltError"
      samples={samples}
      marks={quadMarks(samples, [])}
      context={panelContext(idealImuParams, [], DT_S)}
      durationS={0.2}
      controlDtS={DT_S}
      width={600}
      hoverS={null}
      onHover={() => {}}
    />,
  );
  expect(html).toContain('series-quad-error');
  expect(html).not.toContain('class="band"');
});

it('marks a log’s release at its marker’s tick, or its first released sample’s, as its samples skip the ticks it lost', () => {
  // Ticks 5 to 9 lost: tick 20, the first released, is the 15th sample.
  const lost = samples.filter((_, tick) => tick < 5 || tick >= 10);
  const clock = periodClock(DT_S);
  expect(quadMarks(lost, []).releaseTick).toBe(15);
  expect(quadMarks(lost, [], { clock }).releaseTick).toBe(20);
  expect(quadMarks(lost, [], { clock, releaseTick: 25 }).releaseTick).toBe(25);
  expect(quadMarks(lost, [{ tick: 18, event: { kind: 'kick', deltaBodyRateRadS: { x: 1, y: 0, z: 0 } } }], { clock, releaseTick: 20 })).toMatchObject({
    releaseTick: 20,
    kickTicks: [],
  });
  render(<QuadCharts samples={lost} events={[]} imu={idealImuParams} durationS={0.2} controlDtS={DT_S} log={{ clock, releaseTick: 20 }} hoverS={null} onHover={() => {}} />);
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  expect(screen.getAllByRole('img', { name: /, released at t = 0\.040 s,/ }).length).toBeGreaterThan(0);
});
