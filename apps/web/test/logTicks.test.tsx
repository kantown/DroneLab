// @vitest-environment happy-dom
import { idealImuParams } from '@dronelab/sim-sensors';
import { readLog } from '@dronelab/telemetry';
import { act, cleanup, render } from '@testing-library/react';
import { afterEach, expect, it, vi } from 'vitest';

import { LogSamples, logRunOf } from '../src/logRun';
import { inForce, shownSample } from '../src/map';
import { QuadCharts } from '../src/QuadCharts';
import { MISSING_TARGET } from '../src/tickView';
import { cutBefore, flightSamples, tickMessages, tickViews, writeLog } from './logs';

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
});

it('looks up and marks a log’s ticks where it has them, after a front cut and lost ticks', () => {
  // From tick 20, without ticks 30–39: the target first seen is tick 60's move.
  const views = tickViews(flightSamples(300)).filter(({ tick }) => tick < 30 || tick >= 40);
  const read = readLog(cutBefore(writeLog(tickMessages(views)), views[20]!.timeUs));
  if (!read.ok) throw new Error(read.reason);
  const run = logRunOf({ fileName: 'flight.dlog', model: read.model, report: read.report });
  const ticks = Array.from({ length: read.model.tickCount }, (_, i) => read.model.tick(i));
  const { chart, scene } = new LogSamples(run).update(ticks);
  const tS = (tick: number) => scene[ticks.findIndex((view) => view.tick === tick)]!.tS;
  expect(run.target).toBe(MISSING_TARGET);
  expect(run.events.map(({ tick, event }) => [tick, event.kind])).toEqual([[60, 'setpoint']]);

  const map = { ...run, samples: scene };
  const moved = inForce(map, shownSample(scene, null)).target;
  expect(inForce(map, shownSample(scene, tS(65))).target).toEqual(moved);
  expect(inForce(map, shownSample(scene, tS(59))).target).toBe(MISSING_TARGET);

  let resize: ((entries: { contentRect: { width: number } }[]) => void) | undefined;
  vi.stubGlobal(
    'ResizeObserver',
    class {
      constructor(callback: typeof resize) {
        resize = callback;
      }
      observe() {}
      disconnect() {}
    },
  );
  const { container } = render(
    <QuadCharts samples={chart} events={run.events} imu={idealImuParams} durationS={run.durationS} controlDtS={run.controlDtS} log={{ clock: run.clock }} hoverS={null} onHover={() => {}} />,
  );
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  const mark = container.querySelector('.setpoint-marker');
  // The plot's left and right margins.
  expect(Number(mark?.getAttribute('x1'))).toBeCloseTo(48 + ((600 - 48 - 16) * tS(60)) / run.durationS, 6);
});
