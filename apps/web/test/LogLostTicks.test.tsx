// @vitest-environment happy-dom
import { MESSAGE_TYPE_FLIGHT_OUTPUT } from '@dronelab/flight-wasm';
import { defaultQuadParams } from '@dronelab/physics';
import { readLog } from '@dronelab/telemetry';
import { act, cleanup, fireEvent, render, screen, waitFor } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { logRunOf, type LogRun } from '../src/logRun';
import { LogRunView } from '../src/LogRunView';
import type { MapOverlays } from '../src/map';
import type { QuadViewProps } from '../src/QuadView';
import { useLogPlayback, type LogPlayback } from '../src/useLogPlayback';
import { fakeFrames } from './frames';
import { flightSamples, frameOffsets, tickMessages, tickViews, writeLog } from './logs';

// MapLibre's markers throw on a place that is not a number, which took the map down.
const seen = vi.hoisted(() => ({ draws: [] as MapOverlays[], failures: 0, quadFails: false }));
vi.mock('../src/mapSurface', () => ({
  maplibreSurface: () => ({
    draw(overlays: MapOverlays) {
      if (!overlays.vehicle.at.every(Number.isFinite)) throw new Error(`Invalid LngLat object: (${overlays.vehicle.at.join(', ')})`);
      if (seen.failures > 0) {
        seen.failures--;
        throw new Error('a bad frame');
      }
      seen.draws.push(overlays);
    },
    resize() {},
    restyle() {},
    dispose() {},
  }),
}));

// The real 3D view, which fails while told to.
vi.mock('../src/QuadView', async (importOriginal) => {
  const real = await importOriginal<typeof import('../src/QuadView')>();
  return {
    ...real,
    QuadView: (props: QuadViewProps) => {
      if (seen.quadFails) throw new Error('a bad frame');
      return <real.QuadView {...props} />;
    },
  };
});

let frames: ReturnType<typeof fakeFrames>;

beforeEach(() => {
  seen.draws.length = 0;
  seen.failures = 0;
  seen.quadFails = false;
  frames = fakeFrames();
  vi.stubGlobal(
    'ResizeObserver',
    class {
      observe() {}
      disconnect() {}
    },
  );
  vi.spyOn(console, 'error').mockImplementation(() => {});
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  vi.restoreAllMocks();
});

function logRun(bytes: Uint8Array): LogRun {
  const read = readLog(bytes);
  if (!read.ok) throw new Error(read.reason);
  return logRunOf({ fileName: 'flight.dlog', model: read.model, report: read.report });
}

// A log with truth cut 20 bytes into its last output: its last tick has its reading and nothing else.
function cutLog(): LogRun {
  const whole = writeLog(tickMessages(tickViews(flightSamples(300))));
  const last = frameOffsets(whole)
    .filter((at) => whole[at + 3] === MESSAGE_TYPE_FLIGHT_OUTPUT)
    .at(-1)!;
  return logRun(whole.slice(0, last + 20));
}

function shown(run: LogRun) {
  let playback: LogPlayback | undefined;
  function Shown() {
    const current = useLogPlayback(run);
    playback = current ?? undefined;
    return current && <LogRunView playback={current} vehicle={defaultQuadParams} hoverS={null} onHover={() => {}} />;
  }
  render(<Shown />);
  return () => playback!;
}

const readout = (view: string) => document.querySelector(`.${view} .view-readout`)?.textContent;

it('keeps the vehicle where it last was at a tick with no position, and says there is no data', async () => {
  const playback = shown(cutLog());
  await screen.findByRole('region', { name: 'Map' });
  act(() => playback().runToEnd());
  await waitFor(() => expect(readout('map-view')).toBe('Latest: t = 0.598 s · no data'));
  expect(screen.queryByText(/could not load/)).toBeNull();
  expect(seen.draws.at(-1)?.vehicle.at.every(Number.isFinite)).toBe(true);

  fireEvent.click(screen.getByRole('tab', { name: '3D' }));
  await waitFor(() => expect(readout('quad-view')).toBe('Latest: t = 0.598 s · no data'));
});

it('tries the map again at the next sample after a frame it could not draw', async () => {
  seen.failures = 1;
  shown(cutLog());
  expect(await screen.findByText('The map could not load: a bad frame.')).toBeTruthy();
  frames.frame(16);
  frames.frame(50);
  await waitFor(() => expect(readout('map-view')).toMatch(/^Latest: t = 0\.0\d\d s · /));
  expect(screen.queryByText(/could not load/)).toBeNull();
  expect(seen.draws.length).toBeGreaterThan(0);
});

it('tries the 3D view again at the next sample after a frame it could not draw', async () => {
  seen.quadFails = true;
  shown(cutLog());
  fireEvent.click(screen.getByRole('tab', { name: '3D' }));
  expect(await screen.findByText('The 3D view could not load: a bad frame.')).toBeTruthy();
  seen.quadFails = false;
  frames.frame(16);
  frames.frame(50);
  await waitFor(() => expect(readout('quad-view')).toMatch(/^Latest: t = 0\.0\d\d s · /));
  expect(screen.queryByText(/could not load/)).toBeNull();
});
