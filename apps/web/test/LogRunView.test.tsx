// @vitest-environment happy-dom
import {
  CORE_PLATFORM_NATIVE,
  CORE_PLATFORM_STM32,
  CORE_PLATFORM_UNKNOWN,
  LOG_SOURCE_FLIGHT,
  LOG_SOURCE_HIL,
  MARKER_KIND_RELEASE,
  MESSAGE_TYPE_MARKER,
  MESSAGE_TYPE_MISSION_LOAD,
  type LogStart,
} from '@dronelab/flight-wasm';
import { defaultQuadParams } from '@dronelab/physics';
import { readLog } from '@dronelab/telemetry';
import { act, cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { logRunOf, type LogRun } from '../src/logRun';
import { LogRunView } from '../src/LogRunView';
import type { MapViewProps } from '../src/MapView';
import type { QuadChartsProps } from '../src/QuadCharts';
import type { QuadViewProps } from '../src/QuadView';
import { tickSamples } from '../src/tickView';
import { useLogPlayback, type LogPlayback } from '../src/useLogPlayback';
import { fakeFrames } from './frames';
import { flightSamples, logStart, tickMessages, tickViews, withoutTruth, writeLog, type LogEntry } from './logs';

// What the page hands the charts, the map and the 3D view.
const seen = vi.hoisted(() => ({ charts: [] as QuadChartsProps[], maps: [] as MapViewProps[], quadViews: [] as QuadViewProps[] }));
vi.mock('../src/QuadCharts', () => ({
  QuadCharts: (props: QuadChartsProps) => {
    seen.charts.push(props);
    return null;
  },
}));
vi.mock('../src/QuadView', () => ({
  QuadView: (props: QuadViewProps) => {
    seen.quadViews.push(props);
    return null;
  },
}));
vi.mock('../src/MapView', () => ({
  MapView: (props: MapViewProps) => {
    seen.maps.push(props);
    return <p>The map</p>;
  },
}));

const views = tickViews(flightSamples(80));

beforeEach(() => {
  seen.charts.length = 0;
  seen.maps.length = 0;
  seen.quadViews.length = 0;
  fakeFrames();
  vi.stubGlobal(
    'ResizeObserver',
    class {
      observe() {}
      disconnect() {}
    },
  );
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
});

// With `mission`, a mission loaded at the start and a release marked at tick 20.
function logRun(start: Partial<LogStart> = {}, { truth = true, mission = false } = {}): LogRun {
  const entries = tickMessages(views, { truth });
  if (mission) {
    const load: LogEntry = {
      message: { type: MESSAGE_TYPE_MISSION_LOAD, payload: { current: 0 }, items: [{ latitudeBam: 300_000_000, longitudeBam: 120_000_000, altitudeM: 4 }] },
      timeUs: 0,
    };
    const release: LogEntry = { message: { type: MESSAGE_TYPE_MARKER, payload: { tick: 20, kind: MARKER_KIND_RELEASE, deltaBodyRateRadS: { x: 0, y: 0, z: 0 } } }, timeUs: 40_000 };
    entries.splice(entries.findIndex((entry) => entry.timeUs >= 40_000), 0, release);
    entries.unshift(load);
  }
  const read = readLog(writeLog(entries, logStart(start)));
  if (!read.ok) throw new Error(read.reason);
  return logRunOf({ fileName: 'flight.dlog', model: read.model, report: read.report });
}

function Shown({ run, onPlayback }: { run: LogRun; onPlayback?(playback: LogPlayback): void }) {
  const playback = useLogPlayback(run);
  if (playback) onPlayback?.(playback);
  return playback && <LogRunView playback={playback} vehicle={defaultQuadParams} hoverS={null} onHover={() => {}} />;
}

// The log shown and run to its end.
function shownToEnd(run: LogRun) {
  let playback: LogPlayback | undefined;
  render(<Shown run={run} onPlayback={(p) => (playback = p)} />);
  act(() => playback!.runToEnd());
}

function facts(run: LogRun): Record<string, string> {
  render(<Shown run={run} />);
  const rows = within(screen.getByRole('complementary', { name: 'Log' })).getAllByRole('term');
  return Object.fromEntries(rows.map((term) => [term.textContent, term.nextElementSibling?.textContent ?? '']));
}

it('says what the log’s header says of the run beside the views', () => {
  expect(facts(logRun())).toEqual({
    File: 'flight.dlog',
    From: 'the sim',
    Core: '0c0e1d00 on WASM',
    'Core sources': '50e1d000',
    Session: '5e551011',
    Scenario: '5ce4a810',
    Length: '0.158 s, 80 ticks of 2 ms',
    Truth: 'yes',
  });
});

it('says which of the header’s ids it does not know, and where a log without truth is from', () => {
  const run = logRun({ coreId: 0, sourceId: 0, scenarioHash: 0, sessionId: 0, platform: CORE_PLATFORM_STM32, source: LOG_SOURCE_FLIGHT }, { truth: false });
  expect(facts(run)).toMatchObject({
    From: 'a flight',
    Core: 'unknown on STM32',
    'Core sources': 'unknown',
    Session: '00000000',
    Scenario: 'none',
    Truth: 'none: the views show the estimate',
  });
  cleanup();
  expect(facts(logRun({ platform: CORE_PLATFORM_NATIVE, source: LOG_SOURCE_HIL }))).toMatchObject({ From: 'hardware in the loop', Core: '0c0e1d00 on native' });
  cleanup();
  // A source the contract does not name reads as it is: the reader does not check it.
  expect(facts(logRun({ platform: CORE_PLATFORM_UNKNOWN, source: 9 as LogStart['source'] }))).toMatchObject({
    From: 'source 9',
    Core: '0c0e1d00 on an unknown platform',
  });
});

it('opens on the map of a log with an origin', async () => {
  render(<Shown run={logRun()} />);
  expect(screen.getByRole('tab', { name: 'Map' }).getAttribute('aria-selected')).toBe('true');
  expect(await screen.findByText('The map')).toBeTruthy();
});

it('opens on the 3D view of a log without an origin, and says why there is no map', () => {
  render(<Shown run={logRun({ flags: 0 })} />);
  expect(screen.getByRole('tab', { name: '3D' }).getAttribute('aria-selected')).toBe('true');
  expect(screen.getByText('This log has no location, so there is no map: its header sets no origin.')).toBeTruthy();
  expect(screen.queryByText('The map')).toBeNull();
});

it('hands the charts the samples with nothing for truth the log lacks, and what it lacks', () => {
  shownToEnd(logRun({}, { truth: false }));
  expect(seen.charts.at(-1)?.samples).toEqual(views.map((view) => tickSamples(withoutTruth(view), { startUs: 0, truth: false }).chart));
  expect(seen.charts.at(-1)?.lacks).toEqual({ truth: true, imuParams: true });
  cleanup();

  shownToEnd(logRun());
  expect(seen.charts.at(-1)?.samples).toEqual(views.map((view) => tickSamples(view, { startUs: 0, truth: true }).chart));
  expect(seen.charts.at(-1)?.lacks).toEqual({ truth: false, imuParams: true });
});

it('hands the 3D view the run’s navigation where it has an origin, and none without one', async () => {
  const run = logRun();
  render(<Shown run={run} />);
  await waitFor(() => expect(seen.quadViews.length).toBeGreaterThan(0));
  expect(seen.quadViews.at(-1)?.navigation).toEqual({ events: run.events, origin: run.origin, target: run.target, mission: run.mission, clock: run.clock });
  cleanup();
  seen.quadViews.length = 0;

  render(<Shown run={logRun({ flags: 0 })} />);
  await waitFor(() => expect(seen.quadViews.length).toBeGreaterThan(0));
  expect(seen.quadViews.at(-1)?.navigation).toBeUndefined();
});

it('hands the charts, the map and the 3D view the run’s start, its mission, its events and its release', async () => {
  const run = logRun({}, { mission: true });
  expect(run.mission).toHaveLength(1);
  expect(run.events.length).toBeGreaterThan(0);
  expect(run.initial.positionM.z).toBe(-1);
  render(<Shown run={run} />);
  await waitFor(() => expect(seen.maps.length).toBeGreaterThan(0));
  expect(run.releaseTick).toBe(20);
  expect(seen.charts.at(-1)).toMatchObject({ events: run.events, place: { origin: run.origin, startAltitudeM: 1, mission: run.mission }, log: { clock: run.clock, releaseTick: 20 } });
  expect(seen.maps.at(-1)).toMatchObject({ events: run.events, origin: run.origin, initial: run.initial, target: run.target, mission: run.mission, tools: false });

  fireEvent.click(screen.getByRole('tab', { name: '3D' }));
  await waitFor(() => expect(seen.quadViews.length).toBeGreaterThan(0));
  expect(seen.quadViews.at(-1)?.initial).toBe(run.initial);
});
