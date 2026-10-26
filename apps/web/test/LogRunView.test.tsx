// @vitest-environment happy-dom
import { CORE_PLATFORM_NATIVE, CORE_PLATFORM_STM32, CORE_PLATFORM_UNKNOWN, LOG_SOURCE_FLIGHT, LOG_SOURCE_HIL, type LogStart } from '@dronelab/flight-wasm';
import { defaultQuadParams } from '@dronelab/physics';
import { readLog } from '@dronelab/telemetry';
import { cleanup, render, screen, within } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { logRunOf, type LogRun } from '../src/logRun';
import { LogRunView } from '../src/LogRunView';
import { useLogPlayback } from '../src/useLogPlayback';
import { fakeFrames } from './frames';
import { flightSamples, logStart, tickMessages, tickViews, writeLog } from './logs';

vi.mock('../src/QuadView', () => ({ QuadView: () => null }));
vi.mock('../src/MapView', () => ({ MapView: () => <p>The map</p> }));

const views = tickViews(flightSamples(80));

beforeEach(() => {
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

function logRun(start: Partial<LogStart> = {}, { truth = true } = {}): LogRun {
  const read = readLog(writeLog(tickMessages(views, { truth }), logStart(start)));
  if (!read.ok) throw new Error(read.reason);
  return logRunOf({ fileName: 'flight.dlog', model: read.model, report: read.report });
}

function Shown({ run }: { run: LogRun }) {
  const playback = useLogPlayback(run);
  return playback && <LogRunView playback={playback} vehicle={defaultQuadParams} hoverS={null} onHover={() => {}} />;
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
  const run = logRun({ coreId: 0, sourceId: 0, scenarioHash: 0, sessionId: 0x0000abcd, platform: CORE_PLATFORM_STM32, source: LOG_SOURCE_FLIGHT }, { truth: false });
  expect(facts(run)).toMatchObject({
    From: 'a flight',
    Core: 'unknown on STM32',
    'Core sources': 'unknown',
    Session: '0000abcd',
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
