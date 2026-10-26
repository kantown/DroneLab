// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { CORE_PLATFORM_WASM, createFlightCore } from '@dronelab/flight-wasm';
import { wrapAngle, type Geodetic } from '@dronelab/physics';
import { createQuadSim, quadRollRecovery, quadRunToLog, type QuadScenario } from '@dronelab/scenarios';
import { compareRuns, readLog, type TrackPoint } from '@dronelab/telemetry';
import { cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { App } from '../src/App';
import { formatMetric, unitOf } from '../src/ComparePanel';
import { runLines, type MapOverlays } from '../src/map';
import { tickSamples } from '../src/tickView';
import { fakeFrames } from './frames';
import { flightSamples, logFile, logStart, tickMessages, tickViews, writeLog } from './logs';

const seen = vi.hoisted(() => ({ draws: [] as MapOverlays[] }));
vi.mock('../src/mapSurface', () => ({
  maplibreSurface: () => ({ draw: (overlays: MapOverlays) => seen.draws.push(overlays), resize() {}, restyle() {}, dispose() {} }),
}));
vi.mock('../src/QuadView', () => ({ QuadView: () => null }));

const DEG = 180 / Math.PI;
const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const views = tickViews(flightSamples(300));
const withTruth = writeLog(tickMessages(views));
const withoutTruth = writeLog(tickMessages(views, { truth: false }));

// Roll recovery flown for 2 s, and again with a stiffer roll rate loop.
const SHORT: QuadScenario = { ...quadRollRecovery, durationS: 2 };
const STIFF: QuadScenario = { ...SHORT, flight: { ...SHORT.flight, rollRate: { ...SHORT.flight.rollRate, kp: SHORT.flight.rollRate.kp * 1.5 } } };
async function flown(scenario: QuadScenario) {
  const sim = createQuadSim(scenario, await createFlightCore(wasm));
  while (!sim.done) sim.step();
  return new Uint8Array(
    quadRunToLog({ scenario, events: sim.events, samples: sim.samples, coreId: 1, sourceId: 2, platform: CORE_PLATFORM_WASM, simId: 3 }),
  );
}
const [plain, stiff] = [await flown(SHORT), await flown(STIFF)];

let frames: ReturnType<typeof fakeFrames>;

beforeEach(() => {
  seen.draws.length = 0;
  frames = fakeFrames();
  vi.stubGlobal('fetch', vi.fn(async () => ({ ok: true, status: 200, arrayBuffer: async () => new Uint8Array(wasm).buffer })));
  // Measured, so the charts draw.
  vi.stubGlobal(
    'ResizeObserver',
    class {
      constructor(private readonly resized: (entries: { contentRect: { width: number } }[]) => void) {}
      observe() {
        this.resized([{ contentRect: { width: 600 } }]);
      }
      disconnect() {}
    },
  );
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  vi.restoreAllMocks();
});

const button = (name: string) => screen.getByRole<HTMLButtonElement>('button', { name });
const time = () => within(screen.getByRole('group', { name: 'Timeline' })).getByText(/^t = /).textContent;
const columns = (bytes: Uint8Array) => {
  const read = readLog(bytes);
  if (!read.ok) throw new Error(read.reason);
  return read.model.columns;
};

// A played to its end, and B compared with it.
async function compare(a: Uint8Array, b: Uint8Array, nameB = 'b.dlog') {
  render(<App />);
  await screen.findByRole('button', { name: 'Run to end' });
  fireEvent.change(screen.getByLabelText('Recording file'), { target: { files: [logFile(new Uint8Array(a), 'a.dlog')] } });
  await screen.findByRole('heading', { name: 'a.dlog' });
  await waitFor(() => expect(frames.pending).toBe(1));
  fireEvent.click(button('Run to end'));
  fireEvent.change(screen.getByLabelText('Comparison file'), { target: { files: [logFile(new Uint8Array(b), nameB)] } });
  await waitFor(() => expect(screen.getByRole('status').textContent).toMatch(`Comparing with B, ${nameB}`));
}

const tableRows = () =>
  new Map(
    within(screen.getByRole('table', { name: /B against A/ }))
      .getAllByRole('row')
      .slice(1)
      .map((row) => [row.querySelector('th')!.textContent, [...row.querySelectorAll('td')].map((cell) => cell.textContent)]),
  );

it('shows a log compared with itself as the same everywhere', async () => {
  await compare(withTruth, withTruth);
  fireEvent.click(screen.getByRole('tab', { name: 'Compare' }));
  expect(screen.getByText(/No differences: every field both runs have is the same in A and B\./)).toBeTruthy();
  const rows = tableRows();
  expect(rows.size).toBeGreaterThan(50);
  // A flag set has no RMS, only the ticks its bits differ at.
  for (const [field, [, rms, largest, first]] of rows) {
    expect([field, rms === '–' ? '0' : rms!.split(' ')[0], largest === '–' ? '0' : largest!.split(' ')[0], first]).toEqual([field, '0', '0', 'none']);
  }
});

it('lists compareRuns’ numbers for a run of the same scenario with other params', async () => {
  await compare(plain, stiff);
  fireEvent.click(screen.getByRole('tab', { name: 'Compare' }));
  const expected = compareRuns(columns(plain), columns(stiff));
  const rows = tableRows();
  const diverged = expected.fields.filter((f) => f.firstDivergence);
  expect(diverged.length).toBeGreaterThan(0);
  expect(screen.getByText(new RegExp(`${diverged.length + expected.flags.filter((f) => f.first).length} of ${expected.fields.length + expected.flags.length} fields differ`))).toBeTruthy();
  for (const f of expected.fields) {
    const { unit, scale } = unitOf(f.path);
    const withUnit = (v: number) => `${formatMetric(v * scale)}${unit && ` ${unit}`}`;
    expect(rows.get(f.path)).toEqual([
      String(f.compared),
      withUnit(f.rms!),
      `${withUnit(f.largest!.value)} at t = ${f.largest!.tS.toFixed(3)} s`,
      f.firstDivergence ? `t = ${f.firstDivergence.tS.toFixed(3)} s` : 'none',
    ]);
  }
  // In degrees on the page, from compareRuns' radians.
  const roll = expected.fields.find((f) => f.path === 'output.rate_setpoint_rad_s.x')!;
  expect(rows.get(roll.path)![1]).toBe(`${formatMetric(roll.rms! * DEG)} °/s`);
});

it('seeks the timeline to a row’s first divergence', async () => {
  await compare(plain, stiff);
  fireEvent.click(screen.getByRole('tab', { name: 'Compare' }));
  expect(screen.getByText('Paused at 100 %')).toBeTruthy();
  const first = compareRuns(columns(plain), columns(stiff)).fields.find((f) => f.path === 'output.motor_front_left')!.firstDivergence!;
  fireEvent.click(button('Seek to the first divergence of output.motor_front_left'));
  expect(screen.getByRole<HTMLInputElement>('slider', { name: 'Time' }).value).toBe(String(first.tick));
  expect(time()).toMatch(new RegExp(`^t = ${first.tS.toFixed(3)} s /`));
});

// Unwrapped about the origin's longitude, as the page places every point.
const lngLat = (origin: Geodetic) => (points: readonly TrackPoint[]) =>
  points
    .filter((_, i) => i % 50 === 0 || i === points.length - 1)
    .map((p) => [(origin.longitudeRad + wrapAngle(p.longitudeRad - origin.longitudeRad)) * DEG, p.latitudeRad * DEG]);

it('draws the two tracks compareRuns returns, two estimates for a log without truth against one with', async () => {
  await compare(withoutTruth, withTruth, 'truth.dlog');
  const { tracks } = compareRuns(columns(withoutTruth), columns(withTruth));
  expect(tracks.kind).toBe('estimate');
  expect(tracks.a.length).toBeGreaterThan(0);
  const place = lngLat(columns(withTruth).origin!);
  await waitFor(() => expect(seen.draws.at(-1)?.track).toEqual(place(tracks.a)));
  expect(seen.draws.at(-1)?.trackB).toEqual(place(tracks.b));
  const views = within(screen.getByRole('region', { name: 'Views' }));
  expect(views.getByText('A: estimated track')).toBeTruthy();
  expect(views.getByText('B: estimated track, truth.dlog')).toBeTruthy();
  expect(views.getByText(/Both tracks are estimates/)).toBeTruthy();
});

it('draws A alone again once B is removed', async () => {
  await compare(withTruth, withoutTruth);
  expect(document.querySelectorAll('path.run-b').length).toBeGreaterThan(0);
  expect(screen.getByRole('tab', { name: 'Compare' })).toBeTruthy();

  fireEvent.click(button('Remove B'));
  expect(document.querySelectorAll('path.run-b')).toHaveLength(0);
  expect(screen.queryByRole('tab', { name: 'Compare' })).toBeNull();
  expect(screen.queryByText(/^B: /)).toBeNull();
  expect(screen.getByRole('status').textContent).not.toMatch(/Comparing/);
  const place = { startUs: 0, truth: true, origin: columns(withTruth).origin! };
  const own = runLines(
    views.map((view) => tickSamples(view, place).scene),
    Math.fround(logStart().controlDtS),
    place.origin,
  ).track;
  await waitFor(() => expect(seen.draws.at(-1)).toMatchObject({ track: own }));
  expect(seen.draws.at(-1)?.trackB).toBeUndefined();
});
