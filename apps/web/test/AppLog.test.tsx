// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore, MESSAGE_TYPE_ARM, MESSAGE_TYPE_DISARM } from '@dronelab/flight-wasm';
import { fromBinaryAngle } from '@dronelab/physics';
import { createQuadRecording, createQuadSim, quadRollRecovery, type QuadSample } from '@dronelab/scenarios';
import { cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { App } from '../src/App';
import { runLines, type MapOverlays } from '../src/map';
import { tickSamples } from '../src/tickView';
import { axisRecording } from './axis-runs';
import { fakeFrames } from './frames';
import { DT_S, flightSamples, logFile, logStart, tickMessages, tickViews, withoutTruth, writeLog, type LogEntry } from './logs';

// The page's map and 3D view, standing in for MapLibre and WebGL so the test sees what the page hands
// them.
const seen = vi.hoisted(() => ({ draws: [] as MapOverlays[], quadViews: [] as { samples: readonly QuadSample[] }[] }));
vi.mock('../src/mapSurface', () => ({
  maplibreSurface: () => ({ draw: (overlays: MapOverlays) => seen.draws.push(overlays), resize() {}, restyle() {}, dispose() {} }),
}));
vi.mock('../src/QuadView', () => ({
  QuadView: (props: { samples: readonly QuadSample[] }) => {
    seen.quadViews.push(props);
    return null;
  },
}));

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const views = tickViews(flightSamples(300));
const withTruth = writeLog(tickMessages(views));

let frames: ReturnType<typeof fakeFrames>;

beforeEach(() => {
  seen.draws.length = 0;
  seen.quadViews.length = 0;
  frames = fakeFrames();
  vi.stubGlobal('fetch', vi.fn(async () => ({ ok: true, status: 200, arrayBuffer: async () => new Uint8Array(wasm).buffer })));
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

const button = (name: string) => screen.getByRole<HTMLButtonElement>('button', { name });
const time = () => within(screen.getByRole('group', { name: 'Timeline' })).getByText(/^t = /).textContent;

async function importLog(bytes: Uint8Array<ArrayBuffer>, name = 'flight.dlog') {
  render(<App />);
  await screen.findByRole('button', { name: 'Run to end' });
  fireEvent.change(screen.getByLabelText('Recording file'), { target: { files: [logFile(bytes, name)] } });
  await screen.findByRole('heading', { name });
}

it('plays an imported log on the bar’s timeline over the live run, which waits, until it is closed', async () => {
  await importLog(withTruth);
  expect(time()).toBe('t = 0.000 s / 0.598 s');
  expect(screen.getByRole('slider', { name: 'Time' })).toBeTruthy();
  expect(screen.getByText('Playing… 0 %')).toBeTruthy();
  expect(screen.getByRole('status').textContent).toMatch(/^Playing the log flight\.dlog: \d+ frames, 300 ticks\./);
  expect(screen.queryByRole('complementary', { name: 'Controls' })).toBeNull();
  expect(within(screen.getByRole('complementary', { name: 'Log' })).getByText('5e551011')).toBeTruthy();
  expect(screen.getByRole<HTMLSelectElement>('combobox', { name: 'Scenario' }).disabled).toBe(true);

  frames.frame(16);
  frames.frame(50);
  expect(time()).toBe('t = 0.050 s / 0.598 s');
  fireEvent.change(screen.getByRole('slider', { name: 'Time' }), { target: { value: '0.3' } });
  expect(time()).toBe('t = 0.300 s / 0.598 s');
  fireEvent.click(button('Run to end'));
  expect(screen.getByText('Paused at 100 %')).toBeTruthy();

  fireEvent.click(button('Close replay'));
  expect(screen.getByRole('heading', { name: 'Square mission' })).toBeTruthy();
  expect(screen.queryByRole('slider', { name: 'Time' })).toBeNull();
  expect(screen.getByRole('complementary', { name: 'Controls' })).toBeTruthy();
  expect(time()).toMatch(/^t = 0\.000 s /);
  expect(screen.getByRole('status').textContent).toBe('');
});

it('draws a log’s run from its TickViews, on the map, in 3D and on the charts', async () => {
  await importLog(withTruth);
  fireEvent.click(button('Run to end'));
  const place = { startUs: 0, origin: { latitudeRad: fromBinaryAngle(logStart().originLatitudeBam), longitudeRad: fromBinaryAngle(logStart().originLongitudeBam), altitudeM: 100 } };
  const scene = views.map((view) => tickSamples(view, place).scene);
  await waitFor(() => expect(seen.draws.at(-1)?.track).toEqual(runLines(scene, Math.fround(DT_S), place.origin).track));
  expect(within(screen.getByRole('region', { name: 'Views' })).getByText('True position and track')).toBeTruthy();

  fireEvent.click(screen.getByRole('tab', { name: '3D' }));
  await waitFor(() => expect(seen.quadViews.at(-1)?.samples).toEqual(scene));
  expect(screen.queryByText(/The log has no truth/)).toBeNull();
});

it('draws a log without truth from its estimate: the track on the map, the attitude in 3D, and the charts say there is no truth', async () => {
  await importLog(writeLog(tickMessages(views, { truth: false })));
  fireEvent.click(button('Run to end'));
  const place = { startUs: 0, origin: { latitudeRad: fromBinaryAngle(logStart().originLatitudeBam), longitudeRad: fromBinaryAngle(logStart().originLongitudeBam), altitudeM: 100 } };
  const estimates = views.map((view) => tickSamples(withoutTruth(view), place).scene);
  const truths = views.map((view) => tickSamples(view, place).scene);
  const track = runLines(estimates, Math.fround(DT_S), place.origin).track;
  expect(track).not.toEqual(runLines(truths, Math.fround(DT_S), place.origin).track);
  await waitFor(() => expect(seen.draws.at(-1)?.track).toEqual(track));
  expect(within(screen.getByRole('region', { name: 'Views' })).getByText('Estimated position and track: the log has no truth')).toBeTruthy();
  expect(screen.getByText(/it has no truth, so the map and the 3D view show the estimate/)).toBeTruthy();

  fireEvent.click(screen.getByRole('tab', { name: '3D' }));
  await waitFor(() => expect(seen.quadViews.at(-1)?.samples.at(-1)?.attitude).toEqual(views.at(-1)!.output!.attitude));
  expect(screen.getAllByText('The log has no truth, so the true values are not drawn.').length).toBeGreaterThan(0);
});

it('marks a log’s ARM and DISARM on the timeline', async () => {
  const entries = tickMessages(views);
  const at = (i: number) => entries[i]!.timeUs;
  const armed: LogEntry[] = [...entries.slice(0, 90), { raw: MESSAGE_TYPE_ARM, timeUs: at(89) }, ...entries.slice(90, 600), { raw: MESSAGE_TYPE_DISARM, timeUs: at(599) }, ...entries.slice(600)];
  await importLog(writeLog(armed));
  const markers = within(screen.getByRole('list', { name: 'Markers' })).getAllByRole('listitem');
  expect(markers.map((marker) => marker.textContent)).toEqual([`ARM at ${(at(89) / 1e6).toFixed(3)} s`, `DISARM at ${(at(599) / 1e6).toFixed(3)} s`]);
});

it('keeps a log playing when a file over it fails to import, and closes it for a recording that imports', async () => {
  await importLog(withTruth);
  fireEvent.change(screen.getByLabelText('Recording file'), { target: { files: [new File(['{}'], 'run.json')] } });
  await screen.findByRole('alert');
  expect(screen.getByRole('heading', { name: 'flight.dlog' })).toBeTruthy();

  const sim = createQuadSim(quadRollRecovery, await createFlightCore(wasm));
  while (!sim.done) sim.step();
  fireEvent.change(screen.getByLabelText('Recording file'), { target: { files: [new File([JSON.stringify(createQuadRecording(quadRollRecovery, sim))], 'run.json')] } });
  await screen.findByRole('heading', { name: 'Roll recovery' });
  expect(screen.getByRole('status').textContent).toBe('Replaying the recording…');
  expect(screen.queryByRole('slider', { name: 'Time' })).toBeNull();
});

it('replaces a single-axis file being viewed, so closing the log goes back to the live run', async () => {
  render(<App />);
  await screen.findByRole('button', { name: 'Run to end' });
  fireEvent.change(screen.getByLabelText('Recording file'), { target: { files: [new File([JSON.stringify(axisRecording())], 'axis.json')] } });
  await screen.findByText(/^Showing the recorded run/);
  fireEvent.change(screen.getByLabelText('Recording file'), { target: { files: [logFile(withTruth)] } });
  await screen.findByRole('heading', { name: 'flight.dlog' });

  fireEvent.click(button('Close replay'));
  expect(screen.getByRole('heading', { name: 'Square mission' })).toBeTruthy();
  expect(screen.queryByRole('button', { name: /^Close/ })).toBeNull();
});
