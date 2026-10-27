// @vitest-environment happy-dom
import { createHash } from 'node:crypto';
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { ARM_MODE_BENCH, createFlightCore, MESSAGE_TYPE_ARM, MESSAGE_TYPE_DISARM } from '@dronelab/flight-wasm';
import { fromBinaryAngle } from '@dronelab/physics';
import { createQuadRecording, createQuadSim, quadRollRecovery, quadScenarioHash, type QuadSample } from '@dronelab/scenarios';
import { cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { App } from '../src/App';
import { runLines, type MapOverlays } from '../src/map';
import { hex32 } from '../src/LogRunView';
import { tickSamples } from '../src/tickView';
import { axisRecording } from './axis-runs';
import { fakeFrames } from './frames';
import { DT_S, flightSamples, logFile, logStart, tickMessages, tickViews, withoutTruth, writeLog, type LogEntry } from './logs';
import { sampleTickView } from './sampleTickView';

// The page's map and 3D view, standing in for MapLibre and WebGL so the test sees what the page hands
// them.
const seen = vi.hoisted(() => ({ draws: [] as MapOverlays[], quadViews: [] as { samples: readonly QuadSample[]; hoverS: number | null }[] }));
vi.mock('../src/mapSurface', () => ({
  maplibreSurface: () => ({ draw: (overlays: MapOverlays) => seen.draws.push(overlays), resize() {}, restyle() {}, dispose() {} }),
}));
vi.mock('../src/QuadView', () => ({
  QuadView: (props: { samples: readonly QuadSample[]; hoverS: number | null }) => {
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
  vi.restoreAllMocks();
});

const button = (name: string) => screen.getByRole<HTMLButtonElement>('button', { name });
const pick = (file: File) => fireEvent.change(screen.getByLabelText('Recording file'), { target: { files: [file] } });

// What the page downloads.
function downloads() {
  const done: { blob: Blob; fileName: string }[] = [];
  const blobs = new Map<string, Blob>();
  vi.spyOn(URL, 'createObjectURL').mockImplementation((blob) => {
    const url = `blob:${blobs.size}`;
    blobs.set(url, blob as Blob);
    return url;
  });
  vi.spyOn(URL, 'revokeObjectURL').mockImplementation(() => {});
  vi.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(function (this: HTMLAnchorElement) {
    const blob = blobs.get(this.getAttribute('href') ?? '');
    if (blob) done.push({ blob, fileName: this.download });
  });
  return done;
}

const facts = () =>
  Object.fromEntries(
    within(screen.getByRole('complementary', { name: 'Log' }))
      .getAllByRole('term')
      .map((term) => [term.textContent, term.nextElementSibling?.textContent]),
  );

const SHORT = { ...quadRollRecovery, durationS: 2 };
const time = () => within(screen.getByRole('group', { name: 'Timeline' })).getByText(/^t = /).textContent;

async function importLog(bytes: Uint8Array<ArrayBuffer>, name = 'flight.dlog') {
  render(<App />);
  await screen.findByRole('button', { name: 'Run to end' });
  fireEvent.change(screen.getByLabelText('Recording file'), { target: { files: [logFile(bytes, name)] } });
  await screen.findByRole('heading', { name });
  // The import lands outside act, so the playback's first frame may be asked for a little later.
  await waitFor(() => expect(frames.pending).toBe(1));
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
  fireEvent.change(screen.getByRole('slider', { name: 'Time' }), { target: { value: '150' } });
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
  const place = { startUs: 0, truth: true, origin: { latitudeRad: fromBinaryAngle(logStart().originLatitudeBam), longitudeRad: fromBinaryAngle(logStart().originLongitudeBam), altitudeM: 100 } };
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
  const place = { startUs: 0, truth: false, origin: { latitudeRad: fromBinaryAngle(logStart().originLatitudeBam), longitudeRad: fromBinaryAngle(logStart().originLongitudeBam), altitudeM: 100 } };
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

// Through seconds, the end of a 2.002 s log comes out just short of it.
it('scrubs a log in whole ticks, and ends it from the scrubber’s end, where only Reset still moves it', async () => {
  await importLog(writeLog(tickMessages(tickViews(flightSamples(1002)))));
  const slider = screen.getByRole<HTMLInputElement>('slider', { name: 'Time' });
  expect(slider.max).toBe('1001');
  fireEvent.change(slider, { target: { value: '1000' } });
  expect(time()).toBe('t = 2.000 s / 2.002 s');
  fireEvent.change(slider, { target: { value: slider.max } });
  expect(time()).toBe('t = 2.002 s / 2.002 s');
  expect(screen.getByText('Paused at 100 %')).toBeTruthy();
  expect(['Play', 'Step 2 ms', 'Run to end', 'Reset'].map((name) => button(name).disabled)).toEqual([true, true, true, false]);
});

it('steps and scrubs a log at its own control period, not the scenario’s', async () => {
  const dtS = Math.fround(0.004);
  const slow = flightSamples(100).map((sample, tick) => sampleTickView(sample, tick, dtS));
  await importLog(writeLog(tickMessages(slow), logStart({ controlDtS: dtS })));
  fireEvent.click(button('Step 4 ms'));
  fireEvent.click(button('Step 4 ms'));
  expect(time()).toBe('t = 0.008 s / 0.396 s');
  expect(screen.getByRole<HTMLInputElement>('slider', { name: 'Time' }).max).toBe('99');
});

it('moves the map and the 3D view to the time a log’s chart is hovered', async () => {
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
  await importLog(withTruth);
  fireEvent.click(button('Run to end'));
  fireEvent.click(screen.getByRole('tab', { name: '3D' }));
  // The live run's views wait hidden under the log's.
  const readout = () => screen.getByRole('region', { name: 'Views' }).querySelector('.map-view .view-readout')?.textContent;
  await waitFor(() => expect(readout()).toMatch(/^Latest: t = 0\.598 s · /));
  expect(seen.quadViews.at(-1)?.hoverS).toBeNull();

  const plot = screen.getAllByRole('img', { name: / over 0\.598 s/ })[0]!;
  plot.getBoundingClientRect = () => ({ left: 0 }) as DOMRect;
  // The plot spans x = 48..584 for the log's 0.598 s.
  fireEvent.pointerMove(plot, { clientX: 48 + 536 / 2 });
  expect(readout()).toMatch(/^Hovered: t = 0\.29\d s · /);
  expect(seen.quadViews.at(-1)?.hoverS).toBeCloseTo(0.299, 3);

  fireEvent.pointerLeave(plot);
  expect(readout()).toMatch(/^Latest: /);
  expect(seen.quadViews.at(-1)?.hoverS).toBeNull();
});

it('marks a log’s ARM and DISARM on the timeline', async () => {
  const entries = tickMessages(views);
  const at = (i: number) => entries[i]!.timeUs;
  const armed: LogEntry[] = [...entries.slice(0, 90), { message: { type: MESSAGE_TYPE_ARM, payload: { mode: ARM_MODE_BENCH } }, timeUs: at(89) }, ...entries.slice(90, 600), { message: { type: MESSAGE_TYPE_DISARM }, timeUs: at(599) }, ...entries.slice(600)];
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

it('offers nothing that edits or drives the sim while a log plays, and all of it again once the log is closed', async () => {
  await importLog(withTruth);
  await within(screen.getByRole('region', { name: 'Views' })).findByRole('region', { name: 'Map' });
  const editors = () => ['radio', 'checkbox', 'spinbutton', 'textbox'].flatMap((role) => screen.queryAllByRole(role));
  expect(editors()).toEqual([]);
  expect(screen.getAllByRole('button').map((b) => b.textContent)).toEqual([
    'Simulation',
    'Hardware',
    'Pause',
    'Step 2 ms',
    'Reset',
    'Run to end',
    'Export run',
    'Export log',
    'Import recording…',
    'Close replay',
    'Check replay',
    'Compare',
    'Compare with a file…',
  ]);

  fireEvent.click(button('Close replay'));
  expect(await screen.findByRole('radio', { name: 'Add a waypoint' })).toBeTruthy();
  expect(button('Kick')).toBeTruthy();
  expect(editors().length).toBeGreaterThan(30);
});

it('exports the finished live run as a log, which imports to the same views and names the core that ran it', async () => {
  const saved = downloads();
  render(<App scenario={SHORT} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));
  await waitFor(() => expect(button('Export log').disabled).toBe(false));
  const live = seen.quadViews.at(-1)!.samples;
  expect(live).toHaveLength(1001);

  fireEvent.click(button('Export log'));
  expect(saved).toHaveLength(1);
  const [{ blob, fileName }] = saved as [(typeof saved)[number]];
  expect(fileName).toMatch(/^roll-recovery-\d{4}-\d\d-\d\dT\d\d-\d\d-\d\dZ\.dlog$/);
  pick(new File([blob], fileName));
  await screen.findByRole('heading', { name: fileName });
  fireEvent.click(button('Run to end'));
  await waitFor(() => expect(seen.quadViews.at(-1)?.samples).toHaveLength(live.length));
  const played = seen.quadViews.at(-1)!.samples;
  for (let tick = 0; tick < live.length; tick += 50) {
    expect(played[tick]).toEqual(tickSamples(sampleTickView(live[tick]!, tick, SHORT.controlDtS), { startUs: 0, truth: true }).scene);
  }

  const core = await createFlightCore(wasm);
  expect(facts()).toMatchObject({
    From: 'the sim',
    Core: `${hex32(core.coreId)} on WASM`,
    'Core sources': hex32(core.sourceId),
    Scenario: hex32(quadScenarioHash(SHORT)),
    Truth: 'yes',
  });
  expect(screen.getByRole('status').textContent).toMatch(/^Playing the log .+: \d+ frames, 1001 ticks\.Every frame read intact and in order\.$/);
});

it('exports an imported recording as a log of an unknown core, its session the hash of the file', async () => {
  const saved = downloads();
  const sim = createQuadSim(SHORT, await createFlightCore(wasm));
  while (!sim.done) sim.step();
  const file = JSON.stringify(createQuadRecording(SHORT, sim));
  render(<App />);
  await screen.findByRole('button', { name: 'Run to end' });
  pick(new File([file], 'run.json'));
  await screen.findByRole('heading', { name: 'Roll recovery' });
  fireEvent.click(button('Run to end'));
  await waitFor(() => expect(button('Export log').disabled).toBe(false));

  fireEvent.click(button('Export log'));
  const [{ blob, fileName }] = saved as [(typeof saved)[number]];
  pick(new File([blob], fileName));
  await screen.findByRole('heading', { name: fileName });
  expect(facts()).toMatchObject({
    Core: 'unknown on WASM',
    'Core sources': 'unknown',
    Session: hex32(createHash('sha256').update(file).digest().readUInt32BE(0)),
    Scenario: hex32(quadScenarioHash(SHORT)),
  });
});
