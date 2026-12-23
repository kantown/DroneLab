// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';
import { dirname, join } from 'node:path';

import { FLIGHT_MODE_POSITION } from '@dronelab/flight-wasm';
import { geodeticFromNed, nedFromGeodetic } from '@dronelab/physics';
import { quadGpsOutage, quadRollRecovery, quadSquareMission, relocateQuadScenario, type QuadEventAt, type QuadScenario } from '@dronelab/scenarios';
import { dipoleField } from '@dronelab/sim-sensors';
import { act, cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { App } from '../src/App';
import type { LngLat, MapOverlays, MapSurfaceOptions } from '../src/map';
import { fakeFrames } from './frames';

// The page's map, standing in for MapLibre so the test can click it and see what the page hands it.
const surface = vi.hoisted(() => ({ started: [] as MapSurfaceOptions[], draws: [] as MapOverlays[] }));
vi.mock('../src/mapSurface', () => ({
  maplibreSurface: (_: HTMLElement, options: MapSurfaceOptions) => {
    surface.started.push(options);
    return { draw: (overlays: MapOverlays) => surface.draws.push(overlays), resize() {}, restyle() {}, dispose() {} };
  },
}));

const require = createRequire(import.meta.url);
const wasm = await readFile(require.resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
// Slice 2's, beside the scenarios' tests.
const VERSION_1 = join(dirname(require.resolve('@dronelab/scenarios')), '../test/quad-run-v1.json');
const DEG = 180 / Math.PI;
const BUILT_IN = [
  'Roll recovery',
  'Position hold',
  'Altitude step',
  'Square mission',
  'GPS outage',
  'Compass outage',
  'Long GPS outage',
  'Uncalibrated compass',
  'Fast leg',
  'Wind',
  'Gust',
  'Takeoff and landing',
  'Motor failure',
  'IMU freeze',
  'Gyro bias',
];

// The built-in mission, cut short so a test runs it a few times.
const square: QuadScenario = { ...quadSquareMission, durationS: 3 };
const origin = square.origin!;
const lngLat = ({ latitudeRad, longitudeRad }: { latitudeRad: number; longitudeRad: number }): LngLat => [longitudeRad * DEG, latitudeRad * DEG];
// North and east of the origin, on the map.
const mapAt = (x: number, y: number) => lngLat(geodeticFromNed(origin, { x, y, z: 0 }));
const close = (at: LngLat) => at.map((v) => expect.closeTo(v, 9));

beforeEach(() => {
  surface.started.length = 0;
  surface.draws.length = 0;
  fakeFrames();
  vi.stubGlobal(
    'fetch',
    vi.fn(async () => ({ ok: true, status: 200, arrayBuffer: async () => new Uint8Array(wasm).buffer })),
  );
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
const radio = (name: string) => screen.getByRole<HTMLInputElement>('radio', { name });
const steps = (n: number) => {
  for (let i = 0; i < n; i++) fireEvent.click(button('Step 2 ms'));
};
const clickMap = (at: LngLat) => act(() => surface.started.at(-1)!.onClick(at));
const lastDraw = () => surface.draws.at(-1)!;

async function renderPaused(scenario: QuadScenario = square) {
  render(<App scenario={scenario} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  await waitFor(() => expect(surface.started.length).toBeGreaterThan(0));
}

function captureExports() {
  const blobs: Blob[] = [];
  vi.spyOn(URL, 'createObjectURL').mockImplementation((blob) => {
    blobs.push(blob as Blob);
    return 'blob:export';
  });
  vi.spyOn(URL, 'revokeObjectURL').mockImplementation(() => {});
  vi.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(() => {});
  return blobs;
}

async function importRecording(contents: string) {
  fireEvent.change(screen.getByLabelText('Recording file'), {
    target: { files: [new File([contents], 'run.json', { type: 'application/json' })] },
  });
  await waitFor(() => expect(button('Run to end').disabled).toBe(false));
}

async function importAndRun(contents: string) {
  await importRecording(contents);
  fireEvent.click(button('Run to end'));
  return screen.findByText(/^Replay (matches|differs)/);
}

it('offers the built-in scenarios after the one it was given, and starts the one chosen', async () => {
  render(<App scenario={quadRollRecovery} />);
  await screen.findByRole('button', { name: 'Pause' });
  const picker = screen.getByRole<HTMLSelectElement>('combobox', { name: 'Scenario' });
  expect([...picker.options].map((o) => o.textContent)).toEqual(BUILT_IN);
  expect(screen.getByText(/has no location/)).toBeTruthy();

  fireEvent.click(button('Pause'));
  fireEvent.change(picker, { target: { value: String(BUILT_IN.indexOf('Square mission')) } });
  expect(screen.getByRole('heading', { name: 'Square mission' })).toBeTruthy();
  await waitFor(() => expect(surface.started.length).toBe(1));
  expect(button('Pause')).toBeTruthy();
  expect(screen.getByRole('group', { name: 'GPS' })).toBeTruthy();
  expect(screen.getByRole('tab', { name: 'Navigation', selected: true })).toBeTruthy();
  expect(document.querySelector('.quad-view .legend')?.textContent).toContain('Waypoints and route');

  cleanup();
  render(<App scenario={square} />);
  await screen.findByRole('button', { name: 'Pause' });
  const given = screen.getByRole<HTMLSelectElement>('combobox', { name: 'Scenario' });
  expect([...given.options].map((o) => o.textContent)).toEqual(['Square mission', ...BUILT_IN]);
  expect(given.value).toBe('0');
});

it('plays a built-in scenario’s schedule, again on Reset, and judges the run on its navigation checks', async () => {
  const blobs = captureExports();
  render(<App />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  fireEvent.change(screen.getByRole('combobox', { name: 'Scenario' }), { target: { value: String(BUILT_IN.indexOf('GPS outage')) } });
  expect(screen.getByRole('heading', { name: 'GPS outage' })).toBeTruthy();
  expect(screen.getByText(/, the position error < 7\.2 m and the altitude error < 0\.15 m for t ∈ \[15, 45\] s\. Held/)).toBeTruthy();

  fireEvent.click(button('Run to end'));
  expect(screen.getByText('Pass')).toBeTruthy();
  fireEvent.click(button('Export run'));
  const events: QuadEventAt[] = JSON.parse(await blobs[0]!.text()).events;
  expect(events.map(({ tick, event }) => [tick, event.kind === 'gps' && event.params.outage])).toEqual([
    [10000, true],
    [11000, false],
  ]);

  fireEvent.click(button('Reset'));
  fireEvent.click(button('Run to end'));
  fireEvent.click(button('Export run'));
  expect(JSON.parse(await blobs[1]!.text()).events).toEqual(events);
  // Two runs of 45 s, each 22 500 ticks.
}, 20_000);

it.each([100, 150])('keeps on Reset no sensor change its schedule made at tick 100, from tick %i', async (tick) => {
  const blobs = captureExports();
  const outage: QuadEventAt[] = [{ tick: 100, event: { kind: 'gps', params: { ...quadGpsOutage.gps!.params, outage: true } } }];
  render(<App scenario={{ ...quadGpsOutage, durationS: 0.4 }} schedule={outage} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  steps(tick);
  expect(screen.getByRole<HTMLInputElement>('checkbox', { name: 'GPS outage' }).checked).toBe(true);

  fireEvent.click(button('Reset'));
  fireEvent.click(button('Run to end'));
  fireEvent.click(button('Export run'));
  expect(JSON.parse(await blobs[0]!.text()).events).toEqual(outage);
});

it('plays the schedule it is given with a built-in scenario, rather than the built-in’s own', async () => {
  const outage: QuadEventAt[] = [{ tick: 100, event: { kind: 'gps', params: { ...quadGpsOutage.gps!.params, outage: true } } }];
  render(<App scenario={quadGpsOutage} schedule={outage} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  steps(150);
  expect(screen.getByRole<HTMLInputElement>('checkbox', { name: 'GPS outage' }).checked).toBe(true);
});

it('words each navigation check a built-in scenario sets', async () => {
  render(<App />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  const pick = (name: string) => fireEvent.change(screen.getByRole('combobox', { name: 'Scenario' }), { target: { value: String(BUILT_IN.indexOf(name)) } });
  pick('Altitude step');
  expect(screen.getByText(/, the climb rate < 2\.0 m\/s and the altitude overshoot < 0\.15 m for t ∈ \[2, 20\] s\./)).toBeTruthy();
  pick('Long GPS outage');
  expect(screen.getByText(/0\.15 m and the tilt estimate error < 0\.75° for t ∈ \[15, 100\] s\./)).toBeTruthy();
});

const [first, ...rest] = quadSquareMission.mission!;
const back = geodeticFromNed(quadSquareMission.origin!, { x: 5, y: 0, z: 0 });
it.each([
  // A removal before the waypoint flown next moves it down to index 0.
  ['the first waypoint removed', rest, 0],
  // Judged on the edited list from the start, the quad would have gone 15 m past it.
  ['the first waypoint moved 15 m back along its leg', [{ ...first!, latitudeRad: back.latitudeRad, longitudeRad: back.longitudeRad }, ...rest], 1],
])('judges a mission edited mid-run, once past its first waypoint, from the edit: %s', async (_, waypoints, current) => {
  // At 17 s, past the first waypoint and short of the second.
  const edit: QuadEventAt[] = [{ tick: 8500, event: { kind: 'mission', waypoints, current } }];
  render(<App scenario={quadSquareMission} schedule={edit} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  fireEvent.click(button('Run to end'));
  expect(screen.getByText('Pass')).toBeTruthy();
});

it('replays a recording over a built-in that plays a schedule, playing only the recorded events', async () => {
  const v1 = await readFile(VERSION_1, 'utf8');
  render(<App />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  fireEvent.change(screen.getByRole('combobox', { name: 'Scenario' }), { target: { value: String(BUILT_IN.indexOf('GPS outage')) } });
  fireEvent.click(button('Run to end'));
  expect((await importAndRun(v1)).textContent).toBe('✓Replay matches recording');
  expect(screen.queryByText(/^Error/)).toBeNull();
  // A run of 45 s, 22 500 ticks.
}, 20_000);

it('words the mission checks, and fails a mission it could not fly on them', async () => {
  render(<App scenario={square} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  expect(screen.getByText(/for t ∈ \[2, 3\] s, with each waypoint reached in turn, every leg within 18 s and overshooting its waypoint by no more than 2\.5 m\. Held/)).toBeTruthy();
  fireEvent.click(button('Run to end'));
  expect(within(screen.getByText('Fail').closest('details')!).getByRole('listitem').textContent).toBe('mission not completed');
});

it('edits the mission and flies to a point mid-run, and its export replays to the same run', async () => {
  const blobs = captureExports();
  await renderPaused();
  steps(300);
  clickMap(mapAt(-10, 10));
  steps(20);
  act(() => surface.started.at(-1)!.onWaypointMoved(0, mapAt(25, 5)));
  fireEvent.click(button('Remove waypoint 2'));
  steps(20);
  fireEvent.click(radio('Fly here'));
  clickMap(mapAt(3, -4));
  fireEvent.click(button('Run to end'));

  const route = lastDraw().route;
  expect(route).toHaveLength(4);
  expect(route[0]).toEqual(close(mapAt(25, 5)));
  expect(route[3]).toEqual(close(mapAt(-10, 10)));
  expect(lastDraw().target).toEqual(close(mapAt(3, -4)));

  fireEvent.click(button('Export run'));
  const exported = await blobs[0]!.text();
  const events: QuadEventAt[] = JSON.parse(exported).events;
  expect(events.map((e) => [e.tick, e.event.kind])).toEqual([
    [300, 'mission'],
    [320, 'mission'],
    [320, 'mission'],
    [340, 'setpoint'],
  ]);
  const flown = events[3]!.event;
  expect(flown.kind === 'setpoint' && flown.target.mode).toBe(FLIGHT_MODE_POSITION);

  expect((await importAndRun(exported)).textContent).toBe('✓Replay matches recording');
  expect(lastDraw().route).toEqual(route);
});

it('enters Position over the origin before the core has a position, rather than at 0° N, 0° E', async () => {
  await renderPaused();
  steps(5);
  fireEvent.click(radio('Position'));
  expect(lastDraw().target).toEqual(close(lngLat(origin)));
});

it('replays slice 2’s version 1 file, recorded by the M3 core, and it matches', async () => {
  const v1 = await readFile(VERSION_1, 'utf8');
  render(<App scenario={quadRollRecovery} />);
  // Ended, so the button comes back only with the imported run.
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));
  expect((await importAndRun(v1)).textContent).toBe('✓Replay matches recording');
  expect(screen.getByRole('heading', { name: 'Roll recovery, recorded by the M3 core' })).toBeTruthy();
  fireEvent.click(screen.getByRole('tab', { name: 'Map' }));
  const map = screen.getByRole('tabpanel', { name: 'Map' });
  expect(within(map).getByText(/has no location/)).toBeTruthy();
  // A replay keeps its scenario, so the map offers none to pick.
  expect(within(map).queryByRole('button')).toBeNull();
});

it('starts a new run at a place picked on the map, in its field and declination, the waypoints moved with it', async () => {
  const blobs = captureExports();
  await renderPaused();
  steps(10);
  fireEvent.click(radio('Start here'));
  const picked = mapAt(4000, -3000);
  clickMap(picked);

  await waitFor(() => expect(surface.started.length).toBe(2));
  expect(button('Pause')).toBeTruthy();
  fireEvent.click(button('Run to end'));

  fireEvent.click(button('Export run'));
  const recording = JSON.parse(await blobs[0]!.text());
  const at = recording.scenario.origin;
  expect(at).toEqual({ latitudeRad: expect.closeTo(picked[1] / DEG, 12), longitudeRad: expect.closeTo(picked[0] / DEG, 12), altitudeM: origin.altitudeM });
  expect(surface.started[1]?.bounds[0]).toEqual(close(lngLat(at)));
  const moved = relocateQuadScenario(square, at);
  expect(recording.scenario.flight.attitude.declinationRad).toBe(dipoleField(at.latitudeRad, at.longitudeRad).declinationRad);
  expect(recording.scenario.flight.attitude.declinationRad).not.toBeCloseTo(square.flight.attitude.declinationRad, 6);
  expect(recording.scenario.mission).toEqual(moved.mission);
  for (const [i, w] of moved.mission!.entries()) {
    const before = nedFromGeodetic(origin, { ...square.mission![i]!, altitudeM: 0 });
    const after = nedFromGeodetic(at, { ...w, altitudeM: 0 });
    expect([after.x, after.y, w.altitudeM]).toEqual([expect.closeTo(before.x, 6), expect.closeTo(before.y, 6), square.mission![i]!.altitudeM]);
  }
  expect(recording.events).toEqual([]);
  // The GPS reads there.
  const fix = recording.samples.at(-1).sensors.gps;
  const fromThere = nedFromGeodetic(at, { ...fix, altitudeM: 0 });
  expect(Math.hypot(fromThere.x, fromThere.y)).toBeLessThan(20);

  // A scenario picked afterwards starts where it starts.
  fireEvent.change(screen.getByRole('combobox', { name: 'Scenario' }), { target: { value: '0' } });
  await waitFor(() => expect(surface.started.length).toBe(3));
  expect(surface.started[2]?.bounds[0]).toEqual(close(lngLat(origin)));
});

it('starts nowhere past 85° of latitude, and says why, the run still there to step', async () => {
  await renderPaused();
  steps(5);
  fireEvent.click(radio('Start here'));
  clickMap([20, 86]);
  expect(screen.getByRole('alert').textContent).toMatch(/^✗The run cannot start there: place\.latitudeRad must be within ±[\d.]+ \(85°\), got 1\.50/);
  expect(surface.started).toHaveLength(1);
  expect(button('Step 2 ms').disabled).toBe(false);
});

it('keeps the mission edits and the sensor changes on Reset, and drops the setpoint flown to', async () => {
  const blobs = captureExports();
  await renderPaused();
  steps(5);
  clickMap(mapAt(-10, 10));
  fireEvent.click(screen.getByRole('checkbox', { name: 'GPS outage' }));
  const sigma = within(screen.getByRole('group', { name: 'Barometer' })).getByLabelText<HTMLInputElement>(/^Pressure σ /);
  fireEvent.change(sigma, { target: { value: '3' } });
  fireEvent.keyDown(sigma, { key: 'Enter' });
  fireEvent.click(radio('Fly here'));
  clickMap(mapAt(3, -4));
  steps(5);
  const edited = lastDraw().route;
  expect(edited).toHaveLength(5);

  fireEvent.click(button('Reset'));
  expect(lastDraw().route).toEqual(edited);
  expect(screen.getByRole<HTMLInputElement>('checkbox', { name: 'GPS outage' }).checked).toBe(true);
  expect(sigma.value).toBe('3');
  expect(radio('Mission').checked).toBe(true);
  fireEvent.click(button('Run to end'));

  fireEvent.click(button('Export run'));
  const events: QuadEventAt[] = JSON.parse(await blobs[0]!.text()).events;
  expect(events.map((e) => [e.tick, e.event.kind])).toEqual([
    [0, 'gps'],
    [0, 'baro'],
    [0, 'mission'],
  ]);
  expect(events[2]?.event).toMatchObject({ kind: 'mission', current: 0 });
});

it('takes no edits once the run is over or in a replay, and starts nowhere new in a replay', async () => {
  const blobs = captureExports();
  await renderPaused();
  fireEvent.click(button('Run to end'));
  expect([radio('Add a waypoint').disabled, radio('Start here').disabled]).toEqual([true, false]);
  clickMap(mapAt(-10, 10));
  expect(lastDraw().route).toHaveLength(4);

  fireEvent.click(button('Export run'));
  await importRecording(await blobs[0]!.text());
  // Still flying, as well as once it is over.
  expect([radio('Add a waypoint').disabled, radio('Fly here').disabled, radio('Start here').disabled]).toEqual([true, true, true]);
  clickMap(mapAt(-10, 10));
  fireEvent.click(button('Run to end'));
  await screen.findByText(/^Replay (matches|differs)/);
  expect(lastDraw().route).toHaveLength(4);
  expect([radio('Add a waypoint').disabled, radio('Fly here').disabled, radio('Start here').disabled]).toEqual([true, true, true]);
  expect(screen.getByRole<HTMLSelectElement>('combobox', { name: 'Scenario' }).disabled).toBe(true);
  const maps = surface.started.length;
  fireEvent.click(radio('Start here'));
  clickMap(mapAt(4000, 0));
  expect(surface.started).toHaveLength(maps);
  expect(screen.getByText('Replay matches recording')).toBeTruthy();
});
