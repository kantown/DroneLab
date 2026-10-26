// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore, FLIGHT_MODE_POSITION } from '@dronelab/flight-wasm';
import { geodeticFromNed } from '@dronelab/physics';
import { createQuadRecording, createQuadSim, quadRollRecovery, type QuadEventAt, type QuadScenario, type QuadWaypoint } from '@dronelab/scenarios';
import { cleanup, fireEvent, render, screen, waitFor } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { App } from '../src/App';
import type { MapOverlays, MapSurfaceOptions } from '../src/map';
import { fakeFrames } from './frames';

// The page's map, standing in for MapLibre so the test sees what the page hands it.
const surface = vi.hoisted(() => ({ started: [] as MapSurfaceOptions[], draws: [] as MapOverlays[] }));
vi.mock('../src/mapSurface', () => ({
  maplibreSurface: (_: HTMLElement, options: MapSurfaceOptions) => {
    surface.started.push(options);
    return { draw: (overlays: MapOverlays) => surface.draws.push(overlays), resize() {}, restyle() {}, dispose() {} };
  },
}));

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const DEG = 180 / Math.PI;
const RAD = Math.PI / 180;

const origin = { latitudeRad: 52.2 * RAD, longitudeRad: 21 * RAD, altitudeM: 100 };
const waypoint = (north: number, east: number): QuadWaypoint => {
  const { latitudeRad, longitudeRad } = geodeticFromNed(origin, { x: north, y: east, z: 0 });
  return { latitudeRad, longitudeRad, altitudeM: 5 };
};
const mission = [waypoint(20, 0), waypoint(20, 20)];
const located: QuadScenario = {
  ...quadRollRecovery,
  // Off the origin, so the map shows where the run starts.
  initial: { ...quadRollRecovery.initial, positionM: { ...quadRollRecovery.initial.positionM, x: 3, y: -2 } },
  origin,
  mission,
  target: { ...quadRollRecovery.target, mode: FLIGHT_MODE_POSITION, ...waypoint(5, 5), altitudeM: 0 },
};
const lngLat = ({ latitudeRad, longitudeRad }: { latitudeRad: number; longitudeRad: number }) => [longitudeRad * DEG, latitudeRad * DEG];

beforeEach(() => {
  surface.started.length = 0;
  surface.draws.length = 0;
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
});

const button = (name: string) => screen.getByRole<HTMLButtonElement>('button', { name });

it('draws the live run on the map: its start, its samples, the scenario’s waypoints and its target', async () => {
  // No frame runs, so the run waits at its start until the test runs it to the end.
  fakeFrames();
  render(<App scenario={located} />);
  await screen.findByRole('button', { name: 'Run to end' });
  await waitFor(() => expect(surface.draws.length).toBeGreaterThan(0));
  expect(surface.started[0]?.bounds).toEqual([lngLat(origin), lngLat(mission[1]!)]);
  expect(surface.draws[0]?.vehicle.at).toEqual(lngLat(geodeticFromNed(origin, located.initial.positionM)));

  fireEvent.click(button('Run to end'));
  const sim = createQuadSim(located, await createFlightCore(wasm));
  while (!sim.done) sim.step();
  const last = surface.draws.at(-1);
  expect(last?.vehicle.at).toEqual(lngLat(geodeticFromNed(origin, sim.samples.at(-1)!.positionM)));
  // Every 0.1 s of 10 s, at 500 Hz.
  expect(last?.track).toHaveLength(101);
  expect(last?.waypoints.map((w) => w.at)).toEqual(mission.map(lngLat));
  expect(last?.target).toEqual(lngLat(located.target));
});

it('draws the mission a replayed run edits', async () => {
  const edited = [waypoint(-10, 0)];
  const schedule: QuadEventAt[] = [{ tick: 100, event: { kind: 'mission', waypoints: edited, current: 0 } }];
  const sim = createQuadSim(located, await createFlightCore(wasm), schedule);
  while (!sim.done) sim.step();
  render(<App scenario={quadRollRecovery} />);
  // Ended, so the button comes back only with the imported run.
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));
  fireEvent.change(screen.getByLabelText('Recording file'), {
    target: { files: [new File([JSON.stringify(createQuadRecording(located, sim))], 'run.json', { type: 'application/json' })] },
  });
  await waitFor(() => expect(button('Run to end').disabled).toBe(false));
  fireEvent.click(button('Run to end'));
  await waitFor(() => expect(surface.draws.at(-1)?.waypoints.map((w) => w.at)).toEqual(edited.map(lngLat)));
});
