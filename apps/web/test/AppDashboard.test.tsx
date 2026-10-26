// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { quadRollRecovery, quadSquareMission, type QuadScenario } from '@dronelab/scenarios';
import { cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { App } from '../src/App';
import type { MapSurfaceOptions } from '../src/map';
import { fakeFrames } from './frames';

const surface = vi.hoisted(() => ({ started: [] as MapSurfaceOptions[], disposed: 0 }));
vi.mock('../src/mapSurface', () => ({
  maplibreSurface: (_: HTMLElement, options: MapSurfaceOptions) => {
    surface.started.push(options);
    return { draw() {}, resize() {}, restyle() {}, dispose: () => void surface.disposed++ };
  },
}));

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
// Cut short so a test runs it to the end at once.
const square: QuadScenario = { ...quadSquareMission, durationS: 3 };

beforeEach(() => {
  surface.started.length = 0;
  surface.disposed = 0;
  fakeFrames();
  vi.stubGlobal('fetch', vi.fn(async () => ({ ok: true, status: 200, arrayBuffer: async () => new Uint8Array(wasm).buffer })));
  // Wide enough to draw the charts, so that their readouts show what they plot.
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
const selectedTab = (tablist: string) => within(screen.getByRole('tablist', { name: tablist })).getByRole('tab', { selected: true }).textContent;
const follows = (elements: Element[]) =>
  elements.slice(1).every((el, i) => (elements[i]!.compareDocumentPosition(el) & Node.DOCUMENT_POSITION_FOLLOWING) !== 0);

it('starts on the square mission, on its map and its navigation charts', async () => {
  render(<App />);
  await screen.findByRole('button', { name: 'Pause' });
  expect(screen.getByRole('heading', { name: 'Square mission' })).toBeTruthy();
  expect(screen.getByRole<HTMLSelectElement>('combobox', { name: 'Scenario' }).selectedOptions[0]?.textContent).toBe('Square mission');
  expect(selectedTab('Views')).toBe('Map');
  expect(selectedTab('Charts')).toBe('Navigation');
  await waitFor(() => expect(surface.started).toHaveLength(1));
});

it('opens a run without a place on its 3D view and its attitude charts', async () => {
  render(<App scenario={quadRollRecovery} />);
  await screen.findByRole('button', { name: 'Pause' });
  expect(selectedTab('Views')).toBe('3D');
  expect(selectedTab('Charts')).toBe('Attitude');
});

it('keeps the name, the scenario, the timeline, the time and the verdict in the bar, in that order', async () => {
  render(<App scenario={quadRollRecovery} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  // The page's banner, outside the main content.
  const header = document.querySelector<HTMLElement>('body > div > header')!;
  expect(header.nextElementSibling?.tagName).toBe('MAIN');
  const bar = within(header);
  const order = () => [
    bar.getByRole('heading', { name: 'DroneLab', level: 1 }),
    bar.getByRole('combobox', { name: 'Scenario' }),
    bar.getByRole('group', { name: 'Timeline' }),
    bar.getByRole('button', { name: /^(Play|Pause)$/ }),
    bar.getByRole('button', { name: 'Step 2 ms' }),
    bar.getByRole('button', { name: 'Reset' }),
    bar.getByRole('button', { name: 'Run to end' }),
    bar.getByRole('combobox', { name: 'Speed' }),
    bar.getByText(/^t = \d+\.\d{3} s$/),
  ];
  expect(follows([...order(), bar.getByText('Paused at 0 %')])).toBe(true);

  fireEvent.click(button('Run to end'));
  expect(follows([...order(), bar.getByText('Pass')])).toBe(true);
  expect(screen.getAllByRole('group', { name: 'Timeline' })).toHaveLength(1);
});

it('hands the bar its height to the page, for the view that sticks under it', async () => {
  vi.spyOn(HTMLElement.prototype, 'offsetHeight', 'get').mockImplementation(function (this: HTMLElement) {
    return this.classList.contains('app-bar') ? 101 : 0;
  });
  render(<App scenario={quadRollRecovery} />);
  await screen.findByRole('button', { name: 'Pause' });
  expect(document.querySelector('main')!.style.getPropertyValue('--bar-height')).toBe('101px');
});

it('switches the views by their tabs, from the keyboard too, keeping the map and its tools while the 3D view shows', async () => {
  render(<App scenario={square} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  await waitFor(() => expect(surface.started).toHaveLength(1));
  const map = screen.getByRole('tab', { name: 'Map' });
  await waitFor(() => expect(document.querySelector('.quad-view')).toBeTruthy());
  const quad = document.querySelector('.quad-view')!;
  expect(quad.closest<HTMLElement>('[role="tabpanel"]')!.hidden).toBe(true);

  map.focus();
  fireEvent.keyDown(map, { key: 'ArrowRight' });
  expect(selectedTab('Views')).toBe('3D');
  expect(document.activeElement?.textContent).toBe('3D');
  expect(screen.getByRole('tabpanel', { name: '3D' }).contains(quad)).toBe(true);
  expect(screen.queryByRole('tabpanel', { name: 'Map' })).toBeNull();
  expect([surface.started.length, surface.disposed]).toEqual([1, 0]);
  expect(screen.getByRole('radio', { name: 'Fly here' })).toBeTruthy();

  fireEvent.keyDown(document.activeElement!, { key: 'ArrowLeft' });
  expect(selectedTab('Views')).toBe('Map');
  fireEvent.click(screen.getByRole('tab', { name: '3D' }));
  // The view picked holds for the next scenario.
  fireEvent.change(screen.getByRole('combobox', { name: 'Scenario' }), { target: { value: '2' } });
  expect(screen.getByRole('heading', { name: 'Position hold' })).toBeTruthy();
  expect(selectedTab('Views')).toBe('3D');
});

it('puts the map tools and the waypoints among the controls, after the setpoint and before the kick and the sensors', async () => {
  render(<App scenario={square} />);
  await screen.findByRole('button', { name: 'Pause' });
  const controls = within(await screen.findByRole('complementary', { name: 'Controls' }));
  const tools = await controls.findByRole('group', { name: 'A click on the map' });
  expect(
    follows([
      controls.getByRole('group', { name: 'Mode' }),
      controls.getByRole('group', { name: 'Setpoint' }),
      tools,
      controls.getByRole('list', { name: 'Waypoints' }),
      controls.getByRole('form', { name: 'Kick (°/s)' }),
      controls.getByText('IMU', { selector: 'summary' }),
      controls.getByText('Sensors', { selector: 'summary' }),
    ]),
  ).toBe(true);
  expect(within(screen.getByRole('tabpanel', { name: 'Map' })).queryByRole('group', { name: 'A click on the map' })).toBeNull();
});

it('reads every chart shown and both views at the time one chart is hovered, and the latest again when the hover ends', async () => {
  render(<App scenario={square} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));
  await waitFor(() => expect(surface.started).toHaveLength(1));
  const readouts = () => [...document.querySelectorAll('.map-view .view-readout, .quad-view .view-readout')].map((el) => el.textContent?.split(' · ')[0]);
  expect(readouts()).toEqual(['Latest: t = 3.000 s', 'Latest: t = 3.000 s']);

  const plot = screen.getByRole('img', { name: /^True altitude, the barometer/ });
  plot.getBoundingClientRect = () => ({ left: 0 }) as DOMRect;
  // The plot spans x = 48..584 for t = 0..3 s.
  fireEvent.pointerMove(plot, { clientX: 48 + 536 / 3 });
  const times = [...document.querySelectorAll('.tooltip-time')].map((el) => el.textContent);
  expect(times).toEqual(Array(screen.getAllByRole('img', { name: / over 3 s/ }).length).fill('t = 1.000 s'));
  expect(times).toHaveLength(8);
  expect(readouts()).toEqual(['Hovered: t = 1.000 s', 'Hovered: t = 1.000 s']);

  fireEvent.pointerLeave(plot);
  expect(document.querySelector('.tooltip')).toBeNull();
  expect(readouts()).toEqual(['Latest: t = 3.000 s', 'Latest: t = 3.000 s']);
});

it('starts the tuning, the IMU and the sensors folded away, each opening on its summary', async () => {
  render(<App scenario={square} />);
  await screen.findByRole('button', { name: 'Pause' });
  for (const name of ['Tuning', 'IMU', 'Sensors']) {
    const summary = screen.getByText(name, { selector: 'summary' });
    const details = summary.closest('details')!;
    expect([name, details.open]).toEqual([name, false]);
    fireEvent.click(summary);
    expect([name, details.open]).toEqual([name, true]);
  }
});
