// @vitest-environment happy-dom
import { defaultQuadParams } from '@dronelab/physics';
import type { QuadInitial, QuadSample } from '@dronelab/scenarios';
import { act, cleanup, fireEvent, render, screen } from '@testing-library/react';
import { BufferGeometry, Material, type Camera, type Object3D, PerspectiveCamera, type Scene } from 'three';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { headingDeg, QuadView, viewHeight, type CreateRenderer, type QuadViewProps, type SceneRenderer } from '../src/QuadView';
import { sceneVector } from '../src/scene';
import { about, quadSample } from './quad-samples';

const CONTROL_DT_S = 0.05;
const initial: QuadInitial = { positionM: { x: 0, y: 0, z: -1 }, attitude: about('z', 10) };
// Climbing 0.1 m and drifting 0.2 m east per tick, yawed 3 degrees more each tick.
const run: QuadSample[] = Array.from({ length: 11 }, (_, k) =>
  quadSample(k * CONTROL_DT_S, { positionM: { x: 0, y: 0.2 * k, z: -1 - 0.1 * k }, attitude: about('z', 10 + 3 * k) }),
);

type ResizeCallback = (entries: { contentRect: { width: number } }[]) => void;
let resize: ResizeCallback | undefined;
let observed: Element | undefined;
const disconnect = vi.fn();
let schemeListeners: (() => void)[] = [];

interface Fake extends SceneRenderer {
  render: ReturnType<typeof vi.fn<(scene: Scene, camera: Camera) => void>>;
  setSize: ReturnType<typeof vi.fn<(width: number, height: number) => void>>;
  setPixelRatio: ReturnType<typeof vi.fn<(ratio: number) => void>>;
  dispose: ReturnType<typeof vi.fn<() => void>>;
}

let fake: Fake;
let canvasGiven: HTMLCanvasElement | undefined;
const createRenderer: CreateRenderer = (canvas) => {
  canvasGiven = canvas;
  return fake;
};

beforeEach(() => {
  fake = { render: vi.fn(), setSize: vi.fn(), setPixelRatio: vi.fn(), dispose: vi.fn() };
  vi.stubGlobal(
    'ResizeObserver',
    class {
      constructor(callback: ResizeCallback) {
        resize = callback;
      }
      observe(el: Element) {
        observed = el;
      }
      disconnect = disconnect;
    },
  );
  schemeListeners = [];
  vi.stubGlobal('matchMedia', () => ({
    matches: false,
    addEventListener: (_: string, listener: () => void) => schemeListeners.push(listener),
    removeEventListener: (_: string, listener: () => void) => (schemeListeners = schemeListeners.filter((l) => l !== listener)),
  }));
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  vi.restoreAllMocks();
  disconnect.mockClear();
  resize = undefined;
  observed = undefined;
  canvasGiven = undefined;
});

const props = (change: Partial<QuadViewProps> = {}): QuadViewProps => ({
  samples: run,
  hoverS: null,
  controlDtS: CONTROL_DT_S,
  vehicle: defaultQuadParams,
  initial,
  createRenderer,
  ...change,
});

const lastScene = () => fake.render.mock.lastCall?.[0] as Scene;
const lastCamera = () => fake.render.mock.lastCall?.[1] as PerspectiveCamera;
const quadAt = () => (lastScene().getObjectByName('quad') as Object3D).position.toArray();
const readout = () => document.querySelector('.view-readout')?.textContent;

function measured(change?: Partial<QuadViewProps>, width = 600) {
  const view = render(<QuadView {...props(change)} />);
  act(() => resize?.([{ contentRect: { width } }]));
  return view;
}

it('draws on the canvas it renders, only once the container has been measured', () => {
  render(<QuadView {...props()} />);
  expect(canvasGiven).toBe(screen.getByRole('img', { name: /^The quad in 3D\./ }));
  expect(observed).toBe(canvasGiven?.parentElement);
  expect(fake.render).not.toHaveBeenCalled();

  act(() => resize?.([{ contentRect: { width: 600 } }]));
  expect(fake.render).toHaveBeenCalledOnce();
});

it('sizes the renderer and the camera to the container, and follows a resize', () => {
  measured();
  expect(fake.setSize).toHaveBeenLastCalledWith(600, viewHeight(600));
  expect(lastCamera().aspect).toBeCloseTo(600 / viewHeight(600), 12);

  act(() => resize?.([{ contentRect: { width: 360 } }]));
  expect(fake.setSize).toHaveBeenLastCalledWith(360, 240);
  expect(lastCamera().aspect).toBeCloseTo(360 / 240, 12);
  expect(fake.render).toHaveBeenCalledTimes(2);
  expect([viewHeight(2000), viewHeight(640), viewHeight(200)]).toEqual([440, 360, 240]);
});

it('shows the latest sample and its track, and renders again on a new sample', () => {
  const { rerender } = measured({ samples: run.slice(0, 5) });
  expect(quadAt()).toEqual(sceneVector(run[4]!.positionM).toArray());
  expect(lastScene().getObjectByName('track')).toMatchObject({ geometry: { attributes: { position: { count: 5 } } } });
  const before = fake.render.mock.calls.length;

  rerender(<QuadView {...props()} />);
  expect(fake.render.mock.calls.length).toBe(before + 1);
  expect(quadAt()).toEqual(sceneVector(run[10]!.positionM).toArray());
  expect(readout()).toBe('Latest: t = 0.500 s · north 0.00 m, east +2.00 m, altitude +2.00 m, heading 40°');
});

it('places the quad at the hovered time, keeps the whole track, and returns to the latest when the hover ends', () => {
  const { rerender } = measured();
  const before = fake.render.mock.calls.length;

  rerender(<QuadView {...props({ hoverS: 0.14 })} />);
  expect(fake.render.mock.calls.length).toBe(before + 1);
  expect(quadAt()).toEqual(sceneVector(run[3]!.positionM).toArray());
  expect(lastScene().getObjectByName('track')).toMatchObject({ geometry: { attributes: { position: { count: 11 } } } });
  expect(readout()).toBe('Hovered: t = 0.150 s · north 0.00 m, east +0.60 m, altitude +1.30 m, heading 19°');
  expect(screen.getByRole('img').getAttribute('aria-label')).toBe(
    'The quad in 3D. Hovered: t = 0.150 s: north 0.00 m, east +0.60 m, altitude +1.30 m, heading 19°.',
  );

  rerender(<QuadView {...props({ hoverS: null })} />);
  expect(quadAt()).toEqual(sceneVector(run[10]!.positionM).toArray());
  expect(readout()).toMatch(/^Latest: t = 0\.500 s/);
});

it('keeps the camera on the quad as it moves, at the same offset', () => {
  const { rerender } = measured({ samples: run.slice(0, 2) });
  const camera = lastCamera();
  const offset = camera.position.clone().sub(sceneVector(run[1]!.positionM));

  rerender(<QuadView {...props()} />);
  expect(camera.position.clone().sub(sceneVector(run[10]!.positionM)).distanceTo(offset)).toBeLessThan(1e-9);
});

it('shows the start pose over its grid before the first tick', () => {
  measured({ samples: [] });
  expect(quadAt()).toEqual([0, 1, 0]);
  expect(lastScene().getObjectByName('grid')?.position.y).toBe(1);
  expect(readout()).toBe('Before the first tick · north 0.00 m, east 0.00 m, altitude +1.00 m, heading 10°');
});

it('frames the quad from behind at first, then from the preset chosen', () => {
  measured();
  const camera = lastCamera();
  const target = sceneVector(run[10]!.positionM);
  const from = () => camera.position.clone().sub(target).normalize();
  expect(from().y).toBeGreaterThan(0.3);
  expect(from().y).toBeLessThan(0.6);

  const before = fake.render.mock.calls.length;
  fireEvent.click(screen.getByRole('button', { name: 'Above' }));
  expect(fake.render.mock.calls.length).toBe(before + 1);
  expect(from().y).toBeGreaterThan(0.99);
  fireEvent.click(screen.getByRole('button', { name: 'Side' }));
  expect(Math.abs(from().y)).toBeLessThan(1e-9);
  fireEvent.click(screen.getByRole('button', { name: 'Behind' }));
  expect(from().y).toBeGreaterThan(0.3);
});

it('renders again when the camera is orbited or zoomed', () => {
  measured();
  const camera = lastCamera();
  const before = fake.render.mock.calls.length;
  const distance = camera.position.distanceTo(sceneVector(run[10]!.positionM));

  fireEvent.wheel(screen.getByRole('img'), { deltaY: 100, deltaMode: 0 });
  expect(fake.render.mock.calls.length).toBeGreaterThan(before);
  expect(camera.position.distanceTo(sceneVector(run[10]!.positionM))).toBeGreaterThan(distance);

  // Zoomed far out, the far plane moves out with the camera, so the quad stays drawn.
  for (let i = 0; i < 80; i++) fireEvent.wheel(screen.getByRole('img'), { deltaY: 100, deltaMode: 0 });
  const far = camera.position.distanceTo(sceneVector(run[10]!.positionM));
  expect(far).toBeGreaterThan(20 * distance);
  expect(camera.far).toBeGreaterThan(far);
});

it('waits for a width before it sizes or draws anything', () => {
  render(<QuadView {...props()} />);
  act(() => resize?.([{ contentRect: { width: 0 } }]));
  expect(fake.setSize).not.toHaveBeenCalled();
  expect(fake.render).not.toHaveBeenCalled();

  act(() => resize?.([{ contentRect: { width: 600 } }]));
  expect(lastCamera().position.toArray().every(Number.isFinite)).toBe(true);
});

it('recolours the scene when the colour scheme changes', () => {
  measured();
  const before = fake.render.mock.calls.length;
  vi.spyOn(window, 'getComputedStyle').mockReturnValue({
    getPropertyValue: (name: string) => (name === '--text-primary' ? '#f0efec' : ''),
  } as CSSStyleDeclaration);
  act(() => schemeListeners.forEach((listener) => listener()));
  expect(fake.render.mock.calls.length).toBe(before + 1);
  const nose = lastScene().getObjectByName('nose') as Object3D & { material: { color: { getHexString(): string } } };
  expect(nose.material.color.getHexString()).toBe('f0efec');
});

it('disposes the renderer, the scene, the controls and the observers on unmount', () => {
  const { unmount } = measured();
  const scene = lastScene();
  const disposed: ReturnType<typeof vi.spyOn>[] = [];
  scene.traverse((object) => {
    if ('geometry' in object && object.geometry instanceof BufferGeometry) disposed.push(vi.spyOn(object.geometry, 'dispose'));
    if ('material' in object && object.material instanceof Material) disposed.push(vi.spyOn(object.material, 'dispose'));
  });
  const canvas = screen.getByRole('img');
  const calls = fake.render.mock.calls.length;

  unmount();
  expect(fake.dispose).toHaveBeenCalledOnce();
  expect(disconnect).toHaveBeenCalledOnce();
  expect(schemeListeners).toEqual([]);
  for (const spy of disposed) expect(spy).toHaveBeenCalled();
  // The controls let go of the canvas: a wheel on it draws nothing more.
  fireEvent.wheel(canvas, { deltaY: 100 });
  expect(fake.render.mock.calls.length).toBe(calls);
});

it('says the 3D view needs WebGL when the renderer cannot start, and keeps the readout and the table', () => {
  render(
    <QuadView
      {...props({
        createRenderer: () => {
          throw new Error('WebGL 2 is not available');
        },
      })}
    />,
  );
  expect(screen.getByText('The 3D view needs WebGL: WebGL 2 is not available.')).toBeTruthy();
  expect(screen.getByRole('img', { hidden: true }).hidden).toBe(true);
  expect(screen.getByRole('button', { name: 'Behind' }).hasAttribute('disabled')).toBe(true);
  expect(readout()).toMatch(/^Latest: t = 0\.500 s/);
  expect(screen.getByText('Position table (every 0.1 s)')).toBeTruthy();
});

it('drops the WebGL message once a renderer starts', () => {
  const { rerender } = render(
    <QuadView
      {...props({
        createRenderer: () => {
          throw new Error('WebGL 2 is not available');
        },
      })}
    />,
  );
  rerender(<QuadView {...props()} />);
  expect(screen.queryByText(/^The 3D view needs WebGL/)).toBeNull();
  expect(screen.getByRole('img').hidden).toBe(false);
});

it('asks for WebGL 2 itself when no renderer is given', () => {
  vi.spyOn(HTMLCanvasElement.prototype, 'getContext').mockReturnValue(null);
  render(<QuadView {...props({ createRenderer: undefined })} />);
  expect(screen.getByText('The 3D view needs WebGL: WebGL 2 is not available.')).toBeTruthy();
});

it('draws at the screen’s pixel ratio, at most 2', () => {
  vi.stubGlobal('devicePixelRatio', 3);
  measured();
  expect(fake.setPixelRatio).toHaveBeenCalledWith(2);
  cleanup();
  vi.stubGlobal('devicePixelRatio', 1.5);
  measured();
  expect(fake.setPixelRatio).toHaveBeenLastCalledWith(1.5);
});

it('lists the position every 0.1 s in NED, in metres', () => {
  const { container } = render(<QuadView {...props()} />);
  expect([...container.querySelectorAll('th')].map((th) => th.textContent)).toEqual(['t (s)', 'North (m)', 'East (m)', 'Down (m)']);
  const rows = [...container.querySelectorAll('tbody tr')].map((tr) => [...tr.querySelectorAll('td')].map((td) => td.textContent));
  expect(rows).toHaveLength(6);
  expect(rows[1]).toEqual(['0.1', '0.00', '+0.40', '-1.20']);
});

it('reads the heading clockwise from north, from 0 to 359', () => {
  expect(headingDeg({ positionM: { x: 0, y: 0, z: 0 }, attitude: about('z', -90) })).toBe(270);
  expect(headingDeg({ positionM: { x: 0, y: 0, z: 0 }, attitude: about('z', -0.2) })).toBe(0);
  expect(headingDeg({ positionM: { x: 0, y: 0, z: 0 }, attitude: about('z', 359.6) })).toBe(0);
});
