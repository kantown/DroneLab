// @vitest-environment happy-dom
import { defaultQuadParams } from '@dronelab/physics';
import type { QuadSample } from '@dronelab/scenarios';
import { act, cleanup, render, screen } from '@testing-library/react';
import type { BufferGeometry, Object3D, Scene } from 'three';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { QuadView, type QuadViewProps, type SceneRenderer } from '../src/QuadView';
import { sceneVector } from '../src/scene';
import { about, quadSample } from './quad-samples';

const CONTROL_DT_S = 0.05;
const NAN = Number.NaN;
const initial = { positionM: { x: 0, y: 0, z: -1 }, attitude: about('z', 10) };
// Ticks 4 and 10 lost what placed the vehicle, as a log's can.
const run: QuadSample[] = Array.from({ length: 11 }, (_, k) =>
  quadSample(
    k * CONTROL_DT_S,
    k === 4 || k === 10
      ? { positionM: { x: NAN, y: NAN, z: NAN }, attitude: { w: NAN, x: NAN, y: NAN, z: NAN } }
      : { positionM: { x: 0, y: 0.2 * k, z: -1 - 0.1 * k }, attitude: about('z', 10 + 3 * k) },
  ),
);

type ResizeCallback = (entries: { contentRect: { width: number } }[]) => void;
let resize: ResizeCallback | undefined;
let rendered: Scene | undefined;
const renderer: SceneRenderer = {
  setPixelRatio() {},
  setSize() {},
  render: (scene) => void (rendered = scene),
  dispose() {},
};

beforeEach(() => {
  vi.stubGlobal(
    'ResizeObserver',
    class {
      constructor(callback: ResizeCallback) {
        resize = callback;
      }
      observe() {}
      disconnect() {}
    },
  );
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  rendered = undefined;
});

const props = (hoverS: number | null): QuadViewProps => ({
  samples: run,
  hoverS,
  controlDtS: CONTROL_DT_S,
  vehicle: defaultQuadParams,
  initial,
  createRenderer: () => renderer,
});
const quadAt = () => (rendered!.getObjectByName('quad') as Object3D).position.toArray();
const track = () => Array.from((rendered!.getObjectByName('track') as Object3D & { geometry: BufferGeometry }).geometry.attributes.position!.array);
const readout = () => document.querySelector('.view-readout')?.textContent;

it('keeps the quad where it last was at a tick with no pose, draws no track there, and says there is no data', () => {
  const { rerender } = render(<QuadView {...props(null)} />);
  act(() => resize?.([{ contentRect: { width: 600 } }]));
  expect(quadAt()).toEqual(sceneVector(run[9]!.positionM).toArray());
  expect(track()).toHaveLength(9 * 3);
  expect(track().every(Number.isFinite)).toBe(true);
  expect(readout()).toBe('Latest: t = 0.500 s · no data');
  expect(screen.getByRole('img').getAttribute('aria-label')).toBe('The quad in 3D. Latest: t = 0.500 s: no data.');

  rerender(<QuadView {...props(0.2)} />);
  expect(quadAt()).toEqual(sceneVector(run[3]!.positionM).toArray());
  expect(readout()).toBe('Hovered: t = 0.200 s · no data');

  rerender(<QuadView {...props(0.15)} />);
  expect(readout()).toBe('Hovered: t = 0.150 s · north 0.00 m, east +0.60 m, altitude +1.30 m, heading 19°');
});
