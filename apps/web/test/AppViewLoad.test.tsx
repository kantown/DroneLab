// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { cleanup, fireEvent, render, screen } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { App } from '../src/App';

// As when the 3D view's chunk cannot be fetched.
vi.mock('../src/QuadView', () => {
  throw new Error('chunk QuadView failed to load');
});

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));

beforeEach(() => {
  vi.stubGlobal('fetch', vi.fn(async () => ({ ok: true, status: 200, arrayBuffer: async () => new Uint8Array(wasm).buffer })));
  vi.stubGlobal(
    'ResizeObserver',
    class {
      observe() {}
      disconnect() {}
    },
  );
  // React reports the error it caught; the test is that it went no further.
  vi.spyOn(console, 'error').mockImplementation(() => {});
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  vi.restoreAllMocks();
});

it('keeps the run, its charts and its verdict when the 3D view cannot load', async () => {
  render(<App />);
  expect(await screen.findByText(/^The 3D view could not load: .+\.$/)).toBeTruthy();
  fireEvent.click(screen.getByRole('button', { name: 'Run to end' }));
  expect(screen.getByText('Pass')).toBeTruthy();
  expect(screen.getByText('Roll table (every 0.1 s)')).toBeTruthy();
  expect(screen.getByRole('button', { name: 'Export run' })).toBeTruthy();
});
