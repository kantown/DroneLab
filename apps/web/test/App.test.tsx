// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { rollRecovery, type AxisScenario } from '@dronelab/scenarios';
import { cleanup, render, screen } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { App } from '../src/App';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));

function serveWasm(status: number) {
  vi.stubGlobal(
    'fetch',
    vi.fn(async () => ({ ok: status === 200, status, arrayBuffer: async () => new Uint8Array(wasm).buffer })),
  );
}

beforeEach(() => {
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

it('runs the scenario and shows Pass with a table row every 0.1 s', async () => {
  serveWasm(200);
  const { container } = render(<App />);

  expect(await screen.findByText('Pass')).toBeTruthy();
  expect(screen.getByRole('heading', { name: 'Roll recovery' })).toBeTruthy();
  const rows = container.querySelectorAll('tbody tr');
  expect(rows).toHaveLength(rollRecovery.durationS / 0.1 + 1);
  expect(rows[1]?.firstElementChild?.textContent).toBe('0.1');
});

it('shows Fail with the reasons for a scenario that does not settle', async () => {
  serveWasm(200);
  const uncontrolled: AxisScenario = {
    ...rollRecovery,
    flight: { ...rollRecovery.flight, roll: { ...rollRecovery.flight.roll, kp: 0, kd: 0 } },
  };
  render(<App scenario={uncontrolled} />);

  expect(await screen.findByText(/^Fail: settled \|roll - target\| violated at t=5\.000 s$/)).toBeTruthy();
  expect(screen.queryByText('Pass')).toBeNull();
});

it('shows the error and no verdict when the WASM cannot be fetched', async () => {
  serveWasm(404);
  render(<App />);

  expect(await screen.findByText('Error: flight_core.wasm: HTTP 404')).toBeTruthy();
  expect(screen.queryByText('Pass')).toBeNull();
});

it('shows why a scenario cannot run instead of crashing', async () => {
  serveWasm(200);
  render(<App scenario={{ ...rollRecovery, durationS: 10.0005 }} />);

  expect(await screen.findByText('Error: durationS / controlDtS must be a whole number, got 5000.25')).toBeTruthy();
  expect(screen.queryByText('Pass')).toBeNull();
});
