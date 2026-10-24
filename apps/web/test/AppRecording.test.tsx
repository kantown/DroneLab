// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore } from '@dronelab/flight-wasm';
import {
  createAxisRecording,
  createAxisSim,
  rollRecovery,
  type AxisEventAt,
  type AxisScenario,
} from '@dronelab/scenarios';
import { cleanup, fireEvent, render, screen } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { App } from '../src/App';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const DEG = Math.PI / 180;

beforeEach(() => {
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

const kickAt = (tick: number, deg: number): AxisEventAt => ({
  tick,
  event: { kind: 'disturb', deltaRollRad: deg * DEG, deltaRollRateRadS: 0 },
});

// A run of `scenario` kicked by `schedule`, as the JSON file an export writes.
async function recordingFile(schedule: AxisEventAt[], scenario: AxisScenario = rollRecovery): Promise<string> {
  const sim = createAxisSim(scenario, await createFlightCore(wasm), schedule);
  while (!sim.done) sim.step();
  return JSON.stringify(createAxisRecording(scenario, sim));
}

async function renderApp() {
  render(<App />);
  await screen.findByText('Pass');
}

const importFile = (contents: string) =>
  fireEvent.change(screen.getByLabelText('Recording file'), {
    target: { files: [new File([contents], 'run.json', { type: 'application/json' })] },
  });

const replayStatus = () => screen.findByText(/^Replay (matches|differs)/);

it('switches to the recorded scenario and replays its events', async () => {
  await renderApp();
  const tilted = { ...rollRecovery, name: 'tilted recovery', initial: { rollRad: 5 * DEG, rollRateRadS: 0 } };

  importFile(await recordingFile([kickAt(1000, 15)], tilted));

  expect((await replayStatus()).textContent).toBe('✓Replay matches recording');
  expect(screen.getByRole('heading', { name: 'Tilted recovery' })).toBeTruthy();
  expect(screen.getByText(/^5° → 0°/)).toBeTruthy();
});

it('replays each import of an identical scenario with its own events', async () => {
  await renderApp();
  const early = await recordingFile([kickAt(500, 10)]);
  const tampered = JSON.parse(await recordingFile([kickAt(2000, -8)]));
  tampered.samples[2500].output.motorLeft += 1e-6;

  importFile(early);
  expect((await replayStatus()).textContent).toBe('✓Replay matches recording');
  // Without its kick at tick 2000 the replay would already differ there.
  importFile(JSON.stringify(tampered));
  await screen.findByText(/^Replay differs from recording: output\.motorLeft differs at tick 2500: /);
  importFile(early);
  await screen.findByText('Replay matches recording');
});

it('shows where a tampered recording differs from its replay', async () => {
  await renderApp();
  const edited = JSON.parse(await recordingFile([kickAt(500, 10)]));
  edited.samples[2500].output.motorLeft += 1e-6;

  importFile(JSON.stringify(edited));
  expect((await replayStatus()).textContent).toMatch(/^✗Replay differs from recording: output\.motorLeft differs at tick 2500: /);
  expect(screen.getByText('✗', { selector: '.recording .icon.critical' })).toBeTruthy();
});

it('shows an import error and keeps the current run and replay', async () => {
  await renderApp();
  const tilted = { ...rollRecovery, name: 'tilted recovery' };
  importFile(await recordingFile([], tilted));
  await replayStatus();

  importFile('{"format":"dronelab.axis-run","version":1,"scenario":{"name":"x"}}');
  expect((await screen.findByRole('alert')).textContent).toBe(
    '✗Import failed: scenario.durationS must be a finite number, got nothing',
  );
  expect(screen.getByRole('heading', { name: 'Tilted recovery' })).toBeTruthy();
  expect(screen.getByText('Pass')).toBeTruthy();
  expect(screen.getByText('Replay matches recording')).toBeTruthy();
});

it('replays its own export', async () => {
  const blobs: Blob[] = [];
  vi.spyOn(URL, 'createObjectURL').mockImplementation((blob) => {
    blobs.push(blob as Blob);
    return 'blob:export';
  });
  vi.spyOn(URL, 'revokeObjectURL').mockImplementation(() => {});
  vi.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(() => {});
  await renderApp();

  fireEvent.click(screen.getByRole('button', { name: 'Export run' }));
  importFile(await blobs[0]!.text());
  expect((await replayStatus()).textContent).toBe('✓Replay matches recording');
});
