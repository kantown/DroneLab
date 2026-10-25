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
import { mpu6050ImuParams } from '@dronelab/sim-sensors';
import { cleanup, fireEvent, render, screen, waitFor } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { App } from '../src/App';
import { fakeFrames } from './frames';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const DEG = Math.PI / 180;

beforeEach(() => {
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

const kickAt = (tick: number, degS: number): AxisEventAt => ({
  tick,
  event: { kind: 'disturb', deltaRollRateRadS: degS * DEG },
});

// A run of `scenario` kicked by `schedule`, as the JSON file an export writes.
async function recordingFile(schedule: AxisEventAt[], scenario: AxisScenario = rollRecovery): Promise<string> {
  const sim = createAxisSim(scenario, await createFlightCore(wasm), schedule);
  while (!sim.done) sim.step();
  return JSON.stringify(createAxisRecording(scenario, sim));
}

const button = (name: string) => screen.getByRole<HTMLButtonElement>('button', { name });
const actualRoll = () => screen.getByText('Actual', { selector: 'dt' }).nextElementSibling?.textContent;

async function renderApp() {
  render(<App />);
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));
  await screen.findByText('Pass');
}

const importFile = (contents: string) =>
  fireEvent.change(screen.getByLabelText('Recording file'), {
    target: { files: [new File([contents], 'run.json', { type: 'application/json' })] },
  });

// The import restarts the run paused at tick 0; the timeline then plays it out.
async function importAndRun(contents: string) {
  importFile(contents);
  await waitFor(() => expect(button('Run to end').disabled).toBe(false));
  fireEvent.click(button('Run to end'));
}

const replayStatus = () => screen.findByText(/^Replay (matches|differs)/);

it('switches to the recorded scenario and replays its events', async () => {
  await renderApp();
  const tilted = { ...rollRecovery, name: 'tilted recovery', initial: { rollRad: 5 * DEG, rollRateRadS: 0 } };

  await importAndRun(await recordingFile([kickAt(1000, 150)], tilted));

  expect((await replayStatus()).textContent).toBe('✓Replay matches recording');
  expect(screen.getByRole('heading', { name: 'Tilted recovery' })).toBeTruthy();
  expect(screen.getByText(/^5° → 0°/)).toBeTruthy();
});

it('replays each import of an identical scenario with its own events', async () => {
  await renderApp();
  const early = await recordingFile([kickAt(500, 100)]);
  const tampered = JSON.parse(await recordingFile([kickAt(2000, -80)]));
  tampered.samples[2500].output.motorLeft += 1e-6;

  await importAndRun(early);
  expect((await replayStatus()).textContent).toBe('✓Replay matches recording');
  // Without its kick at tick 2000 the replay would already differ there.
  await importAndRun(JSON.stringify(tampered));
  await screen.findByText(/^Replay differs from recording: output\.motorLeft differs at tick 2500: /);
  await importAndRun(early);
  await screen.findByText('Replay matches recording');
});

it('shows where a tampered recording differs from its replay', async () => {
  await renderApp();
  const edited = JSON.parse(await recordingFile([kickAt(500, 100)]));
  edited.samples[2500].output.motorLeft += 1e-6;

  await importAndRun(JSON.stringify(edited));
  expect((await replayStatus()).textContent).toMatch(/^✗Replay differs from recording: output\.motorLeft differs at tick 2500: /);
  expect(screen.getByText('✗', { selector: '.recording .icon.critical' })).toBeTruthy();
});

it('shows an import error and keeps the current run and replay', async () => {
  await renderApp();
  const tilted = { ...rollRecovery, name: 'tilted recovery' };
  await importAndRun(await recordingFile([], tilted));
  await replayStatus();

  importFile('{"format":"dronelab.axis-run","version":3,"scenario":{"name":"x"}}');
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
  await importAndRun(await blobs[0]!.text());
  expect((await replayStatus()).textContent).toBe('✓Replay matches recording');
});

it('replays its own export of a run whose IMU changed mid-run', async () => {
  const blobs: Blob[] = [];
  vi.spyOn(URL, 'createObjectURL').mockImplementation((blob) => {
    blobs.push(blob as Blob);
    return 'blob:export';
  });
  vi.spyOn(URL, 'revokeObjectURL').mockImplementation(() => {});
  vi.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(() => {});
  render(<App />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  for (let i = 0; i < 3; i++) fireEvent.click(button('Step 2 ms'));
  fireEvent.click(button('MPU6050 noise'));
  const bias = screen.getByLabelText<HTMLInputElement>(/^Gyro bias x /);
  fireEvent.change(bias, { target: { value: '2' } });
  fireEvent.keyDown(bias, { key: 'Enter' });
  fireEvent.click(button('Run to end'));

  fireEvent.click(screen.getByRole('button', { name: 'Export run' }));
  const exported = await blobs[0]!.text();
  expect(JSON.parse(exported).events.map((e: AxisEventAt) => [e.tick, e.event.kind])).toEqual([
    [3, 'imu'],
    [3, 'imu'],
  ]);
  await importAndRun(exported);
  expect((await replayStatus()).textContent).toBe('✓Replay matches recording');
  expect(bias.value).toBe('2');
});

it("offers the recording's IMU as the scenario one during a replay, and says Reset replays it", async () => {
  await renderApp();
  const noisy = { ...rollRecovery, name: 'noisy recovery', imu: { seed: 3, params: mpu6050ImuParams } };
  importFile(await recordingFile([], noisy));
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  const sigma = screen.getByLabelText<HTMLInputElement>(/^Gyro noise σ /);
  const bias = screen.getByLabelText<HTMLInputElement>(/^Gyro bias x /);
  fireEvent.change(bias, { target: { value: '2' } });
  fireEvent.keyDown(bias, { key: 'Enter' });
  fireEvent.click(button('Scenario IMU'));
  expect([sigma.value, bias.value]).toEqual(['0.0790569', '0']);

  fireEvent.click(button('Run to end'));
  expect(screen.getByText('The run has ended; Reset replays the recorded IMU too.')).toBeTruthy();
});

it('replays the recording again from Reset', async () => {
  await renderApp();
  await importAndRun(await recordingFile([kickAt(1000, 150)]));
  await screen.findByText('Replay matches recording');

  fireEvent.click(button('Reset'));
  expect(screen.queryByText(/^Replay (matches|differs)/)).toBeNull();
  fireEvent.click(button('Run to end'));
  expect(screen.getByText('Replay matches recording')).toBeTruthy();
});

it('kicks the running loop at the next tick, and a plain Reset starts over without the kick', async () => {
  render(<App />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  fireEvent.click(button('Kick'));
  fireEvent.click(button('Step 2 ms'));
  fireEvent.click(button('Step 2 ms'));
  // 100 deg/s for 2 ms, with the motors still off until the estimator aligns.
  expect(actualRoll()).toBe('+20.20°');

  fireEvent.click(button('Reset'));
  fireEvent.click(button('Step 2 ms'));
  fireEvent.click(button('Step 2 ms'));
  expect(actualRoll()).toBe('+20.00°');
});

it('plays an import at once and keeps one live region from the placeholder to the verdict', async () => {
  await renderApp();
  importFile(await recordingFile([kickAt(1000, 150)]));
  await waitFor(() => expect(button('Pause')).toBeTruthy());
  const region = screen.getByRole('status');
  expect(region.textContent).toBe('Replaying the recording…');

  fireEvent.click(button('Run to end'));
  expect(screen.getByRole('status')).toBe(region);
  expect(region.textContent).toBe('✓Replay matches recording');
});

it('says Reset replays the recording, and goes back to the built-in scenario on Close replay', async () => {
  await renderApp();
  const tilted = { ...rollRecovery, name: 'tilted recovery' };
  await importAndRun(await recordingFile([], tilted));
  await screen.findByText('Replay matches recording');
  expect(screen.getByText('The run has ended; Reset replays the recording.')).toBeTruthy();

  fireEvent.click(button('Close replay'));
  expect(screen.getByRole('heading', { name: 'Roll recovery' })).toBeTruthy();
  expect(screen.queryByRole('status')).toBeNull();
  expect(screen.queryByRole('button', { name: 'Close replay' })).toBeNull();
});
