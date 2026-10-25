// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createAxisFlightCore } from '@dronelab/flight-wasm';
import {
  createAxisRecording,
  createAxisSim,
  rollRecovery,
  type AxisEventAt,
  type AxisScenario,
} from '@dronelab/scenarios';
import { idealImuParams, mpu6050ImuParams, STANDARD_GRAVITY_MS2 } from '@dronelab/sim-sensors';
import { cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { App } from '../src/App';
import { fakeFrames } from './frames';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const DEG = Math.PI / 180;

let frames: ReturnType<typeof fakeFrames>;

beforeEach(() => {
  frames = fakeFrames();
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
  const sim = createAxisSim(scenario, await createAxisFlightCore(wasm), schedule);
  while (!sim.done) sim.step();
  return JSON.stringify(createAxisRecording(scenario, sim));
}

// The run as M1 wrote it, before the estimator: none of its params or output, and a kick that could
// also step the roll.
function asVersion2(file: string) {
  const recording = JSON.parse(file);
  recording.version = 2;
  delete recording.scenario.flight.attitude;
  for (const { event } of recording.events) {
    if (event.kind === 'params') delete event.flight.attitude;
    if (event.kind === 'disturb') event.deltaRollRad = 0;
  }
  for (const { output } of recording.samples) {
    delete output.attitude;
    delete output.gyroBiasRadS;
  }
  return recording;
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

it('replays its own export of a run whose accelerometer bias changed mid-run, estimate and all', async () => {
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
  const accelBias = screen.getByLabelText<HTMLInputElement>(/^Accel bias y /);
  fireEvent.change(accelBias, { target: { value: '20' } });
  fireEvent.keyDown(accelBias, { key: 'Enter' });
  fireEvent.click(button('Run to end'));
  const attitudeRows = () =>
    [...(screen.getByText('Attitude table (every 0.1 s)').closest('details')?.querySelectorAll('tbody tr') ?? [])].map((tr) =>
      [...tr.querySelectorAll('td')].map((td) => td.textContent),
    );
  const recorded = attitudeRows();
  // The accelerometer reads level asin(20 mg / 1 g) off true level, and the loop holds the estimate there.
  expect(Number(recorded.at(-1)?.[4])).toBeCloseTo(-Math.asin(0.02) / DEG, 2);

  fireEvent.click(screen.getByRole('button', { name: 'Export run' }));
  const exported = await blobs[0]!.text();
  const params = { ...idealImuParams, accelBiasMS2: { x: 0, y: 20 * (1e-3 * STANDARD_GRAVITY_MS2), z: 0 } };
  expect(JSON.parse(exported).events).toEqual([{ tick: 3, event: { kind: 'imu', params } }]);
  await importAndRun(exported);
  expect((await replayStatus()).textContent).toBe('✓Replay matches recording');
  expect(accelBias.value).toBe('20');
  expect(attitudeRows()).toEqual(recorded);
});

it("charts the true gyro bias from a replayed recording's own IMU", async () => {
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
  await renderApp();
  const biased = { ...rollRecovery, name: 'biased recovery', imu: { seed: 0, params: { ...idealImuParams, gyroBiasRadS: { x: 1.5 * DEG, y: 0, z: 0 } } } };
  await importAndRun(await recordingFile([], biased));
  await replayStatus();
  const rows = screen.getByText('Attitude table (every 0.1 s)').closest('details')?.querySelectorAll('tbody tr') ?? [];
  expect([rows[0], rows[rows.length - 1]].map((tr) => tr?.children[5]?.textContent)).toEqual(['+1.500', '+1.500']);
  fireEvent.keyDown(screen.getByRole('img', { name: /^Gyro x bias estimate and the true bias over 10 s, / }), { key: 'End' });
  expect(screen.getByText('True gyro bias x', { selector: '.tooltip-row' }).querySelector('strong')?.textContent).toBe('+1.500°/s');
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
  expect(screen.getByRole('status').textContent).toBe('');
  expect(screen.queryByRole('button', { name: 'Close replay' })).toBeNull();
});

it('shows a version 2 file as recorded, with the timeline off and why it cannot be replayed', async () => {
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
  await renderApp();
  // Drafts, not yet applied: a remounted panel would lose them.
  const gains = (group: string) => within(screen.getByRole('group', { name: group }));
  const drafts = () => [
    screen.getByLabelText<HTMLInputElement>('Roll rate kick (°/s)'),
    gains('Roll PID gains').getByLabelText<HTMLInputElement>(/^kp /),
    gains('Estimator gains').getByLabelText<HTMLInputElement>(/^ki /),
    screen.getByLabelText<HTMLInputElement>(/^Gyro noise σ /),
  ];
  for (const [field, value] of drafts().map((field, i) => [field, ['500', '-1', '-3', '-2'][i]] as const)) {
    fireEvent.change(field, { target: { value } });
  }
  // Unlike the live scenario in every number the page shows, at 250 Hz.
  const recorded: AxisScenario = {
    ...rollRecovery,
    name: 'old recovery',
    durationS: 8,
    controlDtS: 0.004,
    initial: { rollRad: 15 * DEG, rollRateRadS: 0 },
    criteria: { settledFromS: 4, maxSettledErrorRad: 2 * DEG },
  };
  const retune: AxisEventAt = {
    tick: 1500,
    event: { kind: 'params', flight: { ...rollRecovery.flight, roll: { ...rollRecovery.flight.roll, kd: 0.04 } } },
  };
  const old = asVersion2(await recordingFile([kickAt(250, 150), retune], recorded));
  // Off target at 4.2 s, which only the recorded criteria judge, and with values at the end that no
  // sim run gives.
  old.samples[1050].rollRad = 3 * DEG;
  const last = old.samples.at(-1);
  last.rollRad = 12.34 * DEG;
  last.output.rollPid.p = 0.777;
  last.imu.gyroRadS.x = 56.78 * DEG;

  importFile(JSON.stringify(old));
  expect(
    await screen.findByText(
      'Showing the recorded run: version 2 was recorded by a controller that read the true roll, so it cannot be replayed on this core.',
    ),
  ).toBeTruthy();
  expect(screen.queryByText(/^Replay/)).toBeNull();
  expect(screen.getByRole('heading', { name: 'Old recovery' })).toBeTruthy();
  expect(screen.getByText(/^15° → 0°/).textContent).toBe('15° → 0°, pass when |roll − target| < 2° for t ∈ [4, 8] s');
  expect(screen.getByText('Fail: settled |roll - target| violated at t=4.200 s')).toBeTruthy();
  expect(screen.getByText(/^t = /, { selector: '.timeline-time' }).textContent).toBe('t = 8.000 s / 8 s');
  for (const name of ['Play', 'Step 4 ms', 'Reset', 'Run to end']) expect(button(name).disabled, name).toBe(true);
  const tools = () =>
    ['Kick', 'Roll PID gains', 'Estimator gains', 'IMU'].map((name) => screen.queryByRole(name === 'Kick' ? 'button' : 'group', { name }));
  expect(tools()).toEqual([null, null, null, null]);

  const atEnd = (chart: RegExp, value: string) => {
    fireEvent.keyDown(screen.getByRole('img', { name: chart }), { key: 'End' });
    expect(screen.getByText(value, { selector: '.tooltip strong' })).toBeTruthy();
  };
  atEnd(/^Roll and target angle over 8 s\./, '12.34°');
  expect(screen.getByText('pass band ±2° from 4 s')).toBeTruthy();
  atEnd(/^P, I and D terms .* over 8 s, .*, with 1 gain change marked\./, '+0.777');
  atEnd(/^Gyro x and the true roll rate over 8 s, /, '+56.78°/s');

  // Every 0.1 s, so 81 rows over the 8 s at 250 Hz.
  const lastRow = (summary: string, rows = 81) => {
    const all = screen.getByText(summary, { selector: 'summary' }).closest('details')?.querySelectorAll('tbody tr') ?? [];
    expect(all).toHaveLength(rows);
    return [...(all[all.length - 1]?.querySelectorAll('td') ?? [])].map((td) => td.textContent);
  };
  expect(lastRow('Table (every 0.1 s)').slice(0, 2)).toEqual(['8.0', '12.34°']);
  expect(lastRow('P, I, D table (every 0.1 s)').slice(0, 2)).toEqual(['8.0', '+0.777']);
  expect(lastRow('IMU table (every 0.1 s)').slice(0, 2)).toEqual(['8.0', '+56.78']);
  // Recorded before the estimator, so it has none to draw or list.
  expect(screen.getByText('This run was recorded before the core estimated its attitude, so it has no estimate to show.')).toBeTruthy();
  expect(screen.queryByRole('img', { name: /^True roll, its estimate/ })).toBeNull();
  expect(screen.queryByText('Attitude table (every 0.1 s)')).toBeNull();

  fireEvent.click(button('Close recording'));
  expect(screen.getByRole('heading', { name: 'Roll recovery' })).toBeTruthy();
  expect(screen.getByText('Pass')).toBeTruthy();
  expect(button('Reset').disabled).toBe(false);
  expect(tools().every(Boolean)).toBe(true);
  expect(drafts().map((field) => field.value)).toEqual(['500', '-1', '-3', '-2']);
  expect(screen.getByRole('img', { name: /^True roll, its estimate .* over 10 s, / })).toBeTruthy();
  expect(lastRow('Attitude table (every 0.1 s)', 101)[0]).toBe('10.0');
});

it('holds the live run while a version 2 file is viewed, and goes on as it was once it is closed', async () => {
  render(<App />);
  await screen.findByRole('button', { name: 'Pause' });
  frames.frame(0);
  frames.frame(50);
  const time = () => screen.getByText(/^t = /, { selector: '.timeline-time' }).textContent;
  expect(time()).toBe('t = 0.050 s / 10 s');
  const file = JSON.stringify(asVersion2(await recordingFile([])));
  const view = async () => {
    importFile(file);
    await screen.findByText(/^Showing the recorded run/);
    expect(time()).toBe('t = 10.000 s / 10 s');
    // The import lands outside act, so the effect that cancels the pending frame may run later.
    await waitFor(() => expect(frames.pending).toBe(0));
    fireEvent.click(button('Close recording'));
  };

  await view();
  expect(time()).toBe('t = 0.050 s / 10 s');
  frames.frame(0);
  frames.frame(50);
  expect(time()).toBe('t = 0.100 s / 10 s');

  fireEvent.click(button('Pause'));
  await view();
  expect(button('Play')).toBeTruthy();
  expect(frames.pending).toBe(0);
});

it('views a version 2 file over a replay, and goes back to the replay as it was once it is closed', async () => {
  await renderApp();
  importFile(await recordingFile([], { ...rollRecovery, name: 'tilted recovery' }));
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  for (let i = 0; i < 25; i++) fireEvent.click(button('Step 2 ms'));
  const time = () => screen.getByText(/^t = /, { selector: '.timeline-time' }).textContent;
  expect(time()).toBe('t = 0.050 s / 10 s');

  importFile(JSON.stringify(asVersion2(await recordingFile([]))));
  await screen.findByText(/^Showing the recorded run/);
  expect(screen.getByRole('heading', { name: 'Roll recovery' })).toBeTruthy();
  fireEvent.click(button('Close recording'));

  expect(screen.getByRole('heading', { name: 'Tilted recovery' })).toBeTruthy();
  expect(time()).toBe('t = 0.050 s / 10 s');
  expect(screen.getByRole('status').textContent).toBe('Replaying the recording…');
  fireEvent.click(button('Run to end'));
  expect(screen.getByRole('status').textContent).toBe('✓Replay matches recording');
  expect(button('Close replay')).toBeTruthy();

  // A replayable import ends the viewing as well as the replay before it.
  importFile(JSON.stringify(asVersion2(await recordingFile([]))));
  await screen.findByText(/^Showing the recorded run/);
  await importAndRun(await recordingFile([kickAt(1000, 150)]));
  expect(screen.getByRole('status').textContent).toBe('✓Replay matches recording');
  expect(screen.getByRole('heading', { name: 'Roll recovery' })).toBeTruthy();
  expect(button('Close replay')).toBeTruthy();
});
