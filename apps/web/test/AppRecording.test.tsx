// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore } from '@dronelab/flight-wasm';
import {
  createQuadRecording,
  createQuadSim,
  quadRollRecovery,
  type AxisEventAt,
  type AxisScenario,
  type QuadEventAt,
  type QuadScenario,
} from '@dronelab/scenarios';
import { mpu6050ImuParams } from '@dronelab/sim-sensors';
import { cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { App } from '../src/App';
import { axisRecording, rollRecovery } from './axis-runs';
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

// Wide enough to draw the charts, so that their readouts show what they plot.
function drawCharts() {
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
}

// Both well after the release at tick 349, so they push.
const kickAt = (tick: number, degS: number): QuadEventAt => ({
  tick,
  event: { kind: 'kick', deltaBodyRateRadS: { x: degS * DEG, y: -degS * DEG, z: 0 } },
});
const pitchAt = (tick: number, deg: number): QuadEventAt => ({
  tick,
  event: { kind: 'setpoint', target: { ...quadRollRecovery.target, pitchRad: deg * DEG } },
});

// A quad run of `scenario` given `schedule`, as the JSON file an export writes.
async function quadFile(schedule: QuadEventAt[], scenario: QuadScenario = quadRollRecovery): Promise<string> {
  const sim = createQuadSim(scenario, await createFlightCore(wasm), schedule);
  while (!sim.done) sim.step();
  return JSON.stringify(createQuadRecording(scenario, sim));
}

// A single-axis run as the page recorded it before the quad: version 3, loose as JSON.parse gives it
// so that a test can break it.
const axisFile = (schedule: AxisEventAt[], scenario?: AxisScenario): ReturnType<typeof JSON.parse> => axisRecording(schedule, scenario);

// The run as M1 wrote it, before the estimator: none of its params or output, and a kick that could
// also step the roll.
function asVersion2(recording: ReturnType<typeof JSON.parse>) {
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

const axisKickAt = (tick: number, degS: number): AxisEventAt => ({ tick, event: { kind: 'disturb', deltaRollRateRadS: degS * DEG } });

const button = (name: string) => screen.getByRole<HTMLButtonElement>('button', { name });
const time = () => screen.getByText(/^t = /, { selector: '.timeline-time' }).textContent;
const tableRows = (summary: string) =>
  [...(screen.getByText(summary, { selector: 'summary' }).closest('details')?.querySelectorAll('tbody tr') ?? [])].map((tr) =>
    [...tr.querySelectorAll('td')].map((td) => td.textContent),
  );
const inGroup = (group: string, label: string) =>
  within(screen.getByRole('group', { name: group })).getByLabelText<HTMLInputElement>(new RegExp(`^${label}( |$)`));
const enter = (input: HTMLInputElement, text: string) => {
  fireEvent.change(input, { target: { value: text } });
  fireEvent.keyDown(input, { key: 'Enter' });
};

async function renderApp() {
  render(<App scenario={quadRollRecovery} />);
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

it('switches to the recorded scenario and replays its events', async () => {
  await renderApp();
  const tilted: QuadScenario = {
    ...quadRollRecovery,
    name: 'tilted recovery',
    initial: { ...quadRollRecovery.initial, attitude: { w: Math.cos(2.5 * DEG), x: Math.sin(2.5 * DEG), y: 0, z: 0 } },
  };

  await importAndRun(await quadFile([kickAt(1000, 150), pitchAt(1500, 5)], tilted));

  expect((await replayStatus()).textContent).toBe('✓Replay matches recording');
  expect(screen.getByRole('heading', { name: 'Tilted recovery' })).toBeTruthy();
  expect(screen.getByText(/^roll 5°, pitch 0° → /)).toBeTruthy();
});

it('replays each import of an identical scenario with its own events', async () => {
  await renderApp();
  const early = await quadFile([kickAt(500, 100)]);
  const tampered = JSON.parse(await quadFile([kickAt(2000, -80)]));
  tampered.samples[2500].output.motorFrontLeft += 1e-6;

  await importAndRun(early);
  expect((await replayStatus()).textContent).toBe('✓Replay matches recording');
  // Without its kick at tick 2000 the replay would already differ there.
  await importAndRun(JSON.stringify(tampered));
  await screen.findByText(/^Replay differs from recording: output\.motorFrontLeft differs at tick 2500: /);
  await importAndRun(early);
  await screen.findByText('Replay matches recording');
});

it('shows where a tampered recording differs from its replay', async () => {
  await renderApp();
  const edited = JSON.parse(await quadFile([kickAt(500, 100)]));
  edited.samples[2500].attitude.x += 1e-9;

  await importAndRun(JSON.stringify(edited));
  expect((await replayStatus()).textContent).toMatch(/^✗Replay differs from recording: attitude\.x differs at tick 2500: /);
  expect(screen.getByText('✗', { selector: '.recording .icon.critical' })).toBeTruthy();
});

it('shows an import error and keeps the current run and replay', async () => {
  await renderApp();
  await importAndRun(await quadFile([], { ...quadRollRecovery, name: 'tilted recovery' }));
  await replayStatus();

  importFile('{"format":"dronelab.quad-run","version":1,"scenario":{"name":"x"}}');
  expect((await screen.findByRole('alert')).textContent).toBe('✗Import failed: scenario.initial must be an object, got nothing');
  expect(screen.getByRole('heading', { name: 'Tilted recovery' })).toBeTruthy();
  expect(screen.getByText('Pass')).toBeTruthy();
  expect(screen.getByText('Replay matches recording')).toBeTruthy();
});

it('replays its own export', async () => {
  const blobs = captureExports();
  await renderApp();

  fireEvent.click(button('Export run'));
  await importAndRun(await blobs[0]!.text());
  expect((await replayStatus()).textContent).toBe('✓Replay matches recording');
});

it('replays its own export of a run whose setpoint changed and that was kicked mid-run', async () => {
  const blobs = captureExports();
  render(<App scenario={quadRollRecovery} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  while (button('Kick').disabled) fireEvent.click(button('Step 2 ms'));
  const released = Math.round(Number(time()?.slice(4, 9)) / quadRollRecovery.controlDtS);
  for (let i = 0; i < 100; i++) fireEvent.click(button('Step 2 ms'));
  enter(inGroup('Setpoint', 'Roll'), '-15');
  enter(inGroup('Setpoint', 'Yaw rate'), '45');
  for (let i = 0; i < 50; i++) fireEvent.click(button('Step 2 ms'));
  const kick = screen.getByRole('form', { name: 'Kick (°/s)' });
  fireEvent.change(within(kick).getByLabelText('Pitch'), { target: { value: '-200' } });
  fireEvent.click(button('Kick'));
  fireEvent.click(button('Run to end'));
  const recorded = tableRows('Roll table (every 0.1 s)');

  fireEvent.click(button('Export run'));
  const exported = await blobs[0]!.text();
  expect(JSON.parse(exported).events).toEqual([
    { tick: released + 100, event: { kind: 'setpoint', target: { ...quadRollRecovery.target, rollRad: -15 * DEG } } },
    { tick: released + 100, event: { kind: 'setpoint', target: { ...quadRollRecovery.target, rollRad: -15 * DEG, yawRateRadS: 45 * DEG } } },
    { tick: released + 150, event: { kind: 'kick', deltaBodyRateRadS: { x: 100 * DEG, y: -200 * DEG, z: 0 } } },
  ]);
  await importAndRun(exported);
  expect((await replayStatus()).textContent).toBe('✓Replay matches recording');
  expect(tableRows('Roll table (every 0.1 s)')).toEqual(recorded);
});

it('replays its own export of a run whose IMU and gains changed mid-run', async () => {
  const blobs = captureExports();
  render(<App scenario={quadRollRecovery} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  for (let i = 0; i < 3; i++) fireEvent.click(button('Step 2 ms'));
  fireEvent.click(button('MPU6050 noise'));
  enter(inGroup('Gyro bias', 'y'), '2');
  enter(inGroup('Yaw rate PID gains', 'kp'), '0.2');
  fireEvent.click(button('Run to end'));

  fireEvent.click(button('Export run'));
  const exported = await blobs[0]!.text();
  expect(JSON.parse(exported).events.map((e: QuadEventAt) => [e.tick, e.event.kind])).toEqual([
    [3, 'imu'],
    [3, 'imu'],
    [3, 'params'],
  ]);
  await importAndRun(exported);
  expect((await replayStatus()).textContent).toBe('✓Replay matches recording');
  expect(inGroup('Gyro bias', 'y').value).toBe('2');
  expect(inGroup('Yaw rate PID gains', 'kp').value).toBe('0.2');
});

it("offers the recording's IMU and setpoint as the scenario ones during a replay, and says Reset replays them", async () => {
  await renderApp();
  const noisy: QuadScenario = {
    ...quadRollRecovery,
    name: 'noisy recovery',
    target: { ...quadRollRecovery.target, pitchRad: 3 * DEG },
    imu: { seed: 3, params: mpu6050ImuParams },
  };
  importFile(await quadFile([], noisy));
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  const sigma = inGroup('IMU noise', 'Gyro σ');
  enter(inGroup('Gyro bias', 'x'), '2');
  fireEvent.click(button('Scenario IMU'));
  expect([sigma.value, inGroup('Gyro bias', 'x').value]).toEqual(['0.0790569', '0']);
  enter(inGroup('Setpoint', 'Pitch'), '0');
  fireEvent.click(button('Scenario setpoint'));
  expect(inGroup('Setpoint', 'Pitch').value).toBe('3');

  fireEvent.click(button('Run to end'));
  expect(screen.getByText('The run has ended; Reset replays the recorded IMU too.')).toBeTruthy();
  expect(screen.getByText('The run has ended; Reset replays the recorded setpoints.')).toBeTruthy();
  expect(screen.getByText('The run has ended; Reset replays the recording, and a replay or re-run compared as B flies these gains from its start.')).toBeTruthy();
});

it('replays the recording again from Reset', async () => {
  await renderApp();
  await importAndRun(await quadFile([kickAt(1000, 150)]));
  await screen.findByText('Replay matches recording');

  fireEvent.click(button('Reset'));
  expect(screen.queryByText(/^Replay (matches|differs)/)).toBeNull();
  fireEvent.click(button('Run to end'));
  expect(screen.getByText('Replay matches recording')).toBeTruthy();
});

it('kicks the running loop at the next tick, and a plain Reset starts over without the kick', async () => {
  render(<App scenario={quadRollRecovery} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));
  const unkicked = tableRows('Roll table (every 0.1 s)');

  fireEvent.click(button('Reset'));
  while (button('Kick').disabled) fireEvent.click(button('Step 2 ms'));
  fireEvent.click(button('Kick'));
  fireEvent.click(button('Run to end'));
  expect(tableRows('Roll table (every 0.1 s)')).not.toEqual(unkicked);

  fireEvent.click(button('Reset'));
  fireEvent.click(button('Run to end'));
  expect(tableRows('Roll table (every 0.1 s)')).toEqual(unkicked);
});

it('plays an import at once and keeps one live region from the placeholder to the verdict', async () => {
  await renderApp();
  importFile(await quadFile([kickAt(1000, 150)]));
  await waitFor(() => expect(button('Pause')).toBeTruthy());
  const region = screen.getByRole('status');
  expect(region.textContent).toBe('Replaying the recording…');

  fireEvent.click(button('Run to end'));
  expect(screen.getByRole('status')).toBe(region);
  expect(region.textContent).toBe('✓Replay matches recording');
});

it('says Reset replays the recording, and goes back to the built-in scenario on Close replay', async () => {
  await renderApp();
  await importAndRun(await quadFile([], { ...quadRollRecovery, name: 'tilted recovery' }));
  await screen.findByText('Replay matches recording');
  expect(screen.getByText('The run has ended; Reset replays the recording, and a replay or re-run compared as B flies these gains from its start.')).toBeTruthy();

  fireEvent.click(button('Close replay'));
  expect(screen.getByRole('heading', { name: 'Roll recovery' })).toBeTruthy();
  expect(screen.getByRole('status').textContent).toBe('');
  expect(screen.queryByRole('button', { name: 'Close replay' })).toBeNull();
});

// Unlike the live scenario in every number the page shows, at 250 Hz.
const recordedAxis: AxisScenario = {
  ...rollRecovery,
  name: 'old recovery',
  durationS: 8,
  controlDtS: 0.004,
  initial: { rollRad: 15 * DEG, rollRateRadS: 0 },
  criteria: { settledFromS: 4, maxSettledErrorRad: 2 * DEG },
};
const axisRetune: AxisEventAt = {
  tick: 1500,
  event: { kind: 'params', flight: { ...rollRecovery.flight, roll: { ...rollRecovery.flight.roll, kd: 0.04 } } },
};

// What the live page offers, by role and the start of its name, so that a viewed file can be shown
// to hide it all.
const QUAD_TOOLS: [string, RegExp][] = [
  ['form', /^Kick \(°\/s\)$/],
  ['group', /^Setpoint$/],
  ['group', /^Angle loop$/],
  ['group', /^Roll rate PID gains$/],
  ['group', /^Estimator gains$/],
  ['group', /^IMU noise$/],
  ['tablist', /^Views$/],
  ['tablist', /^Charts$/],
  ['img', /^True roll, its target and its estimate over 10 s, /],
];
const quadTools = () => QUAD_TOOLS.map(([role, name]) => screen.queryByRole(role, { name }));

const atEnd = (chart: RegExp, value: string) => {
  fireEvent.keyDown(screen.getByRole('img', { name: chart }), { key: 'End' });
  expect(screen.getByText(value, { selector: '.tooltip strong' })).toBeTruthy();
};

// Every 0.1 s, so 81 rows over the 8 s at 250 Hz.
const lastRow = (summary: string, rows = 81) => {
  const all = tableRows(summary);
  expect(all).toHaveLength(rows);
  return all.at(-1) ?? [];
};

it.each([2, 3])('shows a version %s single-axis file as recorded, in its own charts, with the timeline off and the quad hidden', async (version) => {
  drawCharts();
  await renderApp();
  // Drafts, not yet applied: a remounted panel would lose them.
  const drafts = () => [
    within(screen.getByRole('form', { name: 'Kick (°/s)' })).getByLabelText<HTMLInputElement>('Yaw'),
    inGroup('Setpoint', 'Pitch'),
    inGroup('Roll rate PID gains', 'kp'),
    inGroup('Estimator gains', 'ki'),
    inGroup('IMU noise', 'Gyro σ'),
  ];
  for (const [field, value] of drafts().map((field, i) => [field, ['500', 'x', '-1', '-3', '-2'][i]] as const)) {
    fireEvent.change(field, { target: { value } });
  }
  const v3 = await axisFile([axisKickAt(250, 150), axisRetune], recordedAxis);
  const old = version === 2 ? asVersion2(v3) : v3;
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
      `Showing the recorded run: a single-axis run (version ${version}) from the pivot this page no longer simulates, so it cannot be replayed.`,
    ),
  ).toBeTruthy();
  expect(screen.queryByText(/^Replay/)).toBeNull();
  expect(screen.getByRole('heading', { name: 'Old recovery' })).toBeTruthy();
  expect(screen.getByText(/^15° → 0°/).textContent).toBe('15° → 0°, pass when |roll − target| < 2° for t ∈ [4, 8] s');
  expect(within(screen.getByText('Fail').closest('details')!).getByRole('listitem').textContent).toBe('settled |roll - target| violated at t=4.200 s');
  expect(time()).toBe('t = 8.000 s / 8 s');
  for (const name of ['Play', 'Step 4 ms', 'Reset', 'Run to end']) expect(button(name).disabled, name).toBe(true);
  expect(screen.getByRole<HTMLSelectElement>('combobox', { name: 'Scenario' }).disabled).toBe(true);
  expect(quadTools()).toEqual(QUAD_TOOLS.map(() => null));
  expect(button('Export run').disabled).toBe(true);

  atEnd(/^Roll and target angle over 8 s\./, '12.34°');
  expect(screen.getByText('pass band ±2° from 4 s')).toBeTruthy();
  atEnd(/^P, I and D terms .* over 8 s, .*, with 1 gain change marked\./, '+0.777');
  atEnd(/^Gyro x and the true roll rate over 8 s, /, '+56.78°/s');
  expect(lastRow('Table (every 0.1 s)').slice(0, 2)).toEqual(['8.0', '12.34°']);
  expect(lastRow('P, I, D table (every 0.1 s)').slice(0, 2)).toEqual(['8.0', '+0.777']);
  expect(lastRow('IMU table (every 0.1 s)').slice(0, 2)).toEqual(['8.0', '+56.78']);
  if (version === 2) {
    // Recorded before the estimator, so it has none to draw or list.
    expect(screen.getByText('This run was recorded before the core estimated its attitude, so it has no estimate to show.')).toBeTruthy();
    expect(screen.queryByRole('img', { name: /^True roll, its estimate and the accelerometer tilt/ })).toBeNull();
    expect(screen.queryByText('Attitude table (every 0.1 s)')).toBeNull();
  } else {
    expect(screen.getByRole('img', { name: /^True roll, its estimate and the accelerometer tilt over 8 s, / })).toBeTruthy();
    // After the accelerometer tilt, the true roll.
    expect(lastRow('Attitude table (every 0.1 s)')[2]).toBe('+12.34');
  }

  fireEvent.click(button('Close recording'));
  expect(screen.getByRole('heading', { name: 'Roll recovery' })).toBeTruthy();
  expect(screen.getByText('Pass')).toBeTruthy();
  expect(button('Reset').disabled).toBe(false);
  expect(screen.getByRole<HTMLSelectElement>('combobox', { name: 'Scenario' }).disabled).toBe(false);
  expect(quadTools().every(Boolean)).toBe(true);
  expect(drafts().map((field) => field.value)).toEqual(['500', 'x', '-1', '-3', '-2']);
  expect(screen.queryByText('Table (every 0.1 s)', { selector: 'summary' })).toBeNull();
  expect(lastRow('Roll table (every 0.1 s)', 101)[0]).toBe('10.0');
});

it('refuses a version 3 single-axis file missing a sample, which nothing would replay to catch', async () => {
  await renderApp();
  const cut = await axisFile([]);
  cut.samples.splice(1234, 1);

  importFile(JSON.stringify(cut));
  expect((await screen.findByRole('alert')).textContent).toBe('✗Import failed: samples must hold one sample per controller tick, 5001, got 5000');
  expect(screen.getByRole('heading', { name: 'Roll recovery' })).toBeTruthy();
  expect(screen.queryByRole('button', { name: 'Close recording' })).toBeNull();
});

it('refuses a version 3 single-axis file with a sample away from its tick', async () => {
  await renderApp();
  const moved = await axisFile([]);
  moved.samples[1234].tS += 1e-6;

  importFile(JSON.stringify(moved));
  expect((await screen.findByRole('alert')).textContent).toMatch(/^✗Import failed: samples\[1234\]\.tS must be 2\.468, got 2\.46800/);
});

it('holds the live run while a single-axis file is viewed, and goes on as it was once it is closed', async () => {
  render(<App scenario={quadRollRecovery} />);
  await screen.findByRole('button', { name: 'Pause' });
  frames.frame(0);
  frames.frame(50);
  expect(time()).toBe('t = 0.050 s / 10 s');
  const file = JSON.stringify(await axisFile([]));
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

it('views a single-axis file over a replay, and goes back to the replay as it was once it is closed', async () => {
  await renderApp();
  importFile(await quadFile([], { ...quadRollRecovery, name: 'tilted recovery' }));
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  for (let i = 0; i < 25; i++) fireEvent.click(button('Step 2 ms'));
  expect(time()).toBe('t = 0.050 s / 10 s');

  importFile(JSON.stringify(asVersion2(await axisFile([]))));
  await screen.findByText(/^Showing the recorded run/);
  expect(screen.getByRole('heading', { name: 'Roll recovery' })).toBeTruthy();
  fireEvent.click(button('Close recording'));

  expect(screen.getByRole('heading', { name: 'Tilted recovery' })).toBeTruthy();
  expect(time()).toBe('t = 0.050 s / 10 s');
  expect(screen.getByRole('status').textContent).toBe('Replaying the recording…');
  fireEvent.click(button('Run to end'));
  expect(screen.getByRole('status').textContent).toBe('✓Replay matches recording');
  expect(button('Close replay')).toBeTruthy();

  // A quad import ends the viewing as well as the replay before it.
  importFile(JSON.stringify(await axisFile([])));
  await screen.findByText(/^Showing the recorded run/);
  await importAndRun(await quadFile([kickAt(1000, 150)]));
  expect(screen.getByRole('status').textContent).toBe('✓Replay matches recording');
  expect(screen.getByRole('heading', { name: 'Roll recovery' })).toBeTruthy();
  expect(button('Close replay')).toBeTruthy();
});
