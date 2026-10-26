// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { quadRollRecovery, type QuadScenario } from '@dronelab/scenarios';
import { idealImuParams } from '@dronelab/sim-sensors';
import { cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { App } from '../src/App';
import { formatSigned } from '../src/chart';
import { fakeFrames } from './frames';

let frames: ReturnType<typeof fakeFrames>;

const pid = { kp: 0, ki: 0, kd: 0, iLimit: 0, outLimit: 0 };
const uncontrolled: QuadScenario = {
  ...quadRollRecovery,
  flight: { ...quadRollRecovery.flight, rollRate: pid, pitchRate: pid },
};

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));

function serveWasm(status: number) {
  vi.stubGlobal(
    'fetch',
    vi.fn(async () => ({ ok: status === 200, status, arrayBuffer: async () => new Uint8Array(wasm).buffer })),
  );
}

beforeEach(() => {
  frames = fakeFrames();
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
const simTime = () => screen.getByText(/^t = /).textContent;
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
const kickButton = () => button('Kick');
const tab = (name: string) => fireEvent.click(screen.getByRole('tab', { name }));

it('says it is loading until the flight core is in, then shows the live run', async () => {
  serveWasm(200);
  render(<App scenario={quadRollRecovery} />);
  expect(screen.getByText('Loading flight core…')).toBeTruthy();

  expect(await screen.findByRole('button', { name: 'Pause' })).toBeTruthy();
  expect(screen.queryByText('Loading flight core…')).toBeNull();
});

it('runs the quad to the end and shows Pass, the scenario and a table row every 0.1 s', async () => {
  serveWasm(200);
  render(<App scenario={quadRollRecovery} />);

  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));
  expect(screen.getByText('Pass')).toBeTruthy();
  expect(screen.getByRole('heading', { name: 'Roll recovery' })).toBeTruthy();
  expect(screen.getByText(/^roll 20°/).textContent).toBe(
    'roll 20°, pitch 0° → roll 0°, pitch 0°, pass when the tilt error < 0.5° and the yaw rate error < 0.5°/s for t ∈ [2, 10] s. Held still until 0.2 s after the core aligns.',
  );
  const everyRow = (table: string) => {
    const rows = tableRows(`${table} table (every 0.1 s)`);
    expect(rows).toHaveLength(quadRollRecovery.durationS / 0.1 + 1);
    expect(rows[1]?.[0]).toBe('0.1');
  };
  for (const table of ['Roll', 'Pitch', 'Yaw rate', 'Tilt error']) everyRow(table);
  // Held at 20 degrees until the release, level by the end.
  expect(tableRows('Roll table (every 0.1 s)')[0]?.slice(0, 3)).toEqual(['0.0', '0.00', '+20.00']);
  expect(Math.abs(Number(tableRows('Tilt error table (every 0.1 s)').at(-1)?.[1]))).toBeLessThan(0.5);
  tab('Motors and altitude');
  everyRow('Motor');
});

it('retunes the running loop from the gains panel and keeps the retune through Reset', async () => {
  serveWasm(200);
  render(<App scenario={quadRollRecovery} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));
  const scenarioRun = tableRows('Roll table (every 0.1 s)');

  fireEvent.click(button('Reset'));
  const kp = inGroup('Roll rate PID gains', 'kp');
  enter(kp, '0.03');
  fireEvent.click(button('Run to end'));
  const retuned = tableRows('Roll table (every 0.1 s)');
  expect(retuned).not.toEqual(scenarioRun);
  expect(kp.disabled).toBe(false);

  fireEvent.click(button('Reset'));
  expect(kp.value).toBe('0.03');
  fireEvent.click(button('Run to end'));
  expect(tableRows('Roll table (every 0.1 s)')).toEqual(retuned);

  fireEvent.click(button('Reset'));
  fireEvent.click(button('Scenario gains'));
  fireEvent.click(button('Run to end'));
  expect(tableRows('Roll table (every 0.1 s)')).toEqual(scenarioRun);

  // Over, the run still takes gains, which fly nothing until Reset starts over with them.
  enter(kp, '0.03');
  expect(tableRows('Roll table (every 0.1 s)')).toEqual(scenarioRun);
  fireEvent.click(button('Reset'));
  expect(kp.value).toBe('0.03');
  fireEvent.click(button('Run to end'));
  expect(tableRows('Roll table (every 0.1 s)')).toEqual(retuned);
});

it('feeds a gyro z bias set mid-run to the controller, which turns at it, and keeps it through Reset, which seeds it', async () => {
  serveWasm(200);
  render(<App scenario={quadRollRecovery} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  while (kickButton().disabled) fireEvent.click(button('Step 2 ms'));
  const bias = inGroup('Gyro bias', 'z');
  enter(bias, '2');
  fireEvent.click(button('Run to end'));
  // Level, the estimator learns nothing on z, so the quad turns at minus the bias.
  const yawAtEnd = () => Number(tableRows('Yaw rate table (every 0.1 s)').at(-1)?.[2]);
  expect(yawAtEnd()).toBeCloseTo(-2, 1);

  fireEvent.click(button('Reset'));
  expect(bias.value).toBe('2');
  fireEvent.click(button('Run to end'));
  // From tick 0 the bias is in the still window the core aligns to, which seeds it.
  expect(Math.abs(yawAtEnd())).toBeLessThan(0.01);
  expect(button('Scenario IMU').disabled).toBe(true);
  fireEvent.click(button('Reset'));
  fireEvent.click(button('Scenario IMU'));
  expect(bias.value).toBe('0');
});

it('changes the setpoint mid-run from the setpoint panel, and Reset starts over from the scenario one', async () => {
  serveWasm(200);
  render(<App scenario={quadRollRecovery} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  for (let i = 0; i < 1000; i++) fireEvent.click(button('Step 2 ms'));
  enter(inGroup('Setpoint', 'Pitch'), '10');
  fireEvent.click(button('Run to end'));

  const pitch = tableRows('Pitch table (every 0.1 s)');
  expect([pitch[19]?.[1], pitch[20]?.[1]]).toEqual(['0.00', '+10.00']);
  // On its way there: the drag lag lets the tilt settle over tens of seconds.
  expect(Number(pitch.at(-1)?.[2])).toBeGreaterThan(5);

  fireEvent.click(button('Reset'));
  expect(inGroup('Setpoint', 'Pitch').value).toBe('0');
  fireEvent.click(button('Run to end'));
  expect(tableRows('Pitch table (every 0.1 s)').at(-1)?.[1]).toBe('0.00');
  // A thousand single steps, each rendering every table.
}, 20_000);

it('offers the kick only once the quad is released', async () => {
  serveWasm(200);
  render(<App scenario={quadRollRecovery} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  expect(kickButton().disabled).toBe(true);
  expect(screen.getByText(/^The quad is still held/)).toBeTruthy();

  fireEvent.click(button('Run to end'));
  fireEvent.click(button('Reset'));
  let ticks = 0;
  for (; kickButton().disabled; ticks++) fireEvent.click(button('Step 2 ms'));
  // The core aligns on the last tick of its 250-sample window, and the hand lets go 0.2 s later.
  expect(ticks).toBe(249 + 100);
});

it('shows Fail with the reasons for a scenario that does not settle', async () => {
  serveWasm(200);
  render(<App scenario={uncontrolled} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));

  const fail = (await screen.findByText('Fail', { selector: 'summary' })).closest('details')!;
  expect(fail.open).toBe(false);
  fireEvent.click(within(fail).getByText('Fail'));
  expect(fail.open).toBe(true);
  expect(within(fail).getAllByRole('listitem')[0]?.textContent).toMatch(/^settled tilt error violated at t=2\.000 s/);
  expect(screen.queryByText('Pass')).toBeNull();

  fireEvent.keyDown(fail, { key: 'Tab' });
  fireEvent.keyDown(fail, { key: 'ArrowDown' });
  expect(fail.open).toBe(true);
  fireEvent.keyDown(fail, { key: 'Escape' });
  expect(fail.open).toBe(false);
});

it('shows the error and no verdict when the WASM cannot be fetched', async () => {
  serveWasm(404);
  render(<App scenario={quadRollRecovery} />);

  expect(await screen.findByText('Error: flight_core.wasm: HTTP 404')).toBeTruthy();
  expect(screen.queryByText('Pass')).toBeNull();
});

it('shows why a scenario cannot run instead of crashing', async () => {
  serveWasm(200);
  render(<App scenario={{ ...quadRollRecovery, durationS: 10.0005 }} />);

  expect(await screen.findByText('Error: scenario.durationS / scenario.controlDtS must be a whole number, got 5000.25')).toBeTruthy();
  expect(screen.queryByText('Pass')).toBeNull();
});

it('starts playing on load and shows progress, not a verdict, until the run ends', async () => {
  serveWasm(200);
  render(<App scenario={uncontrolled} />);
  expect(await screen.findByRole('button', { name: 'Pause' })).toBeTruthy();
  expect(screen.getByRole<HTMLSelectElement>('combobox', { name: 'Speed' }).value).toBe('1');

  frames.frame(0);
  frames.frame(100);
  expect(simTime()).toBe('t = 0.100 s / 10 s');
  expect(screen.getByText('Running… 0 %')).toBeTruthy();
  expect(screen.queryByText(/^Fail/)).toBeNull();
  expect(tableRows('Roll table (every 0.1 s)')).toHaveLength(1);
});

it('plays to the end by itself, then shows the verdict with Play and Step disabled', async () => {
  serveWasm(200);
  render(<App scenario={quadRollRecovery} />);
  fireEvent.change(await screen.findByRole('combobox', { name: 'Speed' }), { target: { value: '10' } });

  frames.frame(0);
  for (let i = 0; i < 10; i++) frames.frame(100);
  expect(screen.getByText('Running… 99 %')).toBeTruthy();
  frames.frame(100);

  expect(screen.getByText('Pass')).toBeTruthy();
  expect(button('Play').disabled).toBe(true);
  expect(button('Step 2 ms').disabled).toBe(true);
  expect(simTime()).toBe('t = 10.000 s / 10 s');
  expect(frames.pending).toBe(0);
});

it('pauses, steps one tick and resets from the controls', async () => {
  serveWasm(200);
  render(<App scenario={quadRollRecovery} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  expect(screen.getByText('Paused at 0 %')).toBeTruthy();
  expect(frames.pending).toBe(0);

  fireEvent.click(button('Step 2 ms'));
  fireEvent.click(button('Step 2 ms'));
  expect(simTime()).toBe('t = 0.004 s / 10 s');

  fireEvent.click(button('Play'));
  frames.frame(0);
  frames.frame(10);
  expect(simTime()).toBe('t = 0.014 s / 10 s');

  fireEvent.click(button('Reset'));
  expect(simTime()).toBe('t = 0.000 s / 10 s');
  expect(screen.getByText('Paused at 0 %')).toBeTruthy();
  expect(button('Play').disabled).toBe(false);
});

it('starts over from Reset after the run ended', async () => {
  serveWasm(200);
  render(<App scenario={quadRollRecovery} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));
  fireEvent.click(button('Reset'));

  expect(screen.queryByText('Pass')).toBeNull();
  expect(button('Play').disabled).toBe(false);
  expect(button('Run to end').disabled).toBe(false);
});

it('places the 3D view at the time hovered on any chart, and back at the latest when the hover ends', async () => {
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
  serveWasm(200);
  render(<App scenario={quadRollRecovery} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));
  // Without WebGL there is no scene, but the readout still follows the charts.
  expect(await screen.findByText(/^The 3D view needs WebGL: /)).toBeTruthy();
  const readout = () => document.querySelector('.quad-view .view-readout')?.textContent;
  expect(readout()).toMatch(/^Latest: t = 10\.000 s · /);

  tab('Motors and altitude');
  const plot = screen.getByRole('img', { name: /^Altitude / });
  plot.getBoundingClientRect = () => ({ left: 0 }) as DOMRect;
  // The plot spans x = 48..584 for t = 0..10 s.
  fireEvent.pointerMove(plot, { clientX: 48 + 536 * 0.1 });
  const [, north, east, down] = tableRows('Position table (every 0.1 s)')[10] ?? [];
  expect(readout()).toBe(
    `Hovered: t = 1.000 s · north ${north} m, east ${east} m, altitude ${formatSigned(-Number(down), 2)} m, heading 0°`,
  );

  fireEvent.pointerLeave(plot);
  expect(readout()).toMatch(/^Latest: t = 10\.000 s · /);
});

const located: QuadScenario = { ...quadRollRecovery, origin: { latitudeRad: 0.9, longitudeRad: 0.3, altitudeM: 250 } };

it('says in the Map tab that a run without an origin has no location, loads no map, and offers the square mission', async () => {
  serveWasm(200);
  render(<App scenario={quadRollRecovery} />);
  await screen.findByRole('button', { name: 'Pause' });
  expect(screen.getByRole('tab', { name: '3D', selected: true })).toBeTruthy();
  tab('Map');
  const panel = screen.getByRole('tabpanel', { name: 'Map' });
  expect(within(panel).getByText('This run has no location, so there is no map: its scenario sets no origin.')).toBeTruthy();
  expect(screen.queryByText('Loading the map…')).toBeNull();

  fireEvent.click(within(panel).getByRole('button', { name: 'Square mission' }));
  expect(screen.getByRole('heading', { name: 'Square mission' })).toBeTruthy();
  expect(screen.getByRole<HTMLSelectElement>('combobox', { name: 'Scenario' }).selectedOptions[0]?.textContent).toBe('Square mission');
  expect(screen.queryByText(/has no location/)).toBeNull();
  expect(button('Pause')).toBeTruthy();
});

it('without WebGL says the map needs it, and the 3D view, the charts and the verdict still run', async () => {
  serveWasm(200);
  render(<App scenario={located} />);
  expect(await screen.findByText('The map needs WebGL: WebGL 2 is not available.')).toBeTruthy();
  fireEvent.click(button('Run to end'));
  expect(screen.getByText('Pass')).toBeTruthy();
  expect(screen.getByText(/^The 3D view needs WebGL: /)).toBeTruthy();
  tab('Attitude');
  expect(screen.getByText('Roll table (every 0.1 s)')).toBeTruthy();
  expect(screen.queryByText(/has no location/)).toBeNull();
});

it('places the map at the time hovered on any chart, and back at the latest when the hover ends', async () => {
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
  serveWasm(200);
  render(<App scenario={located} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));
  await screen.findByText(/^The map needs WebGL/);
  const readout = () => document.querySelector('.map-view .view-readout')?.textContent;
  expect(readout()).toMatch(/^Latest: t = 10\.000 s · 51\.56\d{4}° N, 17\.18\d{4}° E$/);

  const plot = screen.getByRole('img', { name: /^True altitude, the barometer/ });
  plot.getBoundingClientRect = () => ({ left: 0 }) as DOMRect;
  fireEvent.pointerMove(plot, { clientX: 48 + 536 * 0.1 });
  expect(readout()).toMatch(/^Hovered: t = 1\.000 s · /);

  fireEvent.pointerLeave(plot);
  expect(readout()).toMatch(/^Latest: t = 10\.000 s · /);
});

it('charts the bias estimate against the scenario’s true gyro bias', async () => {
  serveWasm(200);
  const biased = { ...idealImuParams, gyroBiasRadS: { x: 0.01, y: 0, z: 0 } };
  render(<App scenario={{ ...quadRollRecovery, imu: { seed: 0, params: biased } }} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));
  tab('IMU and estimator');
  const rows = tableRows('Gyro bias table (every 0.1 s)');
  expect(rows[0]?.slice(1, 3)).toEqual(['–', `+${((0.01 * 180) / Math.PI).toFixed(3)}`]);
  // The core seeds its estimate from the still window it aligns to.
  expect(Number(rows.at(-1)?.[1])).toBeCloseTo((0.01 * 180) / Math.PI, 2);
});
