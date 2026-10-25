// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { rollRecovery, type AxisScenario } from '@dronelab/scenarios';
import { cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { App } from '../src/App';
import { fakeFrames } from './frames';

let frames: ReturnType<typeof fakeFrames>;

const uncontrolled: AxisScenario = {
  ...rollRecovery,
  flight: { ...rollRecovery.flight, roll: { ...rollRecovery.flight.roll, kp: 0, kd: 0 } },
};

// Aligned on its first tick, so the PID runs from t = 0.
const quickAlign: AxisScenario = {
  ...rollRecovery,
  flight: { ...rollRecovery.flight, attitude: { ...rollRecovery.flight.attitude, alignSamples: 1 } },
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
const tableRows = (summary: string) => screen.getByText(summary).closest('details')?.querySelectorAll('tbody tr') ?? [];
const readout = (term: string) => screen.getByText(term, { selector: 'dt' }).nextElementSibling?.textContent;
const readoutP = () => readout('P');

it('says it is loading until the flight core is in, then shows the live run', async () => {
  serveWasm(200);
  render(<App />);
  expect(screen.getByText('Loading flight core…')).toBeTruthy();

  expect(await screen.findByRole('button', { name: 'Pause' })).toBeTruthy();
  expect(screen.queryByText('Loading flight core…')).toBeNull();
});

it('runs the scenario to the end and shows Pass with a table row every 0.1 s', async () => {
  serveWasm(200);
  render(<App />);

  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));
  expect(screen.getByText('Pass')).toBeTruthy();
  expect(screen.getByRole('heading', { name: 'Roll recovery' })).toBeTruthy();
  const rows = tableRows('Table (every 0.1 s)');
  expect(rows).toHaveLength(rollRecovery.durationS / 0.1 + 1);
  expect(rows[1]?.firstElementChild?.textContent).toBe('0.1');
});

it('retunes the running loop from the gains panel and keeps the retune through Reset', async () => {
  serveWasm(200);
  render(<App scenario={quickAlign} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  fireEvent.click(button('Step 2 ms'));
  // At t = 0 the roll is 20° and still: P = -0.26 * 20° in rad.
  expect(readoutP()).toBe('-0.091');

  const kp = within(screen.getByRole('group', { name: 'Roll PID gains' })).getByLabelText<HTMLInputElement>(/^kp /);
  fireEvent.change(kp, { target: { value: '0.52' } });
  fireEvent.keyDown(kp, { key: 'Enter' });
  fireEvent.click(button('Step 2 ms'));
  expect(readoutP()).toBe('-0.181');

  fireEvent.click(button('Run to end'));
  expect(kp.disabled).toBe(true);
  expect(kp.value).toBe('0.52');

  fireEvent.click(button('Reset'));
  fireEvent.click(button('Step 2 ms'));
  expect([kp.value, readoutP()]).toEqual(['0.52', '-0.182']);
});

it('feeds a gyro bias set in the IMU panel to the controller and keeps it through Reset', async () => {
  serveWasm(200);
  render(<App scenario={quickAlign} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  const bias = screen.getByLabelText<HTMLInputElement>(/^Gyro bias x /);
  fireEvent.change(bias, { target: { value: '10' } });
  fireEvent.keyDown(bias, { key: 'Enter' });
  fireEvent.click(button('Step 2 ms'));
  // At t = 0 the roll is still, so D = -kd * rate is all bias: -0.0365 * 10°/s in rad/s.
  expect(readout('D')).toBe('-0.006');

  fireEvent.click(button('Run to end'));
  fireEvent.click(button('Reset'));
  fireEvent.click(button('Step 2 ms'));
  expect([bias.value, readout('D')]).toEqual(['10', '-0.006']);
  fireEvent.click(button('Scenario IMU'));
  fireEvent.click(button('Step 2 ms'));
  expect(readout('D')).not.toBe('-0.006');
});

it('keeps retuned estimator gains through Reset, so with ki = 0 the reset run learns no gyro bias either', async () => {
  serveWasm(200);
  render(<App />);
  fireEvent.click(await screen.findByRole('button', { name: 'Pause' }));
  const bias = screen.getByLabelText<HTMLInputElement>(/^Gyro bias x /);
  fireEvent.change(bias, { target: { value: '2' } });
  fireEvent.keyDown(bias, { key: 'Enter' });
  const ki = within(screen.getByRole('group', { name: 'Estimator gains' })).getByLabelText<HTMLInputElement>(/^ki /);
  fireEvent.change(ki, { target: { value: '0' } });
  fireEvent.keyDown(ki, { key: 'Enter' });
  // The true bias and the bias estimate, the table's last two columns, at t = 10 s.
  const biasAtEnd = () => {
    fireEvent.click(button('Run to end'));
    const rows = tableRows('Attitude table (every 0.1 s)');
    expect(rows).toHaveLength(rollRecovery.durationS / 0.1 + 1);
    return [...(rows[rows.length - 1]?.children ?? [])].slice(-2).map((td) => td.textContent);
  };
  expect(biasAtEnd()).toEqual(['+2.000', '0.000']);

  fireEvent.click(button('Reset'));
  expect(biasAtEnd()).toEqual(['+2.000', '0.000']);
  expect(ki.value).toBe('0');

  fireEvent.click(button('Reset'));
  fireEvent.click(button('Scenario gains'));
  // ki = 1 learns the bias in a few seconds, well inside the run.
  expect(Number(biasAtEnd()[1])).toBeCloseTo(2, 2);
});

it('shows the IMU table under the IMU panel', async () => {
  serveWasm(200);
  render(<App />);
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));

  const rows = tableRows('IMU table (every 0.1 s)');
  expect(rows).toHaveLength(rollRecovery.durationS / 0.1 + 1);
  // The ideal IMU at a still 20° roll: -sin 20° g on y and -cos 20° g on z.
  expect([...(rows[0]?.children ?? [])].map((td) => td.textContent)).toEqual(['0.0', '0.00', '0.00', '-0.342', '-0.940']);
});

it('shows the P, I, D table under the roll chart', async () => {
  serveWasm(200);
  render(<App scenario={quickAlign} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));

  const rows = tableRows('P, I, D table (every 0.1 s)');
  expect(rows).toHaveLength(rollRecovery.durationS / 0.1 + 1);
  expect([...(rows[0]?.children ?? [])].map((td) => td.textContent)).toEqual(['0.0', '-0.091', '0.000', '0.000']);
});

it('shows Fail with the reasons for a scenario that does not settle', async () => {
  serveWasm(200);
  render(<App scenario={uncontrolled} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));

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
  expect(tableRows('Table (every 0.1 s)')).toHaveLength(1);
});

it('plays to the end by itself, then shows the verdict with Play and Step disabled', async () => {
  serveWasm(200);
  render(<App />);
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
  render(<App />);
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
  render(<App />);
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));
  fireEvent.click(button('Reset'));

  expect(screen.queryByText('Pass')).toBeNull();
  expect(button('Play').disabled).toBe(false);
  expect(button('Run to end').disabled).toBe(false);
});
