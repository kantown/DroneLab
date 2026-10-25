// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createAxisFlightCore, type AxisFlightCore } from '@dronelab/flight-wasm';
import { attitudeRollRad, rollRecovery, type AxisScenario } from '@dronelab/scenarios';
import { act, cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { formatSigned } from '../src/chart';
import { keepTunedGains, TuningPanel } from '../src/TuningPanel';
import { useAxisSim, type LiveAxisSim } from '../src/useAxisSim';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const DEG = 180 / Math.PI;
// Aligned on its first tick, so the PID runs from there.
const scenario: AxisScenario = {
  ...rollRecovery,
  flight: { ...rollRecovery.flight, attitude: { ...rollRecovery.flight.attitude, alignSamples: 1 } },
};
const { roll, attitude } = scenario.flight;

let current: LiveAxisSim | null = null;
const live = () => {
  if (!current) throw new Error('no live sim');
  return current;
};

function Tuned({ core }: { core: AxisFlightCore }) {
  current = useAxisSim(scenario, core).live;
  return current && <TuningPanel live={current} defaults={scenario.flight} />;
}

afterEach(() => {
  cleanup();
  vi.restoreAllMocks();
  current = null;
});

const inGroup = (group: string) => (name: string) =>
  within(screen.getByRole('group', { name: group })).getByLabelText<HTMLInputElement>(new RegExp(`^${name} `));
const gain = inGroup('Roll PID gains');
const estimatorGain = inGroup('Estimator gains');
const type = (input: HTMLInputElement, text: string) => fireEvent.change(input, { target: { value: text } });
const press = (input: HTMLInputElement, key: string) => fireEvent.keyDown(input, { key });
const readout = () =>
  Object.fromEntries([...document.querySelectorAll('.readout dt')].map((dt) => [dt.textContent, dt.nextElementSibling?.textContent]));

// A run in progress: ticks 0..4 have run, tick 5 is next.
async function renderRunning() {
  render(<Tuned core={await createAxisFlightCore(wasm)} />);
  act(() => live().step(5));
  return { kp: gain('kp'), ki: gain('ki'), kd: gain('kd') };
}

it("shows the run's gains, and the roll and P, I, D of the latest tick", async () => {
  const { kp, ki, kd } = await renderRunning();
  expect([kp.value, ki.value, kd.value]).toEqual(['0.26', '0', '0.0365']);

  const last = live().samples[4];
  if (!last) throw new Error('no sample at tick 4');
  expect(screen.getByRole('heading', { name: 'Roll at t = 0.008 s' })).toBeTruthy();
  expect(readout()).toEqual({
    Actual: `${formatSigned(last.rollRad * DEG, 2)}°`,
    Target: '0.00°',
    P: formatSigned(last.output.rollPid.p, 3),
    I: '0.000',
    D: formatSigned(last.output.rollPid.d, 3),
  });
  expect(readout()).toMatchObject({ Actual: expect.stringMatching(/^\+19\.\d\d°$/), P: expect.stringMatching(/^-0\.\d{3}$/) });
});

it("shows the run's estimator gains in a group of their own, with their units", async () => {
  await renderRunning();
  expect([estimatorGain('kp').value, estimatorGain('ki').value]).toEqual(['2', '1']);
  const group = within(screen.getByRole('group', { name: 'Estimator gains' }));
  expect(group.getByLabelText('kp 1/s')).toBe(estimatorGain('kp'));
  expect(group.getByLabelText('ki 1/s²')).toBe(estimatorGain('ki'));
  expect(group.queryByLabelText(/^kd /)).toBeNull();
});

it('has no values to show before the first tick', async () => {
  render(<Tuned core={await createAxisFlightCore(wasm)} />);
  expect(screen.getByRole('heading', { name: 'Roll before the first tick' })).toBeTruthy();
  expect(Object.values(readout())).toEqual(['–', '–', '–', '–', '–']);
});

it('applies a valid gain on Enter at the next controller tick, keeping every other param', async () => {
  const { kp, kd } = await renderRunning();
  type(kp, '0.3');
  expect(live().events).toEqual([]);

  press(kp, 'Enter');
  const flight = { ...scenario.flight, roll: { ...roll, kp: 0.3 } };
  expect(live().events).toEqual([{ tick: 5, event: { kind: 'params', flight } }]);
  expect(live().params).toEqual(flight);
  expect([kp.value, kd.value]).toEqual(['0.3', '0.0365']);

  act(() => live().step(1));
  const tuned = live().samples[5];
  if (!tuned) throw new Error('no sample at tick 5');
  expect(tuned.output.rollPid.p).toBeCloseTo(0.3 * (tuned.targetRollRad - attitudeRollRad(tuned.output.attitude)), 6);
});

it('applies on leaving the field, on top of the gains applied before', async () => {
  const { kp, kd } = await renderRunning();
  type(kp, '0.3');
  press(kp, 'Enter');
  act(() => live().step(2));
  type(kd, '5e-2');
  fireEvent.blur(kd);

  expect(live().params).toEqual({ ...scenario.flight, roll: { ...roll, kp: 0.3, kd: 0.05 } });
  expect(live().events.map((e) => e.tick)).toEqual([5, 7]);
});

it.each([
  ['kp', '3'],
  ['ki', '0.5'],
])('applies the estimator %s on Enter at the next controller tick, keeping every other param', async (name, text) => {
  const { kp } = await renderRunning();
  type(estimatorGain(name), text);
  press(estimatorGain(name), 'Enter');

  const flight = { ...scenario.flight, attitude: { ...attitude, [name]: Number(text) } };
  expect(live().events).toEqual([{ tick: 5, event: { kind: 'params', flight } }]);
  expect(live().params).toEqual(flight);
  expect([estimatorGain(name).value, kp.value]).toEqual([text, '0.26']);
});

it('keeps the PID and the estimator drafts of the same name apart', async () => {
  const { kp } = await renderRunning();
  type(kp, '0.3');
  type(estimatorGain('kp'), '5');
  expect([kp.value, estimatorGain('kp').value]).toEqual(['0.3', '5']);

  press(estimatorGain('kp'), 'Escape');
  expect([kp.value, estimatorGain('kp').value]).toEqual(['0.3', '2']);
  press(kp, 'Enter');
  expect(live().params).toEqual({ ...scenario.flight, roll: { ...roll, kp: 0.3 } });
});

it.each(['-1', 'abc'])('never applies an estimator gain of %j and marks it invalid', async (text) => {
  await renderRunning();
  const ki = estimatorGain('ki');
  type(ki, text);
  press(ki, 'Enter');
  fireEvent.blur(ki);

  expect(live().events).toEqual([]);
  expect(ki.getAttribute('aria-invalid')).toBe('true');
  expect(document.getElementById(ki.getAttribute('aria-describedby') ?? '')?.textContent).toContain('Enter a number ≥ 0');
});

it('logs nothing for an unchanged estimator gain', async () => {
  await renderRunning();
  type(estimatorGain('kp'), '2.0');
  press(estimatorGain('kp'), 'Enter');
  expect(live().events).toEqual([]);
  expect(estimatorGain('kp').value).toBe('2');
});

it('keeps a draft across ticks until it is applied', async () => {
  const { kp } = await renderRunning();
  type(kp, '0.3');
  act(() => live().step(3));
  expect(kp.value).toBe('0.3');

  press(kp, 'Enter');
  expect(live().events.map((e) => e.tick)).toEqual([8]);
});

it.each(['', '  ', 'abc', '.', '-0.1', '0x1', '1,5', '1e39', '1e999', 'Infinity', 'NaN'])(
  'never applies %j and marks it invalid',
  async (text) => {
    const { kp } = await renderRunning();
    type(kp, text);
    press(kp, 'Enter');
    fireEvent.blur(kp);

    expect(live().events).toEqual([]);
    expect(live().params.roll.kp).toBe(roll.kp);
    expect(kp.value).toBe(text);
    expect(kp.getAttribute('aria-invalid')).toBe('true');
    expect(document.getElementById(kp.getAttribute('aria-describedby') ?? '')?.textContent).toContain('Enter a number ≥ 0');

    act(() => live().step(1));
    const next = live().samples[5];
    if (!next) throw new Error('no sample at tick 5');
    expect(next.output.rollPid.p).toBeCloseTo(roll.kp * -attitudeRollRad(next.output.attitude), 6);
  },
);

it('clears the invalid mark once the text is a valid gain again', async () => {
  const { kp } = await renderRunning();
  type(kp, 'abc');
  type(kp, '0.3');
  expect(kp.getAttribute('aria-invalid')).toBe('false');
  expect(kp.hasAttribute('aria-describedby')).toBe(false);
});

it('logs nothing for an unchanged value, and Escape reverts a draft', async () => {
  const { kp } = await renderRunning();
  type(kp, '0.260');
  press(kp, 'Enter');
  expect(live().events).toEqual([]);
  expect(kp.value).toBe('0.26');

  type(kp, 'abc');
  press(kp, 'Escape');
  expect(kp.value).toBe('0.26');
  expect(kp.getAttribute('aria-invalid')).toBe('false');
});

it('disables the gains once the run is done and applies nothing left over', async () => {
  const { kp, ki, kd } = await renderRunning();
  type(kp, '0.3');
  act(() => live().step(Number.POSITIVE_INFINITY));

  expect([kp, ki, kd, estimatorGain('kp'), estimatorGain('ki')].map((input) => input.disabled)).toEqual([true, true, true, true, true]);
  expect(screen.getByText('The run has ended; Reset starts over with these gains.')).toBeTruthy();
  // A browser blurs a focused field when it gets disabled; React reports a throwing handler instead
  // of rethrowing it.
  const reported = vi.spyOn(console, 'error');
  press(kp, 'Enter');
  fireEvent.blur(kp);
  expect(reported).not.toHaveBeenCalled();
  expect(live().events).toEqual([]);
});

it("shows the scenario's gains again after a reset", async () => {
  const { kp, kd } = await renderRunning();
  type(kp, '0.3');
  press(kp, 'Enter');
  type(kd, 'abc');
  act(() => live().step(Number.POSITIVE_INFINITY));

  act(() => live().reset());
  expect([kp.value, kd.value]).toEqual(['0.26', '0.0365']);
  expect(kd.getAttribute('aria-invalid')).toBe('false');
  expect(kp.disabled).toBe(false);
  expect(screen.getByRole('heading', { name: 'Roll before the first tick' })).toBeTruthy();
});

it('restores the scenario gains at the next tick, and offers it only once they differ', async () => {
  const { kp } = await renderRunning();
  const restore = screen.getByRole<HTMLButtonElement>('button', { name: 'Scenario gains' });
  expect(restore.disabled).toBe(true);

  type(kp, '0.5');
  press(kp, 'Enter');
  expect(restore.disabled).toBe(false);

  fireEvent.click(restore);
  expect(live().params).toEqual(scenario.flight);
  expect(live().events.at(-1)).toEqual({ tick: 5, event: { kind: 'params', flight: scenario.flight } });
  expect([kp.value, restore.disabled]).toEqual(['0.26', true]);

  type(kp, '0.5');
  press(kp, 'Enter');
  act(() => live().step(Number.POSITIVE_INFINITY));
  expect(restore.disabled).toBe(true);
});

describe('keepTunedGains', () => {
  it('hands a reset nothing while the run kept the scenario gains', async () => {
    await renderRunning();
    act(() => live().apply({ kind: 'disturb', deltaRollRateRadS: 0.1 }));
    expect(keepTunedGains(live(), scenario.flight)).toEqual([]);
  });

  it('hands a reset nothing once the gains are back to the scenario ones', async () => {
    const { kp } = await renderRunning();
    type(kp, '0.5');
    press(kp, 'Enter');
    fireEvent.click(screen.getByRole('button', { name: 'Scenario gains' }));
    expect(keepTunedGains(live(), scenario.flight)).toEqual([]);
  });

  it('keeps retuned estimator params too', async () => {
    await renderRunning();
    const flight = { ...scenario.flight, attitude: { ...scenario.flight.attitude, kp: 3 } };
    act(() => live().apply({ kind: 'params', flight }));
    expect(keepTunedGains(live(), scenario.flight)).toEqual([{ tick: 0, event: { kind: 'params', flight } }]);
  });

  it('starts the reset run with the gains in effect, so a retune survives Reset', async () => {
    const { kp } = await renderRunning();
    type(kp, '0.5');
    press(kp, 'Enter');
    type(kp, '0.4');
    press(kp, 'Enter');
    const flight = { ...scenario.flight, roll: { ...roll, kp: 0.4 } };
    expect(keepTunedGains(live(), scenario.flight)).toEqual([{ tick: 0, event: { kind: 'params', flight } }]);

    act(() => live().reset(keepTunedGains(live(), scenario.flight)));
    expect([live().tick, live().params, kp.value]).toEqual([0, flight, '0.4']);
  });
});

it('offers the scenario gains after an estimator-only retune, and restores the estimator too', async () => {
  await renderRunning();
  type(estimatorGain('ki'), '4');
  press(estimatorGain('ki'), 'Enter');
  const restore = screen.getByRole<HTMLButtonElement>('button', { name: 'Scenario gains' });
  expect(restore.disabled).toBe(false);

  fireEvent.click(restore);
  expect(live().params).toEqual(scenario.flight);
  expect([estimatorGain('ki').value, restore.disabled]).toEqual(['1', true]);
});

it.each(['ki', 'kd'])('offers the scenario gains after a %s-only retune', async (name) => {
  await renderRunning();
  const input = gain(name);
  type(input, '0.05');
  press(input, 'Enter');
  expect(screen.getByRole<HTMLButtonElement>('button', { name: 'Scenario gains' }).disabled).toBe(false);
});

it('drops a gain or a restore committed in the gap between the last tick and the render that disables the controls', async () => {
  await renderRunning();
  // What the panel holds when the last playback frame has ended the sim but React has not rendered it.
  const stale: LiveAxisSim = {
    ...live(),
    // Retuned, so Scenario gains is on offer.
    params: { ...scenario.flight, roll: { ...roll, kp: 0.4 } },
    apply: () => {
      throw new Error('the run ended at tick 5000');
    },
  };
  cleanup();
  render(<TuningPanel live={stale} defaults={scenario.flight} />);
  const reported = vi.spyOn(console, 'error');

  type(gain('kp'), '0.5');
  expect(() => press(gain('kp'), 'Enter')).not.toThrow();
  expect(() => fireEvent.click(screen.getByRole('button', { name: 'Scenario gains' }))).not.toThrow();
  expect(reported).not.toHaveBeenCalled();
});
