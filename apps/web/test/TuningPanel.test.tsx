// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore, type FlightCore } from '@dronelab/flight-wasm';
import { quadRollRecovery, type QuadSample, type QuadScenario } from '@dronelab/scenarios';
import { act, cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { keepTunedGains, TuningPanel } from '../src/TuningPanel';
import { useQuadSim, type LiveQuadSim } from '../src/useQuadSim';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const DEG = Math.PI / 180;
// Aligned on its first tick, so the rate loops run from there.
const scenario: QuadScenario = {
  ...quadRollRecovery,
  flight: { ...quadRollRecovery.flight, attitude: { ...quadRollRecovery.flight.attitude, alignSamples: 1 } },
};
const { rollRate, pitchRate, attitude } = scenario.flight;

let current: LiveQuadSim | null = null;
const live = () => {
  if (!current) throw new Error('no live sim');
  return current;
};

function Tuned({ core }: { core: FlightCore }) {
  current = useQuadSim(scenario, core).live;
  return current && <TuningPanel live={current} defaults={scenario.flight} />;
}

afterEach(() => {
  cleanup();
  vi.restoreAllMocks();
  current = null;
});

const inGroup = (group: string) => (name: string) =>
  within(screen.getByRole('group', { name: group })).getByLabelText<HTMLInputElement>(new RegExp(`^${name} `));
const angleGain = inGroup('Angle loop');
const gain = inGroup('Roll rate PID gains');
const pitchGain = inGroup('Pitch rate PID gains');
const estimatorGain = inGroup('Estimator gains');
const type = (input: HTMLInputElement, text: string) => fireEvent.change(input, { target: { value: text } });
const press = (input: HTMLInputElement, key: string) => fireEvent.keyDown(input, { key });
// The roll rate loop's P term as the core computes it: kp times the rate setpoint less the gyro rate
// the bias estimate corrects.
const rollP = (s: QuadSample, kp: number) => kp * (s.output.rateSetpointRadS.x - (s.imu.gyroRadS.x - s.output.gyroBiasRadS.x));

// A run in progress: ticks 0..4 have run, tick 5 is next.
async function renderRunning() {
  render(<Tuned core={await createFlightCore(wasm)} />);
  act(() => live().step(5));
  return { kp: gain('kp'), ki: gain('ki'), kd: gain('kd') };
}

it("shows the run's gains in their groups, with their units", async () => {
  await renderRunning();
  const values = (group: string, labels: string[]) =>
    labels.map((label) => within(screen.getByRole('group', { name: group })).getByLabelText<HTMLInputElement>(label).value);
  expect(values('Angle loop', ['kp 1/s', 'Tilt rate limit °/s'])).toEqual(['6', '229.183']);
  for (const [group, pid] of [
    ['Roll rate PID gains', rollRate],
    ['Pitch rate PID gains', pitchRate],
    ['Yaw rate PID gains', scenario.flight.yawRate],
  ] as const) {
    expect(values(group, ['kp s/rad', 'ki 1/rad', 'kd s²/rad'])).toEqual([pid.kp, pid.ki, pid.kd].map(String));
  }
  expect(values('Estimator gains', ['kp 1/s', 'ki 1/s²'])).toEqual(['0.12', '0.003']);
});

it('applies a valid gain on Enter at the next controller tick, keeping every other param', async () => {
  const { kp, kd } = await renderRunning();
  type(kp, '0.1');
  expect(live().events).toEqual([]);

  press(kp, 'Enter');
  const flight = { ...scenario.flight, rollRate: { ...rollRate, kp: 0.1 } };
  expect(live().events).toEqual([{ tick: 5, event: { kind: 'params', flight } }]);
  expect(live().params).toEqual(flight);
  expect([kp.value, kd.value, pitchGain('kp').value]).toEqual(['0.1', '0.0006', '0.06']);

  act(() => live().step(1));
  const tuned = live().samples[5];
  if (!tuned) throw new Error('no sample at tick 5');
  expect(tuned.output.rollRatePid.p).toBeCloseTo(rollP(tuned, 0.1), 6);
  expect(rollP(tuned, 0.1)).not.toBeCloseTo(0, 3);
});

it('applies on leaving the field, on top of the gains applied before', async () => {
  const { kp } = await renderRunning();
  type(kp, '0.1');
  press(kp, 'Enter');
  act(() => live().step(2));
  type(pitchGain('kd'), '5e-4');
  fireEvent.blur(pitchGain('kd'));

  expect(live().params).toEqual({ ...scenario.flight, rollRate: { ...rollRate, kp: 0.1 }, pitchRate: { ...pitchRate, kd: 0.0005 } });
  expect(live().events.map((e) => e.tick)).toEqual([5, 7]);
});

it('sets the angle gain, and the tilt rate limit from °/s', async () => {
  await renderRunning();
  type(angleGain('kp'), '4');
  press(angleGain('kp'), 'Enter');
  type(angleGain('Tilt rate limit'), '90');
  press(angleGain('Tilt rate limit'), 'Enter');

  expect(live().params).toEqual({ ...scenario.flight, angleKp: 4, tiltRateLimitRadS: 90 * DEG });
  expect(angleGain('Tilt rate limit').value).toBe('90');
});

it.each([
  ['kp', '0.3'],
  ['ki', '0.01'],
])('applies the estimator %s on Enter at the next controller tick, keeping every other param', async (name, text) => {
  const { kp } = await renderRunning();
  type(estimatorGain(name), text);
  press(estimatorGain(name), 'Enter');

  const flight = { ...scenario.flight, attitude: { ...attitude, [name]: Number(text) } };
  expect(live().events).toEqual([{ tick: 5, event: { kind: 'params', flight } }]);
  expect(live().params).toEqual(flight);
  expect([estimatorGain(name).value, kp.value]).toEqual([text, '0.06']);
});

it('keeps the drafts of gains of the same name apart', async () => {
  const { kp } = await renderRunning();
  type(kp, '0.1');
  type(pitchGain('kp'), '0.2');
  type(estimatorGain('kp'), '5');
  expect([kp.value, pitchGain('kp').value, estimatorGain('kp').value]).toEqual(['0.1', '0.2', '5']);

  press(estimatorGain('kp'), 'Escape');
  press(pitchGain('kp'), 'Escape');
  expect([kp.value, pitchGain('kp').value, estimatorGain('kp').value]).toEqual(['0.1', '0.06', '0.12']);
  press(kp, 'Enter');
  expect(live().params).toEqual({ ...scenario.flight, rollRate: { ...rollRate, kp: 0.1 } });
});

it('keeps a draft across ticks until it is applied', async () => {
  const { kp } = await renderRunning();
  type(kp, '0.1');
  act(() => live().step(3));
  expect(kp.value).toBe('0.1');

  press(kp, 'Enter');
  expect(live().events.map((e) => e.tick)).toEqual([8]);
});

it.each(['', '  ', 'abc', '.', '-0.1', '0x1', '1,5', '1e39', '1e999', 'Infinity', 'NaN'])(
  'never applies %j and marks it invalid',
  async (text) => {
    const { kp } = await renderRunning();
    for (const input of [kp, angleGain('Tilt rate limit'), estimatorGain('ki')]) {
      type(input, text);
      press(input, 'Enter');
      fireEvent.blur(input);

      expect(input.value).toBe(text);
      expect(input.getAttribute('aria-invalid')).toBe('true');
      expect(document.getElementById(input.getAttribute('aria-describedby') ?? '')?.textContent).toContain('Enter a number ≥ 0');
    }
    expect(live().events).toEqual([]);

    act(() => live().step(1));
    const next = live().samples[5];
    if (!next) throw new Error('no sample at tick 5');
    expect(next.output.rollRatePid.p).toBeCloseTo(rollP(next, rollRate.kp), 6);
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
  type(kp, '0.060');
  press(kp, 'Enter');
  type(angleGain('Tilt rate limit'), '229.183');
  press(angleGain('Tilt rate limit'), 'Enter');
  expect(live().events).toEqual([]);
  expect(kp.value).toBe('0.06');

  type(kp, 'abc');
  press(kp, 'Escape');
  expect(kp.value).toBe('0.06');
  expect(kp.getAttribute('aria-invalid')).toBe('false');
});

it('disables the gains once the run is done and applies nothing left over', async () => {
  const { kp } = await renderRunning();
  type(kp, '0.3');
  act(() => live().step(Number.POSITIVE_INFINITY));

  expect(screen.getAllByRole<HTMLInputElement>('textbox').every((input) => input.disabled)).toBe(true);
  expect(screen.getAllByRole('textbox')).toHaveLength(13);
  expect(screen.getByText('The run has ended; Reset starts over with these gains.')).toBeTruthy();
  // A browser blurs a focused field when it gets disabled; React reports a throwing handler instead
  // of rethrowing it.
  const reported = vi.spyOn(console, 'error');
  press(kp, 'Enter');
  fireEvent.blur(kp);
  expect(reported).not.toHaveBeenCalled();
  expect(live().events).toEqual([]);
});

it('says Reset replays the recording during a replay', async () => {
  const core = await createFlightCore(wasm);
  function Replaying() {
    current = useQuadSim(scenario, core).live;
    return current && <TuningPanel live={current} defaults={scenario.flight} replaying />;
  }
  render(<Replaying />);
  act(() => live().step(Number.POSITIVE_INFINITY));
  expect(screen.getByText('The run has ended; Reset replays the recording.')).toBeTruthy();
});

it("shows the scenario's gains again after a reset", async () => {
  const { kp, kd } = await renderRunning();
  type(kp, '0.3');
  press(kp, 'Enter');
  type(kd, 'abc');
  act(() => live().step(Number.POSITIVE_INFINITY));

  act(() => live().reset());
  expect([kp.value, kd.value]).toEqual(['0.06', '0.0006']);
  expect(kd.getAttribute('aria-invalid')).toBe('false');
  expect(kp.disabled).toBe(false);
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
  expect([kp.value, restore.disabled]).toEqual(['0.06', true]);

  type(kp, '0.5');
  press(kp, 'Enter');
  act(() => live().step(Number.POSITIVE_INFINITY));
  expect(restore.disabled).toBe(true);
});

it.each([
  ['Angle loop', 'kp'],
  ['Pitch rate PID gains', 'ki'],
  ['Yaw rate PID gains', 'kd'],
  ['Estimator gains', 'ki'],
])('offers the scenario gains after a retune of %s %s alone', async (group, name) => {
  await renderRunning();
  const input = inGroup(group)(name);
  type(input, '0.05');
  press(input, 'Enter');
  expect(screen.getByRole<HTMLButtonElement>('button', { name: 'Scenario gains' }).disabled).toBe(false);
});

describe('keepTunedGains', () => {
  it('hands a reset nothing while the run kept the scenario gains', async () => {
    await renderRunning();
    act(() => live().apply({ kind: 'setpoint', target: { ...scenario.target, rollRad: 0.1 } }));
    expect(keepTunedGains(live(), scenario.flight)).toEqual([]);
  });

  it('hands a reset nothing once the gains are back to the scenario ones', async () => {
    const { kp } = await renderRunning();
    type(kp, '0.5');
    press(kp, 'Enter');
    fireEvent.click(screen.getByRole('button', { name: 'Scenario gains' }));
    expect(keepTunedGains(live(), scenario.flight)).toEqual([]);
  });

  it.each([
    ['the angle loop', { ...scenario.flight, tiltRateLimitRadS: 1 }],
    ['the yaw rate PID', { ...scenario.flight, yawRate: { ...scenario.flight.yawRate, kp: 0.2 } }],
    ['the estimator', { ...scenario.flight, attitude: { ...attitude, kp: 0.3 } }],
    ['the D cutoff', { ...scenario.flight, dCutoffHz: 20 }],
  ])('keeps a retune of %s', async (_, flight) => {
    await renderRunning();
    act(() => live().apply({ kind: 'params', flight }));
    expect(keepTunedGains(live(), scenario.flight)).toEqual([{ tick: 0, event: { kind: 'params', flight } }]);
  });

  it('starts the reset run with the gains in effect, so a retune survives Reset', async () => {
    const { kp } = await renderRunning();
    type(kp, '0.5');
    press(kp, 'Enter');
    type(kp, '0.4');
    press(kp, 'Enter');
    const flight = { ...scenario.flight, rollRate: { ...rollRate, kp: 0.4 } };
    expect(keepTunedGains(live(), scenario.flight)).toEqual([{ tick: 0, event: { kind: 'params', flight } }]);

    act(() => live().reset(keepTunedGains(live(), scenario.flight)));
    expect([live().tick, live().params, kp.value]).toEqual([0, flight, '0.4']);
  });
});

it('drops a gain or a restore committed in the gap between the last tick and the render that disables the controls', async () => {
  await renderRunning();
  // What the panel holds when the last playback frame has ended the sim but React has not rendered it.
  const stale: LiveQuadSim = {
    ...live(),
    // Retuned, so Scenario gains is on offer.
    params: { ...scenario.flight, rollRate: { ...rollRate, kp: 0.4 } },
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
