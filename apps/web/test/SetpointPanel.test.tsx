// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore, type FlightCore } from '@dronelab/flight-wasm';
import { hoverCommand } from '@dronelab/physics';
import { angleTarget, quadRollRecovery, type QuadScenario, type QuadTarget } from '@dronelab/scenarios';
import { act, cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, expect, it, vi } from 'vitest';

import { SetpointPanel } from '../src/SetpointPanel';
import { useQuadSim, type LiveQuadSim } from '../src/useQuadSim';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const RAD = Math.PI / 180;
// Off level and below hover, so the presets have something to restore.
const scenario: QuadScenario = { ...quadRollRecovery, target: angleTarget({ rollRad: 5 * RAD, pitchRad: -10 * RAD, yawRateRadS: 30 * RAD, throttle: 0.25 }) };
const hover = hoverCommand(scenario.vehicle);

let current: LiveQuadSim | null = null;
const live = () => {
  if (!current) throw new Error('no live sim');
  return current;
};

function Panel({ core, replaying }: { core: FlightCore; replaying?: boolean }) {
  current = useQuadSim(scenario, core).live;
  return current && <SetpointPanel live={current} defaults={scenario.target} hoverThrottle={hover} replaying={replaying} />;
}

afterEach(() => {
  cleanup();
  vi.restoreAllMocks();
  current = null;
});

const field = (label: string) =>
  within(screen.getByRole('group', { name: 'Setpoint' })).getByLabelText<HTMLInputElement>(new RegExp(`^${label}( |$)`));
const type = (input: HTMLInputElement, text: string) => fireEvent.change(input, { target: { value: text } });
const press = (input: HTMLInputElement, key: string) => fireEvent.keyDown(input, { key });
const button = (name: string) => screen.getByRole<HTMLButtonElement>('button', { name });
const LABELS = ['Roll', 'Pitch', 'Yaw rate', 'Throttle'];

// A run in progress: ticks 0..4 have run, tick 5 is next. The quad is still held.
async function renderRunning(replaying?: boolean) {
  render(<Panel core={await createFlightCore(wasm)} replaying={replaying} />);
  act(() => live().step(5));
}

it("shows the run's target in degrees, °/s and a fraction of full thrust, with the units on the labels", async () => {
  await renderRunning();
  expect(LABELS.map((label) => field(label).value)).toEqual(['5', '-10', '30', '0.25']);
  const group = within(screen.getByRole('group', { name: 'Setpoint' }));
  expect(group.getByLabelText('Roll °')).toBe(field('Roll'));
  expect(group.getByLabelText('Pitch °')).toBe(field('Pitch'));
  expect(group.getByLabelText('Yaw rate °/s')).toBe(field('Yaw rate'));
  expect(group.getByLabelText('Throttle')).toBe(field('Throttle'));
});

it.each<[string, string, QuadTarget]>([
  ['Roll', '-20', { ...scenario.target, rollRad: -20 * RAD }],
  ['Pitch', '180', { ...scenario.target, pitchRad: Math.PI }],
  ['Yaw rate', '-720', { ...scenario.target, yawRateRadS: -720 * RAD }],
  ['Throttle', '1', { ...scenario.target, throttle: 1 }],
  ['Throttle', '0', { ...scenario.target, throttle: 0 }],
])('sets %s to %s on Enter in SI at the next controller tick, held or not, keeping the rest', async (label, text, target) => {
  await renderRunning();
  expect(live().held).toBe(true);
  type(field(label), text);
  expect(live().events).toEqual([]);

  press(field(label), 'Enter');
  expect(live().events).toEqual([{ tick: 5, event: { kind: 'setpoint', target } }]);
  expect(live().target).toEqual(target);
  expect(field(label).value).toBe(text);
  act(() => live().step(1));
  expect(live().samples[5]?.target).toEqual(target);
});

it('applies on leaving the field, on top of the setpoint applied before', async () => {
  await renderRunning();
  type(field('Roll'), '3');
  press(field('Roll'), 'Enter');
  act(() => live().step(2));
  type(field('Throttle'), '0.6');
  fireEvent.blur(field('Throttle'));

  expect(live().target).toEqual({ ...scenario.target, rollRad: 3 * RAD, throttle: 0.6 });
  expect(live().events.map((e) => e.tick)).toEqual([5, 7]);
});

it.each([
  ...['', 'abc', '180.5', '-181', '1e39', 'NaN'].flatMap((text) => [
    ['Roll', text, 'Enter −180 to 180'],
    ['Pitch', text, 'Enter −180 to 180'],
  ]),
  ...['', 'abc', '1e39', 'Infinity'].map((text) => ['Yaw rate', text, 'Enter a number']),
  ...['', 'abc', '-0.1', '1.01', '2'].map((text) => ['Throttle', text, 'Enter 0 to 1']),
])('never applies %s = %j and says what it takes', async (label, text, error) => {
  await renderRunning();
  type(field(label), text);
  press(field(label), 'Enter');
  fireEvent.blur(field(label));

  expect(live().events).toEqual([]);
  expect(field(label).getAttribute('aria-invalid')).toBe('true');
  expect(document.getElementById(field(label).getAttribute('aria-describedby') ?? '')?.textContent).toBe(`✗${error}`);
});

it('logs nothing for an unchanged value, and Escape reverts a draft', async () => {
  await renderRunning();
  type(field('Pitch'), '-10.0');
  press(field('Pitch'), 'Enter');
  expect(live().events).toEqual([]);
  expect(field('Pitch').value).toBe('-10');

  type(field('Pitch'), 'abc');
  press(field('Pitch'), 'Escape');
  expect([field('Pitch').value, field('Pitch').getAttribute('aria-invalid')]).toEqual(['-10', 'false']);
});

it('sets the hover throttle alone, and offers it only while the throttle is elsewhere', async () => {
  await renderRunning();
  expect(button('Hover throttle').disabled).toBe(false);
  type(field('Roll'), '0');
  press(field('Roll'), 'Enter');

  fireEvent.click(button('Hover throttle'));
  expect(live().events.at(-1)).toEqual({ tick: 5, event: { kind: 'setpoint', target: { ...scenario.target, rollRad: 0, throttle: hover } } });
  expect(field('Throttle').value).toBe(String(Number(hover.toPrecision(6))));
  expect(button('Hover throttle').disabled).toBe(true);
});

it('restores the scenario setpoint at the next tick, and offers it only once it differs', async () => {
  await renderRunning();
  expect(button('Scenario setpoint').disabled).toBe(true);

  type(field('Yaw rate'), '0');
  press(field('Yaw rate'), 'Enter');
  fireEvent.click(button('Hover throttle'));
  expect(button('Scenario setpoint').disabled).toBe(false);

  fireEvent.click(button('Scenario setpoint'));
  expect(live().target).toEqual(scenario.target);
  expect(live().events.at(-1)).toEqual({ tick: 5, event: { kind: 'setpoint', target: scenario.target } });
  expect([field('Yaw rate').value, button('Scenario setpoint').disabled]).toEqual(['30', true]);
});

it('disables the setpoint once the run is done, applies nothing left over and says what Reset does', async () => {
  await renderRunning();
  type(field('Roll'), '4');
  press(field('Roll'), 'Enter');
  type(field('Roll'), '6');
  act(() => live().step(Number.POSITIVE_INFINITY));

  expect([...LABELS.map(field), button('Hover throttle'), button('Scenario setpoint')].every((el) => el.disabled)).toBe(true);
  expect(screen.getByText('The run has ended; Reset starts over from the scenario setpoint.')).toBeTruthy();
  const reported = vi.spyOn(console, 'error');
  press(field('Roll'), 'Enter');
  fireEvent.blur(field('Roll'));
  expect(reported).not.toHaveBeenCalled();
  expect(live().events.map((e) => e.tick)).toEqual([5]);
});

it('says Reset replays the recorded setpoints once a replay has ended', async () => {
  await renderRunning(true);
  act(() => live().step(Number.POSITIVE_INFINITY));
  expect(screen.getByText('The run has ended; Reset replays the recorded setpoints.')).toBeTruthy();
});

it("shows the scenario's setpoint again after a reset", async () => {
  await renderRunning();
  type(field('Roll'), '4');
  press(field('Roll'), 'Enter');
  type(field('Pitch'), 'abc');

  act(() => live().reset());
  expect([field('Roll').value, field('Pitch').value, field('Pitch').getAttribute('aria-invalid')]).toEqual(['5', '-10', 'false']);
});

it('drops a value or preset committed in the gap between the last tick and the render that disables the controls', async () => {
  await renderRunning();
  // What the panel holds when the last playback frame has ended the sim but React has not rendered it.
  const stale: LiveQuadSim = {
    ...live(),
    target: { ...scenario.target, rollRad: 0 },
    apply: () => {
      throw new Error('the run ended at tick 5000');
    },
  };
  cleanup();
  render(<SetpointPanel live={stale} defaults={scenario.target} hoverThrottle={hover} />);
  const reported = vi.spyOn(console, 'error');

  type(field('Roll'), '5');
  expect(() => press(field('Roll'), 'Enter')).not.toThrow();
  expect(() => fireEvent.click(button('Hover throttle'))).not.toThrow();
  expect(() => fireEvent.click(button('Scenario setpoint'))).not.toThrow();
  expect(reported).not.toHaveBeenCalled();
});
