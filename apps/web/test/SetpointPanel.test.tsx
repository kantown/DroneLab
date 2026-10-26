// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import {
  createFlightCore,
  FLIGHT_FLAG_UNALIGNED,
  FLIGHT_MODE_ALTITUDE,
  FLIGHT_MODE_ANGLE,
  FLIGHT_MODE_MISSION,
  FLIGHT_MODE_POSITION,
  type FlightCore,
} from '@dronelab/flight-wasm';
import { hoverCommand } from '@dronelab/physics';
import { angleTarget, quadRollRecovery, quadSquareMission, type QuadScenario, type QuadTarget } from '@dronelab/scenarios';
import { act, cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { enterMode } from '../src/modes';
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

function Panel({ core, replaying, run = scenario }: { core: FlightCore; replaying?: boolean; run?: QuadScenario }) {
  current = useQuadSim(run, core).live;
  return current && <SetpointPanel live={current} defaults={run.target} hoverThrottle={hover} replaying={replaying} origin={run.origin} />;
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
const MODES = ['Angle', 'Altitude', 'Position', 'Mission'];
const radio = (name: string) => within(screen.getByRole('group', { name: 'Mode' })).getByRole<HTMLInputElement>('radio', { name });
const shownFields = () =>
  within(screen.getByRole('group', { name: 'Setpoint' }))
    .getAllByRole<HTMLInputElement>('textbox')
    .map((input) => document.querySelector(`label[for="${input.id}"]`)?.firstChild?.textContent?.trim());

// A run in progress: ticks 0..4 have run, tick 5 is next. The quad is still held.
async function renderRunning(replaying?: boolean, run?: QuadScenario) {
  render(<Panel core={await createFlightCore(wasm)} replaying={replaying} run={run} />);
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

  expect([...LABELS.map(field), ...MODES.map(radio), button('Hover throttle'), button('Scenario setpoint')].every((el) => el.disabled)).toBe(true);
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

describe('modes', () => {
  // Placed before, so each mode's fields have a value of their own to show.
  const placed: QuadTarget = {
    ...scenario.target,
    climbRateMS: -0.5,
    latitudeRad: 52.2132 * RAD,
    longitudeRad: 20.99361234 * RAD,
    altitudeM: 12,
    headingRad: 270 * RAD,
  };
  const run = (mode: QuadTarget['mode'], change: Partial<QuadTarget> = {}): QuadScenario => ({ ...scenario, target: { ...placed, mode, ...change } });

  it.each([
    ['Angle', FLIGHT_MODE_ANGLE, ['Roll', 'Pitch', 'Yaw rate', 'Throttle'], ['5', '-10', '30', '0.25']],
    ['Altitude', FLIGHT_MODE_ALTITUDE, ['Roll', 'Pitch', 'Yaw rate', 'Climb rate', 'Throttle'], ['5', '-10', '30', '-0.5', '0.25']],
    ['Position', FLIGHT_MODE_POSITION, ['Latitude', 'Longitude', 'Altitude', 'Heading', 'Throttle'], ['52.2132', '20.99361234', '12', '270', '0.25']],
    ['Mission', FLIGHT_MODE_MISSION, ['Throttle'], ['0.25']],
  ] as const)('shows %s checked, with the fields it reads', async (name, mode, labels, values) => {
    await renderRunning(false, run(mode));
    expect(MODES.map((m) => radio(m).checked)).toEqual(MODES.map((m) => m === name));
    expect(shownFields()).toEqual(labels);
    expect(labels.map((label) => field(label).value)).toEqual(values);
  });

  it.each([
    [FLIGHT_MODE_ANGLE, 'Roll and pitch are angles from level', false],
    [FLIGHT_MODE_ALTITUDE, 'The tilt and yaw rate as in Angle', true],
    [FLIGHT_MODE_POSITION, 'The altitude is above home', true],
    [FLIGHT_MODE_MISSION, 'It flies the waypoints on the map in turn', true],
  ] as const)('in mode %i says what it reads, and outside Angle that the throttle only arms the motors', async (mode, says, armsOnly) => {
    await renderRunning(false, run(mode));
    const hint = document.querySelector('.tuning-hint')?.textContent ?? '';
    expect(hint).toContain(says);
    expect(hint.includes('The throttle only switches the motors on')).toBe(armsOnly);
  });

  it('puts the units on the labels of the fields it adds', async () => {
    await renderRunning(false, run(FLIGHT_MODE_POSITION));
    const group = within(screen.getByRole('group', { name: 'Setpoint' }));
    expect(group.getByLabelText('Latitude °')).toBe(field('Latitude'));
    expect(group.getByLabelText('Longitude °')).toBe(field('Longitude'));
    expect(group.getByLabelText('Altitude m')).toBe(field('Altitude'));
    expect(group.getByLabelText('Heading °')).toBe(field('Heading'));
    cleanup();
    await renderRunning(false, run(FLIGHT_MODE_ALTITUDE));
    expect(within(screen.getByRole('group', { name: 'Setpoint' })).getByLabelText('Climb rate m/s')).toBe(field('Climb rate'));
  });

  it.each<[QuadTarget['mode'], string, string, Partial<QuadTarget>]>([
    [FLIGHT_MODE_ALTITUDE, 'Climb rate', '1.5', { climbRateMS: 1.5 }],
    [FLIGHT_MODE_ALTITUDE, 'Roll', '-7', { rollRad: -7 * RAD }],
    [FLIGHT_MODE_POSITION, 'Latitude', '-90', { latitudeRad: -Math.PI / 2 }],
    [FLIGHT_MODE_POSITION, 'Longitude', '-179.1234567', { longitudeRad: -179.1234567 * RAD }],
    [FLIGHT_MODE_POSITION, 'Altitude', '-3', { altitudeM: -3 }],
    [FLIGHT_MODE_POSITION, 'Heading', '-360', { headingRad: -2 * Math.PI }],
    [FLIGHT_MODE_MISSION, 'Throttle', '0.7', { throttle: 0.7 }],
  ])('in mode %i sets %s to %s on Enter in SI at the next tick, held or not, keeping the rest', async (mode, label, text, change) => {
    await renderRunning(false, run(mode));
    expect(live().held).toBe(true);
    type(field(label), text);
    press(field(label), 'Enter');
    const target = { ...placed, mode, ...change };
    expect(live().events).toEqual([{ tick: 5, event: { kind: 'setpoint', target } }]);
    expect(field(label).value).toBe(text);
    act(() => live().step(1));
    expect(live().samples[5]?.target).toEqual(target);
  });

  it.each([
    ...['', 'abc', '1e39'].map((text) => [FLIGHT_MODE_ALTITUDE, 'Climb rate', text, 'Enter a number'] as const),
    ...['', 'abc', '90.01', '-91'].map((text) => [FLIGHT_MODE_POSITION, 'Latitude', text, 'Enter −90 to 90'] as const),
    ...['', '180.01', '-181'].map((text) => [FLIGHT_MODE_POSITION, 'Longitude', text, 'Enter −180 to 180'] as const),
    ...['', 'abc', 'Infinity'].map((text) => [FLIGHT_MODE_POSITION, 'Altitude', text, 'Enter a number'] as const),
    ...['', '360.5', '-361'].map((text) => [FLIGHT_MODE_POSITION, 'Heading', text, 'Enter −360 to 360'] as const),
  ])('in mode %i never applies %s = %j and says what it takes', async (mode, label, text, error) => {
    await renderRunning(false, run(mode));
    type(field(label), text);
    press(field(label), 'Enter');
    expect(live().events).toEqual([]);
    expect(document.getElementById(field(label).getAttribute('aria-describedby') ?? '')?.textContent).toBe(`✗${error}`);
  });

  it('shows a latitude and longitude to ten digits and logs nothing for one unchanged at that', async () => {
    await renderRunning(false, run(FLIGHT_MODE_POSITION, { latitudeRad: 52.213212345678 * RAD, longitudeRad: 20.993612345678 * RAD }));
    expect([field('Latitude').value, field('Longitude').value]).toEqual(['52.21321235', '20.99361235']);
    // Typed differently from what the field shows, so the change registers.
    type(field('Longitude'), '20.993612350');
    press(field('Longitude'), 'Enter');
    expect(live().events).toEqual([]);
    expect(field('Longitude').value).toBe('20.99361235');
  });

  it('switches mode at the next tick, held or not, and shows the new mode’s fields', async () => {
    await renderRunning(false, run(FLIGHT_MODE_ANGLE));
    fireEvent.click(radio('Mission'));
    expect(live().events).toEqual([{ tick: 5, event: { kind: 'setpoint', target: { ...placed, mode: FLIGHT_MODE_MISSION } } }]);
    expect([radio('Mission').checked, radio('Angle').checked]).toEqual([true, false]);
    expect(shownFields()).toEqual(['Throttle']);
    fireEvent.click(radio('Altitude'));
    expect(live().target).toEqual({ ...placed, mode: FLIGHT_MODE_ALTITUDE });
  });

  // Aligned and released, in ALTITUDE at a throttle the collective is nowhere near.
  async function renderFlying(base = scenario) {
    await renderRunning(false, { ...base, target: { ...placed, mode: FLIGHT_MODE_ALTITUDE, throttle: 0.9 } });
    act(() => live().step(Math.round(1 / scenario.controlDtS)));
    const last = live().samples.at(-1)!;
    expect([last.held, last.output.flags & FLIGHT_FLAG_UNALIGNED]).toEqual([false, 0]);
    return last.output.collective;
  }

  it('fills the throttle with the last collective on switching to Angle, so the motors do not step', async () => {
    const collective = await renderFlying();
    expect(collective).not.toBeCloseTo(0.9, 2);
    fireEvent.click(radio('Angle'));
    expect(live().target).toEqual({ ...placed, mode: FLIGHT_MODE_ANGLE, throttle: collective });
    expect(field('Throttle').value).toBe(String(Number(collective.toPrecision(6))));
    act(() => live().step(1));
    expect(live().samples.at(-1)?.output.collective).toBe(collective);
  });

  it('keeps the throttle on switching to Angle before the core aligns, its motors off till then', async () => {
    await renderRunning(false, run(FLIGHT_MODE_MISSION));
    expect(live().samples.at(-1)!.output.flags & FLIGHT_FLAG_UNALIGNED).toBe(FLIGHT_FLAG_UNALIGNED);
    fireEvent.click(radio('Angle'));
    expect(live().target).toEqual({ ...placed, mode: FLIGHT_MODE_ANGLE });
  });

  it('enters Position where the core estimates the quad is, from the latest output', async () => {
    await renderFlying(quadSquareMission);
    const { target, samples } = live();
    const { output } = samples.at(-1)!;
    fireEvent.click(radio('Position'));
    expect(live().target).toEqual(enterMode(target, FLIGHT_MODE_POSITION, output, quadSquareMission.origin));
    // Aligned, it has a heading at least, and the quad does not face west.
    expect(live().target.headingRad).not.toBeCloseTo(placed.headingRad, 1);
  });

  it('enters Position over the origin before the core has a position, the scenario having set no place', async () => {
    await renderRunning(false, quadSquareMission);
    expect([quadSquareMission.target.latitudeRad, quadSquareMission.target.longitudeRad]).toEqual([0, 0]);
    fireEvent.click(radio('Position'));
    const { latitudeRad, longitudeRad } = quadSquareMission.origin!;
    expect(live().target).toEqual({ ...quadSquareMission.target, mode: FLIGHT_MODE_POSITION, latitudeRad, longitudeRad });
  });
});
