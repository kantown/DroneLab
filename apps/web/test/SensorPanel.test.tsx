// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore, type FlightCore } from '@dronelab/flight-wasm';
import { quadSquareMission, type QuadScenario } from '@dronelab/scenarios';
import { act, cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { keepTunedSensors, SensorPanel } from '../src/SensorPanel';
import { useQuadSim, type LiveQuadSim } from '../src/useQuadSim';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
// Some of everything, so a field that drops the others shows.
const scenario: QuadScenario = {
  ...quadSquareMission,
  gps: { seed: 1, params: { positionSigmaM: 1.5, driftSigmaM: 2, driftTimeS: 60, velocitySigmaMS: 0.1, outage: false } },
  baro: { seed: 2, params: { sigmaPa: 1.2, offsetPa: -30, outage: false } },
  mag: { seed: 3, params: { sigmaUt: 0.3, offsetUt: { x: 4, y: -5, z: 6 }, outage: false } },
};
const { gps, baro, mag } = { gps: scenario.gps!.params, baro: scenario.baro!.params, mag: scenario.mag!.params };

let current: LiveQuadSim | null = null;
const live = () => {
  if (!current) throw new Error('no live sim');
  return current;
};

function Panel({ core, run, replaying }: { core: FlightCore; run: QuadScenario; replaying?: boolean }) {
  current = useQuadSim(run, core).live;
  return current && <SensorPanel live={current} scenario={run} replaying={replaying} />;
}

afterEach(() => {
  cleanup();
  vi.restoreAllMocks();
  current = null;
});

const group = (name: string) => within(screen.getByRole('group', { name }));
const field = (sensor: string, label: string) => group(sensor).getByLabelText<HTMLInputElement>(new RegExp(`^${label} `));
const outage = (sensor: string) => screen.getByRole<HTMLInputElement>('checkbox', { name: `${sensor} outage` });
const type = (input: HTMLInputElement, text: string) => fireEvent.change(input, { target: { value: text } });
const press = (input: HTMLInputElement, key: string) => fireEvent.keyDown(input, { key });
const button = (name: string) => screen.getByRole<HTMLButtonElement>('button', { name });
const FIELDS = [
  ['GPS', 'Position σ', 'm', '1.5'],
  ['GPS', 'Drift σ', 'm', '2'],
  ['GPS', 'Drift time', 's', '60'],
  ['GPS', 'Velocity σ', 'm/s', '0.1'],
  ['Barometer', 'Pressure σ', 'Pa', '1.2'],
  ['Barometer', 'Offset', 'Pa', '-30'],
  ['Magnetometer', 'Field σ', 'µT', '0.3'],
  ['Magnetometer', 'Hard iron x', 'µT', '4'],
  ['Magnetometer', 'Hard iron y', 'µT', '-5'],
  ['Magnetometer', 'Hard iron z', 'µT', '6'],
] as const;

// A run in progress: ticks 0..4 have run, tick 5 is next. The quad is still held.
async function renderRunning(run = scenario, replaying?: boolean) {
  render(<Panel core={await createFlightCore(wasm)} run={run} replaying={replaying} />);
  act(() => live().step(5));
}

it("shows the run's sensors in the units their datasheets quote, with the units on the labels", async () => {
  await renderRunning();
  expect(FIELDS.map(([sensor, label]) => field(sensor, label).value)).toEqual(FIELDS.map(([, , , value]) => value));
  for (const [sensor, label, unit] of FIELDS) expect(group(sensor).getByLabelText(`${label} ${unit}`)).toBe(field(sensor, label));
  expect(['GPS', 'Barometer', 'Magnetometer'].map((sensor) => outage(sensor).checked)).toEqual([false, false, false]);
});

it.each([
  ['GPS', 'Position σ', '0', { kind: 'gps', params: { ...gps, positionSigmaM: 0 } }],
  ['GPS', 'Drift σ', '3.5', { kind: 'gps', params: { ...gps, driftSigmaM: 3.5 } }],
  ['GPS', 'Drift time', '0.5', { kind: 'gps', params: { ...gps, driftTimeS: 0.5 } }],
  ['GPS', 'Velocity σ', '0.25', { kind: 'gps', params: { ...gps, velocitySigmaMS: 0.25 } }],
  ['Barometer', 'Pressure σ', '3', { kind: 'baro', params: { ...baro, sigmaPa: 3 } }],
  ['Barometer', 'Offset', '120', { kind: 'baro', params: { ...baro, offsetPa: 120 } }],
  ['Magnetometer', 'Field σ', '1', { kind: 'mag', params: { ...mag, sigmaUt: 1 } }],
  ['Magnetometer', 'Hard iron x', '-40', { kind: 'mag', params: { ...mag, offsetUt: { x: -40, y: -5, z: 6 } } }],
  ['Magnetometer', 'Hard iron y', '7', { kind: 'mag', params: { ...mag, offsetUt: { x: 4, y: 7, z: 6 } } }],
  ['Magnetometer', 'Hard iron z', '0', { kind: 'mag', params: { ...mag, offsetUt: { x: 4, y: -5, z: 0 } } }],
] as const)('sets the %s %s to %s on Enter at the next controller tick, keeping the rest', async (sensor, label, text, event) => {
  await renderRunning();
  type(field(sensor, label), text);
  press(field(sensor, label), 'Enter');
  expect(live().events).toEqual([{ tick: 5, event }]);
  expect(live()[`${event.kind}Params`]).toEqual(event.params);
  expect(field(sensor, label).value).toBe(text);
});

it.each([
  ...['', '-1', 'abc'].map((text) => ['GPS', 'Position σ', text, 'Enter a number ≥ 0'] as const),
  ...['0', '-2', ''].map((text) => ['GPS', 'Drift time', text, 'Enter a number > 0'] as const),
  ...['-0.1'].map((text) => ['Barometer', 'Pressure σ', text, 'Enter a number ≥ 0'] as const),
  ...['abc', '1e39'].map((text) => ['Barometer', 'Offset', text, 'Enter a number'] as const),
  ...['', 'x'].map((text) => ['Magnetometer', 'Hard iron z', text, 'Enter a number'] as const),
])('never applies the %s %s = %j and says what it takes', async (sensor, label, text, error) => {
  await renderRunning();
  type(field(sensor, label), text);
  press(field(sensor, label), 'Enter');
  fireEvent.blur(field(sensor, label));
  expect(live().events).toEqual([]);
  expect(document.getElementById(field(sensor, label).getAttribute('aria-describedby') ?? '')?.textContent).toBe(`✗${error}`);
});

it('turns an outage on and off at the next tick', async () => {
  await renderRunning();
  fireEvent.click(outage('GPS'));
  expect(live().gpsParams).toEqual({ ...gps, outage: true });
  expect(outage('GPS').checked).toBe(true);
  fireEvent.click(outage('Barometer'));
  fireEvent.click(outage('Magnetometer'));
  act(() => live().step(1));
  fireEvent.click(outage('GPS'));
  expect(live().events).toEqual([
    { tick: 5, event: { kind: 'gps', params: { ...gps, outage: true } } },
    { tick: 5, event: { kind: 'baro', params: { ...baro, outage: true } } },
    { tick: 5, event: { kind: 'mag', params: { ...mag, outage: true } } },
    { tick: 6, event: { kind: 'gps', params: gps } },
  ]);
});

it("restores the scenario's sensors, those changed alone, and offers it only once one differs", async () => {
  await renderRunning();
  expect(button('Scenario sensors').disabled).toBe(true);
  fireEvent.click(outage('GPS'));
  type(field('Magnetometer', 'Field σ'), '2');
  press(field('Magnetometer', 'Field σ'), 'Enter');
  expect(button('Scenario sensors').disabled).toBe(false);

  fireEvent.click(button('Scenario sensors'));
  expect(live().events.slice(2)).toEqual([
    { tick: 5, event: { kind: 'gps', params: gps } },
    { tick: 5, event: { kind: 'mag', params: mag } },
  ]);
  expect([live().gpsParams, live().baroParams, live().magParams]).toEqual([gps, baro, mag]);
  expect(button('Scenario sensors').disabled).toBe(true);
});

it('shows only the sensors the scenario has', async () => {
  await renderRunning({ ...scenario, gps: undefined, mag: undefined });
  expect(screen.queryByRole('group', { name: 'GPS' })).toBeNull();
  expect(screen.queryByRole('group', { name: 'Magnetometer' })).toBeNull();
  expect(field('Barometer', 'Offset').value).toBe('-30');
  fireEvent.click(outage('Barometer'));
  fireEvent.click(button('Scenario sensors'));
  expect(live().baroParams).toEqual(baro);
});

it('disables the sensors once the run is done and says what Reset does', async () => {
  await renderRunning();
  act(() => live().step(Number.POSITIVE_INFINITY));
  const controls = [...FIELDS.map(([sensor, label]) => field(sensor, label)), outage('GPS'), outage('Barometer'), outage('Magnetometer')];
  expect([...controls, button('Scenario sensors')].every((el) => el.disabled)).toBe(true);
  expect(screen.getByText('The run has ended; Reset starts over with these sensors.')).toBeTruthy();
});

it('says Reset replays the recorded sensors once a replay has ended', async () => {
  await renderRunning(scenario, true);
  act(() => live().step(Number.POSITIVE_INFINITY));
  expect(screen.getByText('The run has ended; Reset replays the recorded sensors too.')).toBeTruthy();
});

it('drops a change committed in the gap between the last tick and the render that disables the controls', async () => {
  await renderRunning();
  const stale: LiveQuadSim = {
    ...live(),
    gpsParams: { ...gps, outage: true },
    apply: () => {
      throw new Error('the run ended');
    },
  };
  cleanup();
  render(<SensorPanel live={stale} scenario={scenario} />);
  expect(() => fireEvent.click(outage('GPS'))).not.toThrow();
  expect(() => fireEvent.click(button('Scenario sensors'))).not.toThrow();
});

describe('keepTunedSensors', () => {
  it('keeps nothing while every sensor is the scenario’s', async () => {
    await renderRunning();
    expect(keepTunedSensors(live(), scenario)).toEqual([]);
  });

  it('keeps each sensor changed, from tick 0', async () => {
    await renderRunning();
    fireEvent.click(outage('Magnetometer'));
    type(field('GPS', 'Drift σ'), '9');
    press(field('GPS', 'Drift σ'), 'Enter');
    expect(keepTunedSensors(live(), scenario)).toEqual([
      { tick: 0, event: { kind: 'gps', params: { ...gps, driftSigmaM: 9 } } },
      { tick: 0, event: { kind: 'mag', params: { ...mag, outage: true } } },
    ]);
    fireEvent.click(outage('Barometer'));
    expect(keepTunedSensors(live(), scenario).map((e) => e.event.kind)).toEqual(['gps', 'baro', 'mag']);
  });

  it('keeps no sensor the schedule had set by the run’s tick, which Reset plays again', async () => {
    await renderRunning();
    fireEvent.click(outage('Magnetometer'));
    const lost = { kind: 'mag' as const, params: { ...mag, outage: true } };
    // Five steps in, the sim has reached tick 5 and played its events.
    expect(keepTunedSensors(live(), scenario, [{ tick: 5, event: lost }])).toEqual([]);
    expect(keepTunedSensors(live(), scenario, [{ tick: 6, event: lost }])).toEqual([{ tick: 0, event: lost }]);
    const elsewhere = [
      { tick: 5, event: { kind: 'gps' as const, params: { ...gps, outage: true } } },
      { tick: 5, event: { kind: 'baro' as const, params: { ...baro, outage: true } } },
    ];
    expect(keepTunedSensors(live(), scenario, elsewhere)).toEqual([
      { tick: 0, event: { kind: 'gps', params: gps } },
      { tick: 0, event: { kind: 'baro', params: baro } },
      { tick: 0, event: lost },
    ]);
  });
});
