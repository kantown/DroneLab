// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createAxisFlightCore, type AxisFlightCore } from '@dronelab/flight-wasm';
import { rollRecovery, runAxisScenario, type AxisEvent, type AxisScenario } from '@dronelab/scenarios';
import { act, cleanup, renderHook } from '@testing-library/react';
import { afterEach, expect, it } from 'vitest';

import { useAxisSim } from '../src/useAxisSim';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const kick: AxisEvent = { kind: 'disturb', deltaRollRateRadS: 0.1 };
const lastTick = rollRecovery.durationS / rollRecovery.controlDtS;

afterEach(cleanup);

async function renderLive(scenario: AxisScenario = rollRecovery) {
  const core = await createAxisFlightCore(wasm);
  const view = renderHook(({ s, c }: { s: AxisScenario; c: AxisFlightCore | null }) => useAxisSim(s, c), {
    initialProps: { s: scenario, c: core },
  });
  const live = () => {
    const current = view.result.current.live;
    if (!current) throw new Error(`no live sim: ${view.result.current.error}`);
    return current;
  };
  return { ...view, core, live };
}

it('is null without a core and starts at tick 0 once one arrives', async () => {
  const core = await createAxisFlightCore(wasm);
  const view = renderHook(({ c }: { c: AxisFlightCore | null }) => useAxisSim(rollRecovery, c), {
    initialProps: { c: null as AxisFlightCore | null },
  });
  expect(view.result.current).toEqual({ live: null, error: null });

  view.rerender({ c: core });
  expect(view.result.current.live).toMatchObject({
    tick: 0,
    done: false,
    samples: [],
    events: [],
    params: rollRecovery.flight,
    imuParams: rollRecovery.imu.params,
  });
});

it('reports a scenario the sim rejects instead of throwing, and recovers on a valid one', async () => {
  const { result, rerender, core } = await renderLive({ ...rollRecovery, durationS: 10.0005 });
  expect(result.current).toEqual({ live: null, error: expect.stringMatching(/durationS \/ controlDtS must be a whole number/) });

  rerender({ s: rollRecovery, c: core });
  expect(result.current.error).toBeNull();
  expect(result.current.live?.tick).toBe(0);
});

it('throws on a rejected reset schedule and keeps the current run going', async () => {
  const { live } = await renderLive();
  act(() => live().step(5));
  const before = live().samples;

  expect(() => live().reset([{ tick: -1, event: kick }])).toThrow(/schedule\[0\]\.tick/);
  act(() => live().step(1));
  expect(live().tick).toBe(6);
  expect(live().samples.slice(0, 5)).toEqual(before);
});

it('steps up to the given number of ticks, publishing a new samples array each time', async () => {
  const { live } = await renderLive();
  const before = live().samples;

  act(() => live().step(3));
  expect(live().tick).toBe(3);
  expect(live().samples.map((s) => s.tS)).toEqual([0, 1, 2].map((k) => k * rollRecovery.controlDtS));
  expect(live().samples).not.toBe(before);

  act(() => live().step(Number.POSITIVE_INFINITY));
  expect(live()).toMatchObject({ tick: lastTick + 1, done: true });
  act(() => live().step(1));
  expect(live().samples).toHaveLength(lastTick + 1);
});

it('matches the batch run when stepped to the end', async () => {
  const { live } = await renderLive();
  act(() => live().step(Number.POSITIVE_INFINITY));
  expect(live().samples).toEqual(runAxisScenario(rollRecovery, await createAxisFlightCore(wasm)));
});

it('applies events to the live run and publishes them with the current params', async () => {
  const { live } = await renderLive();
  const flight = { ...rollRecovery.flight, roll: { ...rollRecovery.flight.roll, kp: 0.3 } };

  act(() => live().step(2));
  act(() => live().apply({ kind: 'params', flight }));
  act(() => live().apply(kick));

  expect(live().params).toEqual(flight);
  expect(live().events).toEqual([
    { tick: 2, event: { kind: 'params', flight } },
    { tick: 2, event: kick },
  ]);
  expect(() => live().apply({ kind: 'disturb', deltaRollRateRadS: Number.NaN })).toThrow(/finite/);
  expect(live().events).toHaveLength(2);
});

it('publishes the IMU params an imu event sets, and the scenario ones again after a reset', async () => {
  const { live } = await renderLive();
  const imu = { ...rollRecovery.imu.params, gyroSigmaRadS: 0.01 };
  act(() => live().apply({ kind: 'imu', params: imu }));
  expect(live().imuParams).toEqual(imu);
  act(() => live().reset());
  expect(live().imuParams).toEqual(rollRecovery.imu.params);
});

it('resets to tick 0 with an optional schedule, keeping step and apply stable', async () => {
  const { live } = await renderLive();
  const { step, apply } = live();
  act(() => live().step(5));
  act(() => live().apply(kick));

  act(() => live().reset());
  expect(live()).toMatchObject({ tick: 0, samples: [], events: [] });

  act(() => live().reset([{ tick: 0, event: kick }]));
  expect(live().events).toEqual([{ tick: 0, event: kick }]);

  // A step function captured before the resets drives the new run, not the replaced one.
  act(() => step(1));
  expect(live().samples[0]?.rollRateRadS).toBeCloseTo(rollRecovery.initial.rollRateRadS + 0.1, 6);
  expect(live().step).toBe(step);
  expect(live().apply).toBe(apply);
});

it('starts a new run when the scenario changes', async () => {
  const { live, rerender, core } = await renderLive();
  act(() => live().step(5));

  const kicked = { ...rollRecovery, initial: { rollRad: 0, rollRateRadS: 1 } };
  rerender({ s: kicked, c: core });
  expect(live().tick).toBe(0);
  act(() => live().step(1));
  expect(live().samples[0]).toMatchObject(kicked.initial);
});
