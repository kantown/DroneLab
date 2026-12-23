// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore, type FlightCore } from '@dronelab/flight-wasm';
import { quadRollRecovery, quadSquareMission, runQuadScenario, type QuadEvent, type QuadScenario } from '@dronelab/scenarios';
import { act, cleanup, renderHook } from '@testing-library/react';
import { afterEach, expect, it } from 'vitest';

import { useQuadSim } from '../src/useQuadSim';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const scenario = quadRollRecovery;
const kick: QuadEvent = { kind: 'kick', deltaBodyRateRadS: { x: 0.1, y: -0.2, z: 0.3 } };
const lastTick = scenario.durationS / scenario.controlDtS;

afterEach(cleanup);

async function renderLive(start: QuadScenario = scenario) {
  const core = await createFlightCore(wasm);
  const view = renderHook(({ s, c }: { s: QuadScenario; c: FlightCore | null }) => useQuadSim(s, c), {
    initialProps: { s: start, c: core },
  });
  const live = () => {
    const current = view.result.current.live;
    if (!current) throw new Error(`no live sim: ${view.result.current.error}`);
    return current;
  };
  return { ...view, core, live };
}

// Ticks until the core has aligned and the hand let go.
function stepToRelease(live: () => { held: boolean; step(ticks: number): void }) {
  while (live().held) act(() => live().step(1));
}

it('is null without a core and starts at tick 0, held, once one arrives', async () => {
  const core = await createFlightCore(wasm);
  const view = renderHook(({ c }: { c: FlightCore | null }) => useQuadSim(scenario, c), {
    initialProps: { c: null as FlightCore | null },
  });
  expect(view.result.current).toEqual({ live: null, error: null });

  view.rerender({ c: core });
  expect(view.result.current.live).toMatchObject({
    tick: 0,
    done: false,
    held: true,
    samples: [],
    events: [],
    params: scenario.flight,
    imuParams: scenario.imu.params,
    target: scenario.target,
  });
});

it('reports a scenario the sim rejects instead of throwing, and recovers on a valid one', async () => {
  const { result, rerender, core } = await renderLive({ ...scenario, durationS: 10.0005 });
  expect(result.current).toEqual({
    live: null,
    error: expect.stringMatching(/scenario\.durationS \/ scenario\.controlDtS must be a whole number/),
  });

  rerender({ s: scenario, c: core });
  expect(result.current.error).toBeNull();
  expect(result.current.live?.tick).toBe(0);
});

it('plays the schedule it is given from the start, and again on a reset given none', async () => {
  const core = await createFlightCore(wasm);
  const schedule = [{ tick: 3, event: kick }];
  const view = renderHook(() => useQuadSim(scenario, core, schedule));
  const live = () => view.result.current.live!;
  act(() => live().step(5));
  expect(live().events).toEqual(schedule);

  act(() => live().reset());
  expect(live().events).toEqual([]);
  act(() => live().step(5));
  expect(live().events).toEqual(schedule);

  act(() => live().reset([]));
  act(() => live().step(5));
  expect(live().events).toEqual([]);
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
  expect(live().samples.map((s) => s.tS)).toEqual([0, 1, 2].map((k) => k * scenario.controlDtS));
  expect(live().samples).not.toBe(before);

  act(() => live().step(Number.POSITIVE_INFINITY));
  expect(live()).toMatchObject({ tick: lastTick + 1, done: true });
  act(() => live().step(1));
  expect(live().samples).toHaveLength(lastTick + 1);
});

it('matches the batch run when stepped to the end', async () => {
  const { live } = await renderLive();
  act(() => live().step(Number.POSITIVE_INFINITY));
  expect(live().samples).toEqual(runQuadScenario(scenario, await createFlightCore(wasm)));
});

it('halts a run whose step throws, with its reason, and starts over on reset', async () => {
  const { live, core } = await renderLive();
  act(() => live().step(5));
  const update = core.update.bind(core);
  core.update = () => {
    throw new Error('angle must be finite, got NaN');
  };
  act(() => live().step(3));
  expect(live()).toMatchObject({ tick: 5, done: false, halted: 'angle must be finite, got NaN' });

  core.update = update;
  act(() => live().step(3));
  expect(live().tick).toBe(5);
  act(() => live().reset());
  act(() => live().step(3));
  expect(live()).toMatchObject({ tick: 3, halted: undefined });
});

it('publishes when the hand lets go', async () => {
  const { live } = await renderLive();
  stepToRelease(live);
  const released = live().tick;
  expect(live().samples.at(-1)?.held).toBe(true);

  act(() => live().step(1));
  expect(live().samples[released]?.held).toBe(false);
  // Aligned at the timeout at the latest, then held for releaseS.
  expect(released * scenario.controlDtS).toBeLessThanOrEqual(scenario.flight.attitude.alignTimeoutS + scenario.releaseS + 0.01);
});

it('applies events to the live run and publishes them with the current params and target', async () => {
  const { live } = await renderLive();
  const flight = { ...scenario.flight, rollRate: { ...scenario.flight.rollRate, kp: 0.1 } };
  const target = { ...scenario.target, pitchRad: 0.1 };

  act(() => live().step(2));
  act(() => live().apply({ kind: 'params', flight }));
  act(() => live().apply({ kind: 'setpoint', target }));
  act(() => live().apply(kick));

  expect(live()).toMatchObject({ params: flight, target });
  expect(live().events).toEqual([
    { tick: 2, event: { kind: 'params', flight } },
    { tick: 2, event: { kind: 'setpoint', target } },
    { tick: 2, event: kick },
  ]);
  expect(() => live().apply({ kind: 'kick', deltaBodyRateRadS: { x: Number.NaN, y: 0, z: 0 } })).toThrow(/finite/);
  expect(live().events).toHaveLength(3);
});

it('publishes the same events array while the run adds none, and a new one when it adds or restarts', async () => {
  const { live } = await renderLive();
  act(() => live().apply(kick));
  const events = live().events;
  act(() => live().step(3));
  expect(live().events).toBe(events);

  act(() => live().apply(kick));
  expect(live().events).toEqual([
    { tick: 0, event: kick },
    { tick: 3, event: kick },
  ]);
  const target = { ...scenario.target, yawRateRadS: 0.5 };
  const schedule = [
    { tick: 0, event: { kind: 'setpoint', target } },
    { tick: 0, event: kick },
  ] as const;
  act(() => live().reset(schedule));
  expect(live().events).toEqual(schedule);
});

it('publishes the IMU params an imu event sets, and the scenario ones again after a reset', async () => {
  const { live } = await renderLive();
  const imu = { ...scenario.imu.params, gyroSigmaRadS: 0.01 };
  act(() => live().apply({ kind: 'imu', params: imu }));
  expect(live().imuParams).toEqual(imu);
  act(() => live().reset());
  expect(live().imuParams).toEqual(scenario.imu.params);
});

it('publishes the navigation sensors’ params and the mission each event sets, none for a sensor left out', async () => {
  const { live, rerender, core } = await renderLive(quadSquareMission);
  const { gps, baro, mag, mission } = quadSquareMission;
  expect(live()).toMatchObject({ gpsParams: gps!.params, baroParams: baro!.params, magParams: mag!.params, mission });

  const changed = {
    gps: { ...gps!.params, outage: true },
    baro: { ...baro!.params, offsetPa: 30 },
    mag: { ...mag!.params, sigmaUt: 1 },
  };
  act(() => live().apply({ kind: 'gps', params: changed.gps }));
  act(() => live().apply({ kind: 'baro', params: changed.baro }));
  act(() => live().apply({ kind: 'mag', params: changed.mag }));
  act(() => live().apply({ kind: 'mission', waypoints: mission!.slice(1), current: 0 }));
  expect(live()).toMatchObject({ gpsParams: changed.gps, baroParams: changed.baro, magParams: changed.mag, mission: mission!.slice(1) });

  rerender({ s: scenario, c: core });
  expect(live()).toMatchObject({ gpsParams: undefined, baroParams: undefined, magParams: undefined, mission: [] });
});

it('resets to tick 0 with an optional schedule, keeping step and apply stable', async () => {
  const { live } = await renderLive();
  const { step, apply } = live();
  stepToRelease(live);
  act(() => live().apply(kick));

  act(() => live().reset());
  expect(live()).toMatchObject({ tick: 0, held: true, samples: [], events: [], target: scenario.target });

  const target = { ...scenario.target, yawRateRadS: 0.5 };
  act(() => live().reset([{ tick: 0, event: { kind: 'setpoint', target } }]));
  expect(live().events).toEqual([{ tick: 0, event: { kind: 'setpoint', target } }]);

  // A step function captured before the resets drives the new run, not the replaced one.
  act(() => step(1));
  expect(live().samples[0]?.target).toEqual(target);
  expect(live().step).toBe(step);
  expect(live().apply).toBe(apply);
});

it('starts a new run when the scenario changes', async () => {
  const { live, rerender, core } = await renderLive();
  act(() => live().step(5));

  const moved = { ...scenario, initial: { ...scenario.initial, positionM: { x: 1, y: 2, z: -3 } } };
  rerender({ s: moved, c: core });
  expect(live().tick).toBe(0);
  act(() => live().step(1));
  expect(live().samples[0]?.positionM).toEqual(moved.initial.positionM);
});
