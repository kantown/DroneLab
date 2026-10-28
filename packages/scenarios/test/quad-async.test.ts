import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore, type CorePlatform, type FlightCore } from '@dronelab/flight-wasm';
import { readLog, replayOpenLoop } from '@dronelab/telemetry';
import { describe, expect, it } from 'vitest';

import { createQuadSim, quadHover, quadRunToLog, quadSquareMission, runQuadScenario, runQuadScenarioAsync, type AsyncFlightCore, type QuadEvent } from '../src/index';
import { quadRecordingCore, quadScenario } from './quad-fixtures';
import { editedRun, KICK_RAD_S, tickAt } from './quad-suite';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));

// The WASM core answering each update a microtask later, as a board answers over its link.
function promised(core: FlightCore): AsyncFlightCore {
  return {
    setParams: (params) => core.setParams(params),
    reset: () => core.reset(),
    loadMission: (waypoints, current) => core.loadMission(waypoints, current),
    update: async (sensors, target, dt) => core.update(sensors, target, dt),
    coreId: core.coreId,
    sourceId: core.sourceId,
    platform: core.platform,
  };
}

// The first paths where the two differ under Object.is, which tells -0 from 0.
function differences(a: unknown, b: unknown, path = '', found: string[] = []): string[] {
  if (found.length >= 10) return found;
  if (typeof a === 'object' && a !== null && typeof b === 'object' && b !== null) {
    const [x, y] = [a as Record<string, unknown>, b as Record<string, unknown>];
    for (const key of new Set([...Object.keys(x), ...Object.keys(y)])) differences(x[key], y[key], `${path}.${key}`, found);
  } else if (!Object.is(a, b)) found.push(`${path}: ${String(a)} vs ${String(b)}`);
  return found;
}

describe('the tick in two halves', () => {
  it('runs on an asynchronous core exactly as on the synchronous one, under every kind of event', async () => {
    const schedule = editedRun(await createFlightCore(wasm)).events;
    const expected = runQuadScenario(quadSquareMission, await createFlightCore(wasm), schedule);
    const actual = await runQuadScenarioAsync(quadSquareMission, promised(await createFlightCore(wasm)), schedule);
    expect(actual.length).toBe(expected.length);
    expect(differences(actual, expected)).toEqual([]);
  });

  it('reads the sensors once a tick, however often sense() is called', async () => {
    const once = createQuadSim(quadSquareMission, await createFlightCore(wasm));
    const core = await createFlightCore(wasm);
    const twice = createQuadSim(quadSquareMission, core);
    // Every navigation sensor reads several times in 200 ticks.
    for (let tick = 0; tick < 200; tick++) {
      once.step();
      const call = twice.sense();
      expect(twice.sense()).toBe(call);
      twice.advance(core.update(call.sensors, call.target, call.dtS));
    }
    expect(differences(twice.samples, once.samples)).toEqual([]);
  });

  it('takes a gain change and a kick made while an update is out at the next tick, where a replay finds them', async () => {
    const core = await createFlightCore(wasm);
    const sim = createQuadSim(quadHover, core);
    const k = tickAt(5);
    while (sim.tick < k) sim.step();
    expect(sim.held).toBe(false);

    const call = sim.sense();
    const retune: QuadEvent = { kind: 'params', flight: { ...quadHover.flight, angleKp: 1.5 * quadHover.flight.angleKp } };
    sim.apply(retune);
    sim.apply({ kind: 'kick', deltaBodyRateRadS: KICK_RAD_S });
    expect(sim.events).toEqual([]);
    sim.advance(core.update(call.sensors, call.target, call.dtS));
    expect(sim.events.map(({ tick, event }) => [tick, event.kind])).toEqual([
      [k + 1, 'params'],
      [k + 1, 'kick'],
    ]);
    while (!sim.done) sim.step();

    expect(differences(runQuadScenario(quadHover, await createFlightCore(wasm), sim.events), sim.samples)).toEqual([]);
    const ids = { coreId: core.coreId, sourceId: core.sourceId, platform: core.platform as CorePlatform, simId: 1 };
    const log = readLog(quadRunToLog({ scenario: quadHover, events: sim.events, samples: sim.samples, ...ids }));
    if (!log.ok) throw new Error(log.reason);
    const { verdict } = await replayOpenLoop(log.model, await createFlightCore(wasm)).run();
    expect(verdict).toEqual({ kind: 'match', ticks: sim.samples.length });
  });

  it("refuses an event made while the last tick's update is out: there is no next tick to take it", () => {
    const sim = createQuadSim(quadScenario, quadRecordingCore().core);
    while (sim.tick < 10) sim.step();
    sim.sense();
    expect(() => sim.apply({ kind: 'kick', deltaBodyRateRadS: KICK_RAD_S })).toThrow('the run ends with tick 10, whose update is out');
  });

  it("applies a live edit made mid-tick after the next tick's scheduled events, so the live edit wins", () => {
    const retune = (angleKp: number): QuadEvent => ({ kind: 'params', flight: { ...quadScenario.flight, angleKp } });
    const recording = quadRecordingCore();
    const sim = createQuadSim(quadScenario, recording.core, [{ tick: 4, event: retune(2) }]);
    while (sim.tick < 3) sim.step();
    const call = sim.sense();
    sim.apply(retune(3));
    sim.advance(recording.core.update(call.sensors, call.target, call.dtS));
    expect(recording.params()?.angleKp).toBe(3);
    expect(sim.events.map(({ tick, event }) => [tick, event.kind === 'params' && event.flight.angleKp])).toEqual([
      [4, 2],
      [4, 3],
    ]);
  });
});
