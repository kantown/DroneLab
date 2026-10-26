// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { CORE_PLATFORM_WASM, createFlightCore } from '@dronelab/flight-wasm';
import { createQuadSim, quadRunToLog, quadSquareMission } from '@dronelab/scenarios';
import { readLog } from '@dronelab/telemetry';
import { act, cleanup, renderHook } from '@testing-library/react';
import { afterEach, expect, it, vi } from 'vitest';

import { logRunOf } from '../src/logRun';
import { useLogPlayback } from '../src/useLogPlayback';
import { fakeFrames } from './frames';
import { sampleTickView } from './sampleTickView';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
});

it('plays a live run’s log back as the TickViews its samples adapt to', async () => {
  fakeFrames();
  const scenario = { ...quadSquareMission, durationS: 4 };
  const sim = createQuadSim(scenario, await createFlightCore(wasm));
  while (!sim.done) sim.step();
  const bytes = quadRunToLog({ scenario, events: sim.events, samples: sim.samples, coreId: 1, sourceId: 2, platform: CORE_PLATFORM_WASM, simId: 3 });
  const read = readLog(bytes);
  if (!read.ok) throw new Error(read.reason);
  const run = logRunOf({ fileName: 'square.dlog', model: read.model, report: read.report });
  const { result } = renderHook(() => useLogPlayback(run));
  act(() => result.current!.runToEnd());

  const ticks = result.current!.ticks();
  expect(ticks).toHaveLength(sim.samples.length);
  for (let tick = 0; tick < sim.samples.length; tick += 37) {
    expect(ticks[tick]).toEqual(sampleTickView(sim.samples[tick]!, tick, scenario.controlDtS));
  }
  expect(ticks.at(-1)).toEqual(sampleTickView(sim.samples.at(-1)!, sim.samples.length - 1, scenario.controlDtS));
});
