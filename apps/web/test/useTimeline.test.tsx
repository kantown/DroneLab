// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore, type FlightCore } from '@dronelab/flight-wasm';
import { quadRollRecovery, runQuadScenario } from '@dronelab/scenarios';
import { act, cleanup, renderHook } from '@testing-library/react';
import { useCallback } from 'react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { MAX_FRAME_S } from '../src/clock';
import { useQuadSim } from '../src/useQuadSim';
import { useTimeline } from '../src/useTimeline';
import { fakeFrames } from './frames';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const DT = quadRollRecovery.controlDtS;
const lastTick = quadRollRecovery.durationS / DT;

let frames: ReturnType<typeof fakeFrames>;

beforeEach(() => {
  frames = fakeFrames();
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
});

// Records every step(n) the timeline makes; useQuadSim copies the run once per call.
async function renderTimeline() {
  const core = await createFlightCore(wasm);
  const steps: number[] = [];
  const view = renderHook(() => {
    const { live } = useQuadSim(quadRollRecovery, core);
    const sim = live?.step;
    const step = useCallback(
      (ticks: number) => {
        steps.push(ticks);
        sim?.(ticks);
      },
      [sim],
    );
    return { live, timeline: useTimeline(live && { ...live, step }, DT) };
  });
  const live = () => {
    const current = view.result.current.live;
    if (!current) throw new Error('no live sim');
    return current;
  };
  return { ...view, steps, live, timeline: () => view.result.current.timeline };
}

it('waits for a sim, then plays at 1x from its first frame', async () => {
  const core = await createFlightCore(wasm);
  const view = renderHook(({ c }: { c: FlightCore | null }) => useTimeline(useQuadSim(quadRollRecovery, c).live, DT), {
    initialProps: { c: null as FlightCore | null },
  });
  expect(view.result.current).toMatchObject({ playing: false, speed: 1 });
  expect(frames.pending).toBe(0);

  view.rerender({ c: core });
  expect(view.result.current.playing).toBe(true);
  expect(frames.pending).toBe(1);
});

it('runs the ticks each frame makes due, carrying the fraction to the next frame', async () => {
  const { live } = await renderTimeline();

  frames.frame(16);
  expect(live().tick).toBe(0);
  frames.frame(20);
  expect(live().tick).toBe(10);
  frames.frame(3);
  expect(live().tick).toBe(11);
  frames.frame(3);
  expect(live().tick).toBe(13);
});

it('scales the ticks per frame by the speed and keeps playing across a change', async () => {
  const { live, timeline } = await renderTimeline();
  frames.frame(0);

  act(() => timeline().setSpeed(10));
  expect(timeline()).toMatchObject({ playing: true, speed: 10 });
  frames.frame(0);
  frames.frame(20);
  expect(live().tick).toBe(100);

  act(() => timeline().setSpeed(0.1));
  frames.frame(0);
  frames.frame(40);
  expect(live().tick).toBe(102);
});

it('counts a long gap between frames as one capped frame', async () => {
  const { live } = await renderTimeline();
  frames.frame(0);
  frames.frame(30_000);
  expect(live().tick).toBe(MAX_FRAME_S / DT);
});

it('steps the sim once per frame with every tick due, and not at all on a frame with none', async () => {
  const { steps, timeline } = await renderTimeline();
  act(() => timeline().setSpeed(10));
  frames.frame(0);
  frames.frame(100);
  frames.frame(0.1);
  frames.frame(16);
  expect(steps).toEqual([500, 80]);
});

it('stops by itself at the end and requests no more frames', async () => {
  const { live, timeline } = await renderTimeline();
  act(() => timeline().setSpeed(10));
  frames.frame(0);
  for (let i = 0; i < 20 && !live().done; i++) frames.frame(100);

  expect(live().done).toBe(true);
  expect(timeline().playing).toBe(false);
  expect(frames.pending).toBe(0);
});

it('stays paused when the run is restarted from elsewhere after it ended by itself', async () => {
  const { live, timeline } = await renderTimeline();
  act(() => timeline().setSpeed(10));
  frames.frame(0);
  while (!live().done) frames.frame(100);

  act(() => live().reset());
  expect(live().tick).toBe(0);
  expect(timeline().playing).toBe(false);
  expect(frames.pending).toBe(0);
});

it('plays the same run whatever the frame timing', async () => {
  const { live, timeline } = await renderTimeline();
  act(() => timeline().setSpeed(10));
  frames.frame(0);
  for (let i = 0; !live().done; i++) frames.frame([7, 100, 33, 1][i % 4] ?? 16);

  expect(live().samples).toEqual(runQuadScenario(quadRollRecovery, await createFlightCore(wasm)));
});

it('pauses and resumes the loop, counting no wall time while paused', async () => {
  const { live, timeline } = await renderTimeline();
  frames.frame(0);
  frames.frame(10);
  expect(live().tick).toBe(5);

  act(() => timeline().togglePlay());
  expect(timeline().playing).toBe(false);
  expect(frames.pending).toBe(0);

  act(() => timeline().togglePlay());
  expect(timeline().playing).toBe(true);
  frames.frame(5_000);
  expect(live().tick).toBe(5);
  frames.frame(10);
  expect(live().tick).toBe(10);
});

it('steps exactly one controller tick and pauses', async () => {
  const { live, timeline } = await renderTimeline();
  frames.frame(0);
  frames.frame(10);

  act(() => timeline().step());
  expect(live().tick).toBe(6);
  expect(live().samples.at(-1)?.tS).toBeCloseTo(5 * DT, 9);
  expect(timeline().playing).toBe(false);
  expect(frames.pending).toBe(0);

  act(() => timeline().step());
  expect(live().tick).toBe(7);
});

it('resets to tick 0, paused, keeping the speed', async () => {
  const { live, timeline } = await renderTimeline();
  act(() => timeline().setSpeed(2));
  frames.frame(0);
  frames.frame(10);

  act(() => timeline().reset());
  expect(live()).toMatchObject({ tick: 0, samples: [], events: [], done: false });
  expect(timeline()).toMatchObject({ playing: false, speed: 2 });
  expect(frames.pending).toBe(0);
});

it('runs to the end at once and stays stopped', async () => {
  const { live, timeline } = await renderTimeline();

  act(() => timeline().runToEnd());
  expect(live()).toMatchObject({ done: true, tick: lastTick + 1 });
  expect(timeline().playing).toBe(false);

  act(() => timeline().togglePlay());
  expect(timeline().playing).toBe(false);
  expect(frames.pending).toBe(0);
});

it('ignores Play once the run is done, so a restart from elsewhere stays paused', async () => {
  const { live, timeline } = await renderTimeline();
  act(() => timeline().runToEnd());
  act(() => timeline().togglePlay());

  act(() => live().reset());
  expect(timeline().playing).toBe(false);
  expect(frames.pending).toBe(0);
});

it('plays again after a reset from the end', async () => {
  const { live, timeline } = await renderTimeline();
  act(() => timeline().runToEnd());
  act(() => timeline().reset());

  act(() => timeline().togglePlay());
  frames.frame(0);
  frames.frame(10);
  expect(live().tick).toBe(5);
});

it('cancels the pending frame on unmount', async () => {
  const { unmount } = await renderTimeline();
  expect(frames.pending).toBe(1);
  unmount();
  expect(frames.pending).toBe(0);
});

it('hands Reset the schedule the caller builds from the run being reset', async () => {
  const core = await createFlightCore(wasm);
  const kick = { kind: 'kick' as const, deltaBodyRateRadS: { x: 0.1, y: 0, z: 0 } };
  const seen: number[] = [];
  const view = renderHook(() => {
    const { live } = useQuadSim(quadRollRecovery, core);
    return {
      live,
      timeline: useTimeline(live, DT, (from) => {
        seen.push(from.tick);
        return [{ tick: 0, event: kick }];
      }),
    };
  });
  act(() => view.result.current.timeline.step());
  act(() => view.result.current.timeline.step());

  act(() => view.result.current.timeline.reset());
  expect(seen).toEqual([2]);
  expect(view.result.current.live).toMatchObject({ tick: 0, events: [{ tick: 0, event: kick }] });
});

it('plays the next run when asked to after the end, and only once one is live', async () => {
  const { live, timeline } = await renderTimeline();
  act(() => timeline().runToEnd());

  act(() => timeline().play());
  expect(timeline().playing).toBe(false);
  act(() => live().reset());
  expect(timeline().playing).toBe(true);
  frames.frame(0);
  frames.frame(10);
  expect(live().tick).toBe(5);
});
