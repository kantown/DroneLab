// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';

import { createFlightCore } from '@dronelab/flight-wasm';
import {
  createQuadRecording,
  createQuadSim,
  parseQuadRecording,
  quadRollRecovery,
  type QuadEventAt,
  type QuadRecording,
  type QuadReplayCheck,
} from '@dronelab/scenarios';
import { act, cleanup, renderHook } from '@testing-library/react';
import { afterEach, expect, it } from 'vitest';

import { useQuadSim } from '../src/useQuadSim';
import { useReplay } from '../src/useReplay';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const DEG = Math.PI / 180;

afterEach(cleanup);

// As read from a file: every parse returns fresh objects with the same content.
const reread = (recording: QuadRecording): QuadRecording => parseQuadRecording(JSON.parse(JSON.stringify(recording)));

async function recordingOf(schedule: QuadEventAt[]): Promise<QuadRecording> {
  const sim = createQuadSim(quadRollRecovery, await createFlightCore(wasm), schedule);
  while (!sim.done) sim.step();
  return reread(createQuadRecording(quadRollRecovery, sim));
}

// Both well after the release, so they push.
const kickAt = (tick: number, degS: number): QuadEventAt => ({
  tick,
  event: { kind: 'kick', deltaBodyRateRadS: { x: degS * DEG, y: -degS * DEG, z: 0 } },
});
const kickedEarly = await recordingOf([kickAt(500, 100)]);
const kickedLate = await recordingOf([kickAt(3000, -50)]);

// Wired as in App: the scenario comes from the replay, the initial one from quadRollRecovery.
async function renderReplay() {
  const core = await createFlightCore(wasm);
  const checks: (QuadReplayCheck | null)[] = [];
  const view = renderHook(
    ({ replay }: { replay: QuadRecording | null }) => {
      const { live } = useQuadSim(replay?.scenario ?? quadRollRecovery, core);
      const check = useReplay(live, replay);
      checks.push(check);
      return { live, check };
    },
    { initialProps: { replay: null as QuadRecording | null } },
  );
  const live = () => {
    const current = view.result.current.live;
    if (!current) throw new Error('no live sim');
    return current;
  };
  const finish = () => act(() => live().step(Number.POSITIVE_INFINITY));
  return { ...view, live, finish, checks };
}

it('checks nothing without a recording', async () => {
  const { result, finish } = await renderReplay();
  finish();
  expect(result.current.check).toBeNull();
});

it('restarts the run with the recorded events and compares it once done', async () => {
  const { result, rerender, live, finish } = await renderReplay();

  rerender({ replay: kickedEarly });
  expect(live().tick).toBe(0);
  act(() => live().step(501));
  expect(live().events).toEqual(kickedEarly.events);
  expect(result.current.check).toBeNull();

  finish();
  expect(result.current.check).toEqual({ matches: true });
});

it('never compares the recording with the run it replaced', async () => {
  const { result, rerender, finish, checks } = await renderReplay();
  finish();

  rerender({ replay: kickedEarly });
  finish();
  expect(result.current.check).toEqual({ matches: true });
  expect(checks.filter((check) => check && !check.matches)).toEqual([]);
});

it('replays every import of an identical scenario with that import’s events', async () => {
  const { result, rerender, live, finish } = await renderReplay();
  rerender({ replay: kickedEarly });
  finish();

  rerender({ replay: kickedLate });
  expect(live().tick).toBe(0);
  finish();
  expect(live().events).toEqual(kickedLate.events);
  expect(result.current.check).toEqual({ matches: true });

  const again = reread(kickedEarly);
  rerender({ replay: again });
  expect(live().tick).toBe(0);
  finish();
  expect(live().events).toEqual(kickedEarly.events);
  expect(result.current.check).toEqual({ matches: true });
});

it('reports where a replay that was kicked live left the recording', async () => {
  const { result, rerender, live, finish } = await renderReplay();
  rerender({ replay: kickedEarly });
  act(() => live().step(1000));
  act(() => live().apply({ kind: 'kick', deltaBodyRateRadS: { x: 0, y: 0, z: DEG } }));
  finish();

  expect(result.current.check).toMatchObject({ matches: false, tick: 1000 });
});

it('compares a version 1 file only on what version 1 recorded', async () => {
  // Slice 2's file, recorded by the M3 core; happy-dom's URL is not one node:fs takes.
  const file = await readFile(fileURLToPath(import.meta.url).replace(/apps\/web\/test\/[^/]+$/, 'packages/scenarios/test/quad-run-v1.json'), 'utf8');
  const m3 = parseQuadRecording(JSON.parse(file));
  const { result, rerender, finish } = await renderReplay();
  rerender({ replay: m3 });
  finish();
  expect(result.current.check).toEqual({ matches: true });
});
