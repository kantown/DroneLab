// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createAxisFlightCore } from '@dronelab/flight-wasm';
import {
  createAxisRecording,
  createAxisSim,
  isReplayable,
  parseAxisRecording,
  rollRecovery,
  type AxisEventAt,
  type AxisRecording,
  type AxisReplayCheck,
} from '@dronelab/scenarios';
import { act, cleanup, renderHook } from '@testing-library/react';
import { afterEach, expect, it } from 'vitest';

import { useAxisSim } from '../src/useAxisSim';
import { useReplay } from '../src/useReplay';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const DEG = Math.PI / 180;

afterEach(cleanup);

// As read from a file: every parse returns fresh objects with the same content.
function reread(recording: AxisRecording): AxisRecording {
  const copy = parseAxisRecording(JSON.parse(JSON.stringify(recording)));
  if (!isReplayable(copy)) throw new Error(`version ${copy.version} is not replayable`);
  return copy;
}

async function recordingOf(schedule: AxisEventAt[]): Promise<AxisRecording> {
  const sim = createAxisSim(rollRecovery, await createAxisFlightCore(wasm), schedule);
  while (!sim.done) sim.step();
  return reread(createAxisRecording(rollRecovery, sim));
}

const kickAt = (tick: number, degS: number): AxisEventAt => ({
  tick,
  event: { kind: 'disturb', deltaRollRateRadS: degS * DEG },
});
const kickedEarly = await recordingOf([kickAt(500, 100)]);
const kickedLate = await recordingOf([kickAt(3000, -50)]);

// Wired as in App: the scenario comes from the replay, the initial one from rollRecovery.
async function renderReplay() {
  const core = await createAxisFlightCore(wasm);
  const checks: (AxisReplayCheck | null)[] = [];
  const view = renderHook(
    ({ replay }: { replay: AxisRecording | null }) => {
      const { live } = useAxisSim(replay?.scenario ?? rollRecovery, core);
      const check = useReplay(live, replay);
      checks.push(check);
      return { live, check };
    },
    { initialProps: { replay: null as AxisRecording | null } },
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
  act(() => live().step(100));
  act(() => live().apply({ kind: 'disturb', deltaRollRateRadS: DEG }));
  finish();

  expect(result.current.check).toMatchObject({ matches: false, tick: 100 });
});
