// @vitest-environment happy-dom
import { readLog, type TickView } from '@dronelab/telemetry';
import { act, cleanup, renderHook } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { MAX_FRAME_S } from '../src/clock';
import { logRunOf, type LogRun } from '../src/logRun';
import { useLogPlayback } from '../src/useLogPlayback';
import { fakeFrames } from './frames';
import { flightSamples, tickMessages, tickViews, writeLog } from './logs';

const TICKS = 300;
const views = tickViews(flightSamples(TICKS));

function logRun(bytes = writeLog(tickMessages(views)), fileName = 'flight.dlog'): LogRun {
  const read = readLog(bytes);
  if (!read.ok) throw new Error(read.reason);
  return logRunOf({ fileName, model: read.model, report: read.report });
}

let frames: ReturnType<typeof fakeFrames>;

beforeEach(() => {
  frames = fakeFrames();
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
});

function play(run: LogRun | null = logRun()) {
  const view = renderHook(({ r }: { r: LogRun | null }) => useLogPlayback(r), { initialProps: { r: run } });
  const playback = () => {
    const current = view.result.current;
    if (!current) throw new Error('no playback');
    return current;
  };
  return { ...view, playback };
}

// The ticks a straight play has delivered by the time.
const upTo = (timeS: number) => views.filter((view) => view.timeUs <= timeS * 1e6 + 1e-6);
const ticksOf = (list: readonly TickView[]) => list.map((view) => view.tick);

it('starts at the log’s first tick, playing', () => {
  const { playback } = play();
  expect(playback().timeS).toBe(0);
  expect(playback().ticks()).toEqual(upTo(0));
  expect(playback().playing).toBe(true);
  expect(playback().speed).toBe(1);
  expect(playback().done).toBe(false);
  expect(frames.pending).toBe(1);
});

it('plays at 1× on the frames’ clock, counting no time before the first frame', () => {
  const { playback } = play();
  frames.frame(500);
  expect(playback().timeS).toBe(0);
  frames.frame(20);
  expect(playback().timeS).toBeCloseTo(0.02, 9);
  expect(ticksOf(playback().ticks())).toEqual(ticksOf(upTo(0.02)));
  frames.frame(16);
  expect(playback().timeS).toBeCloseTo(0.036, 9);
  expect(playback().ticks()).toEqual(upTo(0.036));
});

it.each([
  [0.1, 0.002],
  [0.5, 0.01],
  [2, 0.04],
  [10, 0.2],
])('plays at %s×', (speed, after) => {
  const { playback } = play();
  frames.frame(16);
  act(() => playback().setSpeed(speed));
  expect(playback().speed).toBe(speed);
  frames.frame(16);
  frames.frame(20);
  expect(playback().timeS).toBeCloseTo(after, 9);
  expect(playback().ticks()).toEqual(upTo(after));
});

it(`counts at most ${MAX_FRAME_S} s of a long frame, as after a background tab`, () => {
  const { playback } = play();
  frames.frame(16);
  frames.frame(5000);
  expect(playback().timeS).toBeCloseTo(MAX_FRAME_S, 9);
});

it('counts a frame stamped before the last as no time', () => {
  const { playback } = play();
  frames.frame(16);
  frames.frame(20);
  frames.frame(-5);
  expect(playback().timeS).toBeCloseTo(0.02, 9);
  frames.frame(10);
  expect(playback().timeS).toBeCloseTo(0.03, 9);
});

it('times and scrubs a log from its start, which need not be at 0', () => {
  const late = views.map((view) => ({ ...view, timeUs: view.timeUs + 1_000_000 }));
  const { playback } = play(logRun(writeLog(tickMessages(late))));
  expect(playback().timeS).toBe(0);
  act(() => playback().seekPosition(50));
  expect(playback().timeS).toBeCloseTo(0.1, 9);
  expect(ticksOf(playback().ticks())).toEqual(ticksOf(upTo(0.1)));
});

it('stands still while paused, and goes on from there', () => {
  const { playback } = play();
  frames.frame(16);
  frames.frame(20);
  act(() => playback().togglePlay());
  expect(playback().playing).toBe(false);
  expect(frames.pending).toBe(0);
  frames.frame(100);
  expect(playback().timeS).toBeCloseTo(0.02, 9);

  act(() => playback().togglePlay());
  expect(playback().playing).toBe(true);
  frames.frame(16);
  frames.frame(10);
  expect(playback().timeS).toBeCloseTo(0.03, 9);
  expect(playback().ticks()).toEqual(upTo(0.03));
});

it('steps one tick at a time, paused', () => {
  const { playback } = play();
  act(() => playback().step());
  expect(playback().playing).toBe(false);
  expect(ticksOf(playback().ticks())).toEqual([0, 1]);
  act(() => playback().step());
  act(() => playback().step());
  expect(ticksOf(playback().ticks())).toEqual([0, 1, 2, 3]);
  expect(playback().timeS).toBe(0.006);
  expect(playback().ticks()).toEqual(upTo(0.006));
  expect(playback().samples.chart.map((sample) => sample.tS)).toEqual([0, 0.002, 0.004, 0.006]);
});

it('gives the same views scrubbed back and forth as a straight play', () => {
  const straight = play().playback;
  act(() => straight().seekPosition(200));
  const ticks = straight().ticks();
  const samples = straight().samples;
  cleanup();

  const { playback } = play();
  act(() => playback().seekPosition(250));
  act(() => playback().seekPosition(50));
  expect(playback().ticks()).toEqual(upTo(0.1));
  expect(playback().samples.chart).toHaveLength(51);
  act(() => playback().seekPosition(275));
  act(() => playback().seekPosition(125));
  act(() => playback().seekPosition(200));
  expect(playback().timeS).toBeCloseTo(0.4, 9);
  expect(playback().ticks()).toEqual(ticks);
  expect(playback().ticks()).toEqual(upTo(0.4));
  expect(playback().samples).toEqual(samples);
});

it('plays on from where it was scrubbed to', () => {
  const { playback } = play();
  frames.frame(16);
  act(() => playback().seekPosition(150));
  act(() => playback().seekPosition(50));
  frames.frame(16);
  frames.frame(20);
  expect(playback().timeS).toBeCloseTo(0.136, 9);
  expect(playback().ticks()).toEqual(upTo(0.136));
});

it('resets to the start, paused, and runs to the end, where it stops', () => {
  const { playback } = play();
  act(() => playback().runToEnd());
  expect(playback().ticks()).toEqual(views);
  expect(playback().done).toBe(true);
  expect(playback().playing).toBe(false);
  expect(playback().timeS).toBeCloseTo(0.598, 9);
  act(() => playback().togglePlay());
  expect(playback().playing).toBe(false);

  act(() => playback().reset());
  expect(playback().ticks()).toEqual(upTo(0));
  expect(playback().done).toBe(false);
  expect(playback().playing).toBe(false);
  act(() => playback().play());
  expect(playback().playing).toBe(true);
});

it('stops playing once it reaches the end, and stays stopped when scrubbed back', () => {
  const { playback } = play();
  frames.frame(16);
  for (let i = 0; i < 7; i++) frames.frame(100);
  expect(playback().done).toBe(true);
  expect(playback().playing).toBe(false);
  expect(frames.pending).toBe(0);
  act(() => playback().seekPosition(100));
  expect(playback().done).toBe(false);
  expect(playback().playing).toBe(false);
});

it('takes no play at the end, so a scrub back after one stays paused', () => {
  for (const press of ['togglePlay', 'play'] as const) {
    const { playback } = play();
    act(() => playback().runToEnd());
    act(() => playback()[press]());
    act(() => playback().seekPosition(100));
    expect(playback().playing).toBe(false);
    cleanup();
  }
});

it('never shows itself playing at the end, not even in the render that gets there', () => {
  const run = logRun();
  const shown: { playing: boolean; done: boolean }[] = [];
  renderHook(() => {
    const playback = useLogPlayback(run);
    if (playback) shown.push({ playing: playback.playing, done: playback.done });
  });
  frames.frame(16);
  for (let i = 0; i < 7; i++) frames.frame(100);
  expect(shown.at(-1)).toEqual({ playing: false, done: true });
  expect(shown.filter(({ playing, done }) => playing && done)).toEqual([]);
});

it('plays a new log from its start, and nothing without one', () => {
  const { playback, rerender, result } = play();
  act(() => playback().seekPosition(100));
  const other = logRun(writeLog(tickMessages(views.slice(0, 50))), 'other.dlog');
  rerender({ r: other });
  expect(playback().run).toBe(other);
  expect(playback().ticks()).toEqual(upTo(0));
  expect(playback().playing).toBe(true);

  rerender({ r: null });
  expect(result.current).toBeNull();
  expect(frames.pending).toBe(0);
});

it('resets to the start paused while it plays', () => {
  const { playback } = play();
  frames.frame(16);
  frames.frame(20);
  act(() => playback().reset());
  expect(playback().timeS).toBe(0);
  expect(playback().playing).toBe(false);
  expect(frames.pending).toBe(0);
});

it('plays a new log even when the last one was paused', () => {
  const { playback, rerender } = play();
  act(() => playback().togglePlay());
  expect(playback().playing).toBe(false);
  rerender({ r: logRun(writeLog(tickMessages(views.slice(0, 50))), 'other.dlog') });
  expect(playback().playing).toBe(true);
  expect(frames.pending).toBe(1);
});
