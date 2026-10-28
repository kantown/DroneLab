import type { QuadEventAt } from '@dronelab/scenarios';
import { useEffect, useState } from 'react';

import { advanceClock } from './clock';
import type { LiveQuadSim } from './useQuadSim';

export interface TimelineControls {
  // False while there is no sim and once the run is done.
  playing: boolean;
  speed: number;
  togglePlay(): void;
  play(): void;
  // One controller tick; pauses first.
  step(): void;
  reset(): void;
  runToEnd(): void;
  setSpeed(speed: number): void;
}

// Plays from the moment a sim is live. Frames only decide how many ticks run between renders; the
// ticks themselves are the same at any speed.
// restartSchedule: what Reset hands the new run, e.g. the gains tuned in the run being reset.
export function useTimeline(
  live: LiveQuadSim | null,
  controlDtS: number,
  restartSchedule?: (live: LiveQuadSim) => readonly QuadEventAt[],
): TimelineControls & { pause(): void } {
  const [wantPlay, setWantPlay] = useState(true);
  // Run to end asked for every tick left: a board runs them a round trip at a time, shown as playing
  // so that Pause stops it, with no frame asking for fewer.
  const [toEnd, setToEnd] = useState(false);
  const [speed, setSpeed] = useState(1);
  // A halted run goes no further, as a finished one does.
  const done = live !== null && (live.done || live.halted !== undefined);
  const stepSim = live?.step;
  const playing = wantPlay && live !== null && !done;

  useEffect(() => {
    if (!done) return;
    setWantPlay(false);
    setToEnd(false);
  }, [done]);

  useEffect(() => {
    if (!playing || toEnd || !stepSim) return;
    let carry = 0;
    let last: number | undefined;
    let id = 0;
    const frame = (now: number) => {
      const advanced = advanceClock(carry, last === undefined ? 0 : (now - last) / 1000, speed, controlDtS);
      last = now;
      carry = advanced.carry;
      if (advanced.ticks > 0) stepSim(advanced.ticks);
      id = requestAnimationFrame(frame);
    };
    id = requestAnimationFrame(frame);
    return () => cancelAnimationFrame(id);
  }, [playing, toEnd, stepSim, speed, controlDtS]);

  // A board would otherwise run on through the ticks the last frame asked for.
  const pause = () => {
    setWantPlay(false);
    setToEnd(false);
    live?.step(0);
  };

  return {
    playing,
    speed,
    setSpeed,
    togglePlay() {
      if (done) return;
      if (playing) pause();
      else setWantPlay(true);
    },
    // Unlike togglePlay, also for a run about to be replaced, e.g. by an import.
    play() {
      setWantPlay(true);
      setToEnd(false);
    },
    pause,
    step() {
      setWantPlay(false);
      setToEnd(false);
      live?.step(1);
    },
    reset() {
      setWantPlay(false);
      setToEnd(false);
      live?.reset(restartSchedule?.(live));
    },
    runToEnd() {
      if (!live || done) return;
      setWantPlay(true);
      setToEnd(true);
      live.step(Number.POSITIVE_INFINITY);
    },
  };
}
