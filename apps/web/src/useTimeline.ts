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
  const [speed, setSpeed] = useState(1);
  // A halted run goes no further, as a finished one does.
  const done = live !== null && (live.done || live.halted !== undefined);
  const stepSim = live?.step;
  const playing = wantPlay && live !== null && !done;

  useEffect(() => {
    if (done) setWantPlay(false);
  }, [done]);

  useEffect(() => {
    if (!playing || !stepSim) return;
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
  }, [playing, stepSim, speed, controlDtS]);

  return {
    playing,
    speed,
    setSpeed,
    togglePlay() {
      if (!done) setWantPlay(!playing);
    },
    // Unlike togglePlay, also for a run about to be replaced, e.g. by an import.
    play() {
      setWantPlay(true);
    },
    pause() {
      setWantPlay(false);
    },
    step() {
      setWantPlay(false);
      live?.step(1);
    },
    reset() {
      setWantPlay(false);
      live?.reset(restartSchedule?.(live));
    },
    runToEnd() {
      setWantPlay(false);
      live?.step(Number.POSITIVE_INFINITY);
    },
  };
}
