import { compareAxisSamples, type AxisRecording, type AxisReplayCheck } from '@dronelab/scenarios';
import { useEffect, useMemo, useState } from 'react';

import type { LiveAxisSim } from './useAxisSim';

// Replays `replay` on the live sim and compares the run with it once it is done; null until then.
// Call it right after useAxisSim(replay.scenario, ...) in the same component: that hook's effect starts
// the new scenario without a schedule, and this effect, running after it, restarts it with the
// recorded events. A child component's effect would run first and be overridden.
export function useReplay(live: LiveAxisSim | null, replay: AxisRecording | null): AxisReplayCheck | null {
  // Until the restart, live still holds the run the replay replaced.
  const [started, setStarted] = useState<AxisRecording | null>(null);
  const reset = live?.reset;

  useEffect(() => {
    if (!replay || !reset) return;
    reset(replay.events);
    setStarted(replay);
  }, [replay, reset]);

  const finished = live?.done ? live.samples : null;
  return useMemo(
    () => (replay && started === replay && finished ? compareAxisSamples(replay.samples, finished) : null),
    [replay, started, finished],
  );
}
