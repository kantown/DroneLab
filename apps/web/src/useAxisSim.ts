import type { AxisFlightCore, AxisFlightParams } from '@dronelab/flight-wasm';
import type { ImuParams } from '@dronelab/sim-sensors';
import {
  createAxisSim,
  type AxisEvent,
  type AxisEventAt,
  type AxisSample,
  type AxisScenario,
  type AxisSim,
} from '@dronelab/scenarios';
import { useCallback, useEffect, useMemo, useRef, useState } from 'react';

interface Snapshot {
  samples: readonly AxisSample[];
  events: readonly AxisEventAt[];
  params: AxisFlightParams;
  imuParams: ImuParams;
  tick: number;
  done: boolean;
}

export interface LiveAxisSim extends Snapshot {
  // step and apply are stable across renders and always drive the current sim, so a loop holding an
  // old copy cannot step a sim that reset() replaced on the same core.
  step(ticks: number): void;
  apply(event: AxisEvent): void;
  // Throws if the sim rejects the schedule; the current run then carries on untouched.
  reset(schedule?: readonly AxisEventAt[]): void;
}

export interface AxisSimHook {
  live: LiveAxisSim | null;
  // Why the scenario could not start; live is null meanwhile.
  error: string | null;
}

// A new scenario or core starts a new run.
export function useAxisSim(scenario: AxisScenario, core: AxisFlightCore | null): AxisSimHook {
  const sim = useRef<AxisSim | null>(null);
  const [snapshot, setSnapshot] = useState<Snapshot | null>(null);
  const [error, setError] = useState<string | null>(null);

  const publish = useCallback(() => {
    const s = sim.current;
    setSnapshot(
      s && { samples: s.samples.slice(), events: s.events.slice(), params: s.params, imuParams: s.imuParams, tick: s.tick, done: s.done },
    );
  }, []);

  const reset = useCallback(
    (schedule?: readonly AxisEventAt[]) => {
      sim.current = core && createAxisSim(scenario, core, schedule);
      publish();
    },
    [scenario, core, publish],
  );

  const step = useCallback(
    (ticks: number) => {
      const s = sim.current;
      if (!s) return;
      for (let i = 0; i < ticks && !s.done; i++) s.step();
      publish();
    },
    [publish],
  );

  const apply = useCallback(
    (event: AxisEvent) => {
      sim.current?.apply(event);
      publish();
    },
    [publish],
  );

  useEffect(() => {
    try {
      reset();
      setError(null);
    } catch (e) {
      sim.current = null;
      publish();
      setError(String(e));
    }
  }, [reset, publish]);

  const live = useMemo(() => snapshot && { ...snapshot, step, apply, reset }, [snapshot, step, apply, reset]);
  return useMemo(() => ({ live, error }), [live, error]);
}
