import type { FlightCore, FlightParams } from '@dronelab/flight-wasm';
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
  params: FlightParams;
  tick: number;
  done: boolean;
}

export interface LiveAxisSim extends Snapshot {
  // step and apply are stable across renders and always drive the current sim, so a loop holding an
  // old copy cannot step a sim that reset() replaced on the same core.
  step(ticks: number): void;
  apply(event: AxisEvent): void;
  reset(schedule?: readonly AxisEventAt[]): void;
}

// A new scenario or core starts a new run.
export function useAxisSim(scenario: AxisScenario, core: FlightCore | null): LiveAxisSim | null {
  const sim = useRef<AxisSim | null>(null);
  const [snapshot, setSnapshot] = useState<Snapshot | null>(null);

  const publish = useCallback(() => {
    const s = sim.current;
    setSnapshot(s && { samples: s.samples.slice(), events: s.events.slice(), params: s.params, tick: s.tick, done: s.done });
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

  useEffect(() => reset(), [reset]);

  return useMemo(() => snapshot && { ...snapshot, step, apply, reset }, [snapshot, step, apply, reset]);
}
