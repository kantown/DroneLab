import type { FlightCore, FlightParams } from '@dronelab/flight-wasm';
import type { BaroParams, GpsParams, ImuParams, MagParams } from '@dronelab/sim-sensors';
import {
  createQuadSim,
  type QuadEvent,
  type QuadEventAt,
  type QuadSample,
  type QuadScenario,
  type QuadSim,
  type QuadTarget,
  type QuadWaypoint,
} from '@dronelab/scenarios';
import { useCallback, useEffect, useMemo, useRef, useState } from 'react';

interface Snapshot {
  samples: readonly QuadSample[];
  events: readonly QuadEventAt[];
  params: FlightParams;
  imuParams: ImuParams;
  // Undefined for a sensor the scenario leaves out.
  gpsParams: GpsParams | undefined;
  baroParams: BaroParams | undefined;
  magParams: MagParams | undefined;
  target: QuadTarget;
  // The waypoints last loaded.
  mission: readonly QuadWaypoint[];
  // Whether the next tick reads the vehicle held.
  held: boolean;
  tick: number;
  done: boolean;
}

export interface LiveQuadSim extends Snapshot {
  // step and apply are stable across renders and always drive the current sim, so a loop holding an
  // old copy cannot step a sim that reset() replaced on the same core.
  step(ticks: number): void;
  apply(event: QuadEvent): void;
  // Without a schedule, the hook's. Throws if the sim rejects the schedule; the current run then
  // carries on untouched.
  reset(schedule?: readonly QuadEventAt[]): void;
}

export interface QuadSimHook {
  live: LiveQuadSim | null;
  // Why the scenario could not start; live is null meanwhile.
  error: string | null;
}

const NO_EVENTS: readonly QuadEventAt[] = [];

// A new scenario, schedule or core starts a new run, which plays the schedule.
export function useQuadSim(scenario: QuadScenario, core: FlightCore | null, schedule = NO_EVENTS): QuadSimHook {
  const sim = useRef<QuadSim | null>(null);
  const [snapshot, setSnapshot] = useState<Snapshot | null>(null);
  const [error, setError] = useState<string | null>(null);
  // Kept while the run adds none, so what is drawn from the events is not drawn again every step.
  const events = useRef<{ from: QuadSim | null; list: readonly QuadEventAt[] }>({ from: null, list: [] });

  const publish = useCallback(() => {
    const s = sim.current;
    if (s && (events.current.from !== s || events.current.list.length !== s.events.length)) {
      events.current = { from: s, list: s.events.slice() };
    }
    setSnapshot(
      s && {
        samples: s.samples.slice(),
        events: events.current.list,
        params: s.params,
        imuParams: s.imuParams,
        gpsParams: s.gpsParams,
        baroParams: s.baroParams,
        magParams: s.magParams,
        target: s.target,
        mission: s.mission,
        held: s.held,
        tick: s.tick,
        done: s.done,
      },
    );
  }, []);

  const reset = useCallback(
    (events = schedule) => {
      sim.current = core && createQuadSim(scenario, core, events);
      publish();
    },
    [scenario, core, schedule, publish],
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
    (event: QuadEvent) => {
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
