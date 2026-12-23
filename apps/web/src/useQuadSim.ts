import type { FlightCore, FlightParams } from '@dronelab/flight-wasm';
import type { QuadParams, WindParams } from '@dronelab/physics';
import type { BaroParams, GpsParams, ImuParams, MagParams } from '@dronelab/sim-sensors';
import {
  createQuadSim,
  type AsyncFlightCore,
  type CoreControl,
  type QuadEvent,
  type QuadEventAt,
  type QuadSample,
  type QuadScenario,
  type QuadSim,
  type QuadSimHalves,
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
  // As the run flies it: the motor scales the last motors event set, and the air the last wind event.
  vehicle: QuadParams;
  windParams: WindParams;
  target: QuadTarget;
  // The waypoints last loaded.
  mission: readonly QuadWaypoint[];
  // Whether the next tick reads the vehicle held.
  held: boolean;
  tick: number;
  done: boolean;
  // Why the run stopped before its end; only Reset goes on from there.
  halted: string | undefined;
}

export interface LiveQuadSim extends Snapshot {
  // step and apply are stable across renders and always drive the current sim, so a loop holding an
  // old copy cannot step a sim that reset() replaced on the same core. On a board, step asks for
  // that many ticks from where the run is, replacing what was asked before.
  step(ticks: number): void;
  apply(event: QuadEvent): void;
  // Without a schedule, the hook's. Throws if the sim rejects the schedule; the current run then
  // carries on untouched.
  reset(schedule?: readonly QuadEventAt[]): void;
  halt(reason: string): void;
}

export interface QuadSimHook {
  live: LiveQuadSim | null;
  // Why the scenario could not start; live is null meanwhile.
  error: string | null;
}

// A flight core on a board, whose every update is a round trip (docs/milestones/m7.md, Web).
export interface BoardCore {
  board: AsyncFlightCore;
  // Why no update can go now, e.g. the board is not armed; undefined when one can.
  blocked(): string | undefined;
}

export type SimCore = FlightCore | BoardCore;

const onBoard = (core: SimCore): core is BoardCore => 'board' in core;

interface Run {
  sim: QuadSimHalves;
  board: BoardCore | undefined;
  // Sends the calls the run made while an older run's update was out.
  sendCalls(): void;
  // The ticks still asked for.
  owed: number;
  // Whether an update has gone out: a board that disarms after that cannot carry the run on.
  sent: boolean;
  halted: string | undefined;
}

const NO_EVENTS: readonly QuadEventAt[] = [];

const reasonOf = (error: unknown) => (error instanceof Error ? error.message : String(error));

// A board's calls, held until open(). An ERROR for one sent while an update is out would fail that
// update, whose output a new run drops, and the board would go on without it.
function heldCalls(board: AsyncFlightCore) {
  const held: (() => void)[] = [];
  let open = false;
  const send = (call: () => void) => (open ? call() : held.push(call));
  const core: CoreControl = {
    setParams: (params) => send(() => board.setParams(params)),
    reset: () => send(() => board.reset()),
    // The board's refusal fails the next update, as HilCore's does.
    loadMission: (waypoints, current) => {
      const items = [...waypoints];
      send(() => board.loadMission(items, current));
      return true;
    },
  };
  return {
    core,
    open() {
      open = true;
      for (const call of held.splice(0)) call();
    },
  };
}

// A new scenario, schedule or core starts a new run, which plays the schedule.
export function useQuadSim(scenario: QuadScenario, core: SimCore | null, schedule = NO_EVENTS): QuadSimHook {
  const run = useRef<Run | null>(null);
  const [snapshot, setSnapshot] = useState<Snapshot | null>(null);
  const [error, setError] = useState<string | null>(null);
  // Kept while the run adds none, so what is drawn from the events is not drawn again every step.
  const events = useRef<{ from: QuadSimHalves | null; list: readonly QuadEventAt[] }>({ from: null, list: [] });
  // A board takes one update at a time, so a new run's first waits for an old run's last.
  const updateOut = useRef(false);
  const publishDue = useRef<number | null>(null);

  const publish = useCallback(() => {
    const r = run.current;
    const s = r?.sim ?? null;
    if (s && (events.current.from !== s || events.current.list.length !== s.events.length)) {
      events.current = { from: s, list: s.events.slice() };
    }
    setSnapshot(
      r && {
        samples: r.sim.samples.slice(),
        events: events.current.list,
        params: r.sim.params,
        imuParams: r.sim.imuParams,
        gpsParams: r.sim.gpsParams,
        baroParams: r.sim.baroParams,
        magParams: r.sim.magParams,
        vehicle: r.sim.vehicle,
        windParams: r.sim.windParams,
        target: r.sim.target,
        mission: r.sim.mission,
        held: r.sim.held,
        tick: r.sim.tick,
        done: r.sim.done,
        halted: r.halted,
      },
    );
  }, []);

  // A board's run advances between frames: drawn once per frame, not once per tick.
  const publishSoon = useCallback(() => {
    if (publishDue.current !== null) return;
    publishDue.current = requestAnimationFrame(() => {
      publishDue.current = null;
      publish();
    });
  }, [publish]);

  useEffect(
    () => () => {
      if (publishDue.current !== null) cancelAnimationFrame(publishDue.current);
    },
    [],
  );

  const stop = useCallback(
    (r: Run, reason: string) => {
      if (r.halted !== undefined) return;
      r.halted = reason;
      r.owed = 0;
      if (run.current === r) publish();
    },
    [publish],
  );

  const pump = useCallback(
    function pump(): void {
      const r = run.current;
      if (!r?.board || updateOut.current || r.halted !== undefined) return;
      if (r.owed <= 0 || r.sim.done) {
        r.owed = 0;
        return;
      }
      const blocked = r.board.blocked();
      if (blocked !== undefined) {
        // Until its first update the run waits for Arm; after it the board's state is no longer the run's.
        if (r.sent) stop(r, blocked);
        else r.owed = 0;
        return;
      }
      let sensed;
      try {
        sensed = r.sim.sense();
      } catch (e) {
        return stop(r, reasonOf(e));
      }
      const { sensors, target, dtS } = sensed;
      updateOut.current = true;
      r.sent = true;
      const settled = () => {
        updateOut.current = false;
        run.current?.sendCalls();
      };
      r.board.board.update(sensors, target, dtS).then(
        (output) => {
          if (run.current === r && r.halted === undefined) {
            r.sim.advance(output);
            r.owed--;
            publishSoon();
          }
          settled();
          pump();
        },
        (reason: unknown) => {
          if (run.current === r) stop(r, reasonOf(reason));
          settled();
          pump();
        },
      );
    },
    [stop, publishSoon],
  );

  const reset = useCallback(
    (events = schedule) => {
      if (!core) run.current = null;
      else if (!onBoard(core)) run.current = { sim: createQuadSim(scenario, core, events), board: undefined, sendCalls: () => {}, owed: 0, sent: false, halted: undefined };
      else {
        // The run's PARAMS, RESET and mission go once an older run's update is out of the way.
        const calls = heldCalls(core.board);
        run.current = { sim: createQuadSim(scenario, calls.core, events), board: core, sendCalls: calls.open, owed: 0, sent: false, halted: undefined };
        if (!updateOut.current) calls.open();
      }
      publish();
    },
    [scenario, core, schedule, publish],
  );

  const step = useCallback(
    (ticks: number) => {
      const r = run.current;
      if (!r || r.halted !== undefined) return;
      if (r.board) {
        r.owed = ticks;
        return pump();
      }
      const s = r.sim as QuadSim;
      try {
        for (let i = 0; i < ticks && !s.done; i++) s.step();
      } catch (e) {
        // Thrown on, it would end the timeline's frames with the page still showing the run as playing.
        return stop(r, reasonOf(e));
      }
      publish();
    },
    [publish, pump, stop],
  );

  const apply = useCallback(
    (event: QuadEvent) => {
      run.current?.sim.apply(event);
      publish();
    },
    [publish],
  );

  const halt = useCallback(
    (reason: string) => {
      const r = run.current;
      if (r) stop(r, reason);
    },
    [stop],
  );

  useEffect(() => {
    try {
      reset();
      setError(null);
    } catch (e) {
      run.current = null;
      publish();
      setError(String(e));
    }
  }, [reset, publish]);

  const live = useMemo(() => snapshot && { ...snapshot, step, apply, reset, halt }, [snapshot, step, apply, reset, halt]);
  return useMemo(() => ({ live, error }), [live, error]);
}
