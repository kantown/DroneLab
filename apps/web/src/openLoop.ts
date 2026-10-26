import type { FlightCore, FlightParams } from '@dronelab/flight-wasm';
import { createQuadSim, quadRunToLog, type QuadEventAt, type QuadScenario } from '@dronelab/scenarios';
import { replayOpenLoop, type Fields, type LogModel, type Pinned, type ReplayDivergence, type ReplayResult } from '@dronelab/telemetry';

import { runLogInput } from './runLog';

// A chunk of a replay takes a few ms, of a re-run tens: short enough for the page to keep up between.
export const CHUNK_TICKS = 1000;

// Runs `next` once the page has handled what is waiting.
export type Schedule = (next: () => void) => void;
export const nextTask: Schedule = (next) => {
  setTimeout(next, 0);
};

export interface Progress {
  ticks: number;
  of: number;
}

export interface ChunkedJob<R> {
  // Runs up to `ticks` more; true once it is done.
  step(ticks: number): boolean;
  readonly progress: Progress;
  result(): R;
}

export interface JobHandlers<R> {
  progress(progress: Progress): void;
  done(result: R): void;
  failed(reason: string): void;
}

const message = (e: unknown) => (e instanceof Error ? e.message : String(e));

// Runs the job a chunk at a time, giving the page the thread back between chunks. Returns what stops it.
export function runInChunks<R>(job: Promise<ChunkedJob<R>>, schedule: Schedule, on: JobHandlers<R>): () => void {
  let stopped = false;
  const chunk = (made: ChunkedJob<R>) => () => {
    if (stopped) return;
    try {
      if (made.step(CHUNK_TICKS)) {
        on.done(made.result());
        return;
      }
      on.progress(made.progress);
      schedule(chunk(made));
    } catch (e) {
      on.failed(message(e));
    }
  };
  job.then(
    (made) => {
      if (stopped) return;
      on.progress(made.progress);
      schedule(chunk(made));
    },
    (e: unknown) => {
      if (!stopped) on.failed(message(e));
    },
  );
  return () => {
    stopped = true;
  };
}

export function replayJob(log: LogModel, core: FlightCore, pins?: Pinned<FlightParams>): ChunkedJob<ReplayResult> {
  const replay = replayOpenLoop(log, core, pins && { pinned: pins });
  return {
    step: (ticks) => replay.step(ticks),
    get progress() {
      return replay.progress;
    },
    result: () => replay.result,
  };
}

export function pinned<T>(value: T, pins: Pinned<T>): T {
  const out = { ...value } as Record<string, unknown>;
  for (const [key, part] of Object.entries(pins)) {
    if (part === undefined) continue;
    out[key] = typeof part === 'object' ? pinned(out[key], part as Pinned<unknown>) : part;
  }
  return out as T;
}

// What `tuned` changes from `base`, a log's PARAMS: the log holds f32s, and the page doubles it parsed.
export function pinsOf<T extends object>(tuned: T, base: Fields<T> | undefined): Pinned<T> {
  const pins: Record<string, unknown> = {};
  for (const [key, value] of Object.entries(tuned)) {
    const from = (base as Record<string, unknown> | undefined)?.[key];
    if (typeof value === 'object' && value !== null) {
      const inner = pinsOf(value as object, from as Fields<object> | undefined);
      if (Object.keys(inner).length > 0) pins[key] = inner;
    } else if (typeof value !== 'number' || typeof from !== 'number' || !Object.is(Math.fround(value), Math.fround(from))) {
      pins[key] = value;
    }
  }
  return pins as Pinned<T>;
}

// `rollRate.kp = 0.03`, each pinned field.
export function pinText(pins: object, prefix = ''): string[] {
  return Object.entries(pins).flatMap(([key, part]): string[] =>
    typeof part === 'object' && part !== null ? pinText(part as object, `${prefix}${key}.`) : [`${prefix}${key} = ${String(part)}`],
  );
}

// The log's first PARAMS whole, in the shape of `template`; undefined when the log lacks a field.
export function wholeParams<T extends object>(template: T, value: Fields<NoInfer<T>> | undefined): T | undefined {
  if (value === undefined) return undefined;
  for (const [key, part] of Object.entries(template)) {
    const given = (value as Record<string, unknown>)[key];
    if (given === undefined) return undefined;
    if (typeof part === 'object' && part !== null && wholeParams(part as object, given as Fields<object>) === undefined) return undefined;
  }
  return value as T;
}

export interface Rerun {
  scenario: QuadScenario;
  events: readonly QuadEventAt[];
}

// A's scenario and events flown again on `core`, every PARAMS with the pinned fields: the log's bytes.
export function rerunJob({ scenario, events }: Rerun, core: FlightCore, pins: Pinned<FlightParams>): ChunkedJob<Uint8Array> {
  const flown = { ...scenario, flight: pinned(scenario.flight, pins) };
  const schedule = events.map((at): QuadEventAt => (at.event.kind === 'params' ? { tick: at.tick, event: { kind: 'params', flight: pinned(at.event.flight, pins) } } : at));
  const sim = createQuadSim(flown, core, schedule);
  const of = Math.round(flown.durationS / flown.controlDtS) + 1;
  return {
    step(ticks) {
      for (let i = 0; i < ticks && !sim.done; i++) sim.step();
      return sim.done;
    },
    get progress() {
      return { ticks: sim.tick, of };
    },
    result: () => quadRunToLog(runLogInput(flown, sim, null, core)!),
  };
}

const seconds = (us: number) => `t = ${(us / 1e6).toFixed(3)} s`;

function divergenceText({ tick, timeUs, path, recorded, replayed }: ReplayDivergence, startUs: number): string {
  return `first at tick ${tick} (${seconds(timeUs - startUs)}), ${path}: recorded ${recorded}, replayed ${replayed}`;
}

// What the check found, as the panel words it. `startUs` is where A's page time starts.
export function verdictText({ verdict, expectation }: ReplayResult, startUs: number): string {
  // Only the same core is expected to match.
  const why = expectation === 'same core' ? 'a bug: the same core should match' : 'information, not a bug';
  switch (verdict.kind) {
    case 'match':
      return `Replay check: exact match, ${expectation}. ${verdict.ticks} ticks compared.`;
    case 'divergence':
      return `Replay check: diverges, ${expectation}, which is ${why}; ${divergenceText(verdict.divergence, startUs)}.`;
    case 'incomplete': {
      const until = verdict.lastTick === undefined ? 'from its start' : `after tick ${verdict.lastTick}`;
      const found = verdict.divergence ? `diverging ${divergenceText(verdict.divergence, startUs)}` : 'all matching';
      return `Replay check: incomplete ${until}, ${expectation}: a gap may have lost an input, so nothing after it is judged. ${verdict.ticks} ticks compared, ${found}.`;
    }
    case 'refused':
      return `Replay check refused: ${verdict.reason}. The log still plays.`;
  }
}

export const divergenceOf = ({ verdict }: ReplayResult): ReplayDivergence | undefined =>
  verdict.kind === 'divergence' || verdict.kind === 'incomplete' ? verdict.divergence : undefined;
