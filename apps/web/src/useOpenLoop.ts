import type { ReplayResult } from '@dronelab/telemetry';
import { useCallback, useEffect, useRef, useState } from 'react';

import { runInChunks, type ChunkedJob, type Progress, type Schedule } from './openLoop';

export interface OpenLoopStatus {
  running?: { what: string; progress: Progress };
  // The plain replay of A through this core, once it has run.
  check?: ReplayResult;
  failed?: string;
}

export interface OpenLoopJob<R> {
  what: string;
  // It makes B, so a B picked or removed meanwhile stops it.
  forB: boolean;
  make(): Promise<ChunkedJob<R>>;
  done(result: R): void;
}

export interface OpenLoop {
  status: OpenLoopStatus;
  run<R>(job: OpenLoopJob<R>): void;
  // Stops the job running if it makes B.
  stopB(): void;
  checked(result: ReplayResult): void;
  fail(reason: string): void;
}

const keepCheck = ({ check }: OpenLoopStatus): OpenLoopStatus => (check ? { check } : {});

// One job at a time, for one A: a new A, or a new job, stops the one running, and a new A forgets
// what the check found.
export function useOpenLoop(a: unknown, schedule: Schedule): OpenLoop {
  const [status, setStatus] = useState<OpenLoopStatus>({});
  const running = useRef<{ stop(): void; forB: boolean } | null>(null);

  useEffect(() => {
    setStatus({});
    return () => {
      running.current?.stop();
      running.current = null;
    };
  }, [a]);

  const run = useCallback(
    <R>({ what, forB, make, done }: OpenLoopJob<R>) => {
      running.current?.stop();
      setStatus((now) => ({ ...keepCheck(now), running: { what, progress: { ticks: 0, of: 0 } } }));
      const stop = runInChunks(make(), schedule, {
        progress: (progress) => setStatus((now) => ({ ...keepCheck(now), running: { what, progress } })),
        done: (result) => {
          running.current = null;
          setStatus(keepCheck);
          done(result);
        },
        failed: (reason) => {
          running.current = null;
          setStatus((now) => ({ ...keepCheck(now), failed: `${what} failed: ${reason}` }));
        },
      });
      running.current = { stop, forB };
    },
    [schedule],
  );

  const stopB = useCallback(() => {
    if (!running.current?.forB) return;
    running.current.stop();
    running.current = null;
    setStatus(keepCheck);
  }, []);
  const checked = useCallback((check: ReplayResult) => setStatus({ check }), []);
  const fail = useCallback((failed: string) => setStatus((now) => ({ ...keepCheck(now), failed })), []);
  return { status, run, stopB, checked, fail };
}
