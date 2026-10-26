import type { ReplayResult } from '@dronelab/telemetry';
import { useCallback, useEffect, useRef, useState } from 'react';

import { runInChunks, type ChunkedJob, type Progress, type Schedule } from './openLoop';

export interface OpenLoopStatus {
  running?: { what: string; progress: Progress };
  // The plain replay of A through this core, once it has run.
  check?: ReplayResult;
  failed?: string;
}

export interface OpenLoop {
  status: OpenLoopStatus;
  run<R>(what: string, job: () => Promise<ChunkedJob<R>>, done: (result: R) => void): void;
  checked(result: ReplayResult): void;
  fail(reason: string): void;
}

// One job at a time, for one A: a new A, or a new job, stops the one running, and a new A forgets
// what the check found.
export function useOpenLoop(a: unknown, schedule: Schedule): OpenLoop {
  const [status, setStatus] = useState<OpenLoopStatus>({});
  const stop = useRef<(() => void) | null>(null);

  useEffect(() => {
    setStatus({});
    return () => {
      stop.current?.();
      stop.current = null;
    };
  }, [a]);

  const run = useCallback(
    <R>(what: string, job: () => Promise<ChunkedJob<R>>, done: (result: R) => void) => {
      stop.current?.();
      setStatus(({ check }) => ({ ...(check && { check }), running: { what, progress: { ticks: 0, of: 0 } } }));
      stop.current = runInChunks(job(), schedule, {
        progress: (progress) => setStatus(({ check }) => ({ ...(check && { check }), running: { what, progress } })),
        done: (result) => {
          stop.current = null;
          setStatus(({ check }) => (check ? { check } : {}));
          done(result);
        },
        failed: (reason) => {
          stop.current = null;
          setStatus(({ check }) => ({ ...(check && { check }), failed: `${what} failed: ${reason}` }));
        },
      });
    },
    [schedule],
  );

  const checked = useCallback((check: ReplayResult) => setStatus({ check }), []);
  const fail = useCallback((failed: string) => setStatus(({ check }) => ({ ...(check && { check }), failed })), []);
  return { status, run, checked, fail };
}
