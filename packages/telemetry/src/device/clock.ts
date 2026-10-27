// Time for a device session and a fake board, so tests run them on a clock they move.
export interface DeviceClock {
  // Milliseconds, never decreasing.
  now(): number;
  // Calls `run` every `periodMs` from now; returns the call that stops it.
  every(periodMs: number, run: () => void): () => void;
}

export const systemClock: DeviceClock = {
  now: () => performance.now(),
  every: (periodMs, run) => {
    const timer = setInterval(run, periodMs);
    return () => clearInterval(timer);
  },
};

interface Timer {
  periodMs: number;
  nextMs: number;
  run: () => void;
  // Breaks ties between timers due at the same time: the first started runs first.
  order: number;
}

// A clock that moves only when told, running each timer at its own time, in time order.
export class ManualClock implements DeviceClock {
  private timeMs = 0;
  private readonly timers = new Set<Timer>();
  private started = 0;

  now(): number {
    return this.timeMs;
  }

  every(periodMs: number, run: () => void): () => void {
    if (!(periodMs > 0 && Number.isFinite(periodMs))) throw new Error(`a timer's period must be positive and finite, got ${periodMs} ms`);
    const timer = { periodMs, nextMs: this.timeMs + periodMs, run, order: this.started++ };
    this.timers.add(timer);
    return () => {
      this.timers.delete(timer);
    };
  }

  advance(ms: number): void {
    const end = this.timeMs + ms;
    for (let timer = this.due(end); timer; timer = this.due(end)) {
      this.timeMs = timer.nextMs;
      timer.nextMs += timer.periodMs;
      timer.run();
    }
    this.timeMs = end;
  }

  private due(endMs: number): Timer | undefined {
    let first: Timer | undefined;
    for (const timer of this.timers) {
      if (timer.nextMs > endMs) continue;
      if (!first || timer.nextMs < first.nextMs || (timer.nextMs === first.nextMs && timer.order < first.order)) first = timer;
    }
    return first;
  }
}
