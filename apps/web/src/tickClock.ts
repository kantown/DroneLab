import type { LogModel } from '@dronelab/telemetry';

// Where a run's ticks are on its time axis, from its start. A live run's tick k is at k · controlDtS;
// a log's are where the log has them: it can start after tick 0, and lose ticks on the way.
export interface TickClock {
  timeS(tick: number): number;
  // The tick a sample's time is at: the last at or before it.
  tickAt(timeS: number): number;
}

// A live run's samples are at whole ticks, so the nearest is theirs.
export const periodClock = (controlDtS: number): TickClock => ({
  timeS: (tick) => tick * controlDtS,
  tickAt: (timeS) => Math.round(timeS / controlDtS),
});

// The index of the last value at or before `value` in an ascending list; -1 before the first.
function lastAtOrBefore(sorted: Float64Array, value: number): number {
  let lo = 0;
  let hi = sorted.length;
  while (lo < hi) {
    const mid = (lo + hi) >>> 1;
    if (sorted[mid]! <= value) lo = mid + 1;
    else hi = mid;
  }
  return lo - 1;
}

// A log's ticks and their times, read once from its model without decoding a tick.
export class LogClock implements TickClock {
  private readonly ticks: Float64Array;
  // Whole µs from the log's start, of each tick's first frame and of its last.
  private readonly timesUs: Float64Array;
  private readonly lastUs: Float64Array;

  constructor(
    model: Pick<LogModel, 'tickCount' | 'tickTime'>,
    startUs: number,
    // The header's, which places a tick the log does not hold.
    private readonly controlDtS: number,
  ) {
    this.ticks = new Float64Array(model.tickCount);
    this.timesUs = new Float64Array(model.tickCount);
    this.lastUs = new Float64Array(model.tickCount);
    for (let i = 0; i < model.tickCount; i++) {
      const { tick, timeUs, lastUs } = model.tickTime(i);
      this.ticks[i] = tick;
      this.timesUs[i] = timeUs - startUs;
      this.lastUs[i] = lastUs - startUs;
    }
  }

  // The scrubber's positions are whole ticks from the first, the last at the log's end.
  get firstTick(): number {
    return this.ticks[0] ?? 0;
  }

  get tickSpan(): number {
    return (this.ticks.at(-1) ?? 0) - this.firstTick;
  }

  // Where a seek has delivered the last tick the log holds at or before `tick` whole.
  seekUs(tick: number): number {
    return this.lastUs[Math.max(0, lastAtOrBefore(this.ticks, tick))] ?? 0;
  }

  // A tick the log lost, or one outside it, a control period a tick from the nearest it holds before.
  timeS(tick: number): number {
    if (this.ticks.length === 0) return tick * this.controlDtS;
    const at = Math.max(0, lastAtOrBefore(this.ticks, tick));
    return (this.timesUs[at]! + (tick - this.ticks[at]!) * this.controlDtS * 1e6) / 1e6;
  }

  tickAt(timeS: number): number {
    if (this.ticks.length === 0) return Math.round(timeS / this.controlDtS);
    return this.ticks[Math.max(0, lastAtOrBefore(this.timesUs, Math.round(timeS * 1e6)))]!;
  }
}
