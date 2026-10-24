export const SPEEDS = [0.1, 0.5, 1, 2, 10] as const;

// Longest wall-clock gap one frame may count, in s. A background tab gets no frames; on return the
// sim carries on from where it was instead of running the missed seconds in one burst.
export const MAX_FRAME_S = 0.1;

export interface ClockAdvance {
  ticks: number;
  // Part of a controller tick that is due but not yet run, carried into the next frame; in [0, 1).
  carry: number;
}

export function advanceClock(carry: number, wallDtS: number, speed: number, controlDtS: number): ClockAdvance {
  const due = carry + (Math.min(Math.max(wallDtS, 0), MAX_FRAME_S) * speed) / controlDtS;
  // The tolerance keeps 0.086 s / 0.002 s = 42.99999999999999 from leaving a whole tick behind; the
  // clamp keeps the -7e-15 that tick leaves from going into the carry.
  const ticks = Math.floor(due + 1e-9);
  return { ticks, carry: Math.max(0, due - ticks) };
}

// Sim time of the next controller tick; the run's last tick samples t = durationS and steps no further.
export function simTimeS(tick: number, controlDtS: number, durationS: number): number {
  return Math.min(tick * controlDtS, durationS);
}

// Whole percent of the run's ticks done; 100 only once the last tick has run.
export function progressPercent(tick: number, controlDtS: number, durationS: number): number {
  return Math.floor((100 * tick) / (Math.round(durationS / controlDtS) + 1));
}
