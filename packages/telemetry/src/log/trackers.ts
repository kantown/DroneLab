const U32 = 2 ** 32;
const HALF = 2 ** 31;

const modU32 = (n: number) => ((n % U32) + U32) % U32;

export type SequenceStep = { kind: 'next' } | { kind: 'gap'; lost: number } | { kind: 'duplicate' } | { kind: 'repeat' };

// 'file': at a log's start, which numbers its first frame 0, so a lost first frame is a gap of one.
// 'baseline': after a reset or a seek, or on a live link, the first frame seen is the baseline.
export type SequenceStart = 'file' | 'baseline';

// The step from the highest sequence seen, modulo 2^32, says what a frame is. A repeat (a step
// back) never moves the highest, so a duplicated stretch neither reads as a gap of four billion nor
// counts anything twice.
export class SequenceTracker {
  // The highest sequence seen, or undefined until a baseline comes.
  highest: number | undefined;

  constructor(start: SequenceStart) {
    this.reset(start);
  }

  reset(start: SequenceStart): void {
    this.highest = start === 'file' ? U32 - 1 : undefined;
  }

  see(sequence: number): SequenceStep {
    if (this.highest === undefined) {
      this.highest = sequence;
      return { kind: 'next' };
    }
    const step = modU32(sequence - this.highest);
    if (step === 0) return { kind: 'duplicate' };
    if (step >= HALF) return { kind: 'repeat' };
    this.highest = sequence;
    return step === 1 ? { kind: 'next' } : { kind: 'gap', lost: step - 1 };
  }
}

// Unwraps a u32 µs timestamp, which wraps after 71.6 min: consecutive frames are never 35 min apart.
// A frame that steps back keeps the time where it was, and the frames after it are measured from
// the last good one: within a session the clock never goes back, since a reboot starts a new one.
export class TimestampTracker {
  private raw: number | undefined;
  private unwrapped = 0;

  // Near a known time, as after a seek to it, so a wrap before it is not lost. Given another
  // tracker's timeUs, it reads on as that tracker does. The clock stands at the whole µs at or before
  // it: a frame at that µs is no step back, and the times after it stay whole.
  reset(nearUs?: number): void {
    const near = nearUs === undefined ? undefined : Math.floor(nearUs);
    this.raw = near === undefined ? undefined : modU32(near);
    this.unwrapped = near ?? 0;
  }

  // Unwrapped, where the clock stands; undefined until the first frame.
  get timeUs(): number | undefined {
    return this.raw === undefined ? undefined : this.unwrapped;
  }

  see(timestampUs: number): { timeUs: number; stepBack: boolean } {
    if (this.raw === undefined) {
      this.raw = timestampUs;
      this.unwrapped = timestampUs;
      return { timeUs: timestampUs, stepBack: false };
    }
    const step = modU32(timestampUs - this.raw);
    if (step >= HALF) return { timeUs: this.unwrapped, stepBack: true };
    this.raw = timestampUs;
    this.unwrapped += step;
    return { timeUs: this.unwrapped, stepBack: false };
  }
}
