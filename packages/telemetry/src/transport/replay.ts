import { Listeners, type ByteListener, type ByteSource } from './types';

export interface TimedChunk {
  readonly timeUs: number;
  readonly bytes: Uint8Array;
}

export const REPLAY_SPEED_MIN = 0.1;
export const REPLAY_SPEED_MAX = 10;

// Plays timed chunks back on a playhead the caller advances; it has no clock of its own. After any
// advance, step or seek, exactly the chunks at or before the playhead have been delivered. Before
// the first such call nothing has.
export class ReplayTransport implements ByteSource {
  readonly startUs: number;
  readonly endUs: number;
  private readonly chunks: readonly TimedChunk[];
  private readonly listeners = new Listeners();
  // Index of the first chunk not yet delivered.
  private next = 0;
  private playheadUs: number;
  private speedValue = 1;
  private isPlaying = false;
  private endSent = false;

  constructor(chunks: readonly TimedChunk[]) {
    chunks.forEach((chunk, i) => {
      if (!Number.isFinite(chunk.timeUs)) throw new Error(`chunk ${i} has time ${chunk.timeUs} µs`);
      const before = chunks[i - 1];
      if (before && chunk.timeUs < before.timeUs) {
        throw new Error(`chunk ${i} at ${chunk.timeUs} µs comes before chunk ${i - 1} at ${before.timeUs} µs`);
      }
    });
    this.chunks = [...chunks];
    this.startUs = chunks[0]?.timeUs ?? 0;
    this.endUs = chunks.at(-1)?.timeUs ?? this.startUs;
    this.playheadUs = this.startUs;
  }

  listen(listener: ByteListener): () => void {
    return this.listeners.listen(listener);
  }

  get timeUs(): number {
    return this.playheadUs;
  }

  get speed(): number {
    return this.speedValue;
  }

  set speed(speed: number) {
    if (!(speed >= REPLAY_SPEED_MIN && speed <= REPLAY_SPEED_MAX)) {
      throw new Error(`speed must be in [${REPLAY_SPEED_MIN}, ${REPLAY_SPEED_MAX}], got ${speed}`);
    }
    this.speedValue = speed;
  }

  get playing(): boolean {
    return this.isPlaying;
  }

  get ended(): boolean {
    return this.endSent;
  }

  play(): void {
    this.isPlaying = true;
  }

  pause(): void {
    this.isPlaying = false;
  }

  // Moves the playhead by wallDtS of wall-clock time at the speed, while playing.
  advance(wallDtS: number): void {
    if (!(wallDtS >= 0 && wallDtS < Infinity)) throw new Error(`wall time must be finite and not negative, got ${wallDtS} s`);
    if (this.isPlaying) this.playheadUs = Math.min(this.endUs, this.playheadUs + wallDtS * this.speedValue * 1e6);
    this.deliver();
  }

  // Delivers the next group of chunks sharing a time, and moves the playhead to it.
  step(): void {
    const chunk = this.chunks[this.next];
    if (chunk) this.playheadUs = chunk.timeUs;
    this.deliver();
  }

  // Forward, delivers everything skipped. Back, signals a discontinuity at the new time; what was
  // delivered up to it stands, and play resumes after it.
  seek(timeUs: number): void {
    if (!Number.isFinite(timeUs)) throw new Error(`seek time must be finite, got ${timeUs} µs`);
    const to = Math.min(timeUs, this.endUs);
    if (to < this.playheadUs) {
      this.playheadUs = to;
      this.next = this.chunks.findIndex((chunk) => chunk.timeUs > to);
      if (this.next < 0) this.next = this.chunks.length;
      this.endSent = false;
      this.listeners.discontinuity(to);
    } else {
      this.playheadUs = to;
    }
    this.deliver();
  }

  private deliver(): void {
    for (let chunk = this.chunks[this.next]; chunk && chunk.timeUs <= this.playheadUs; chunk = this.chunks[this.next]) {
      this.next++;
      this.listeners.bytes(chunk.bytes);
    }
    if (this.next === this.chunks.length && !this.endSent) {
      this.endSent = true;
      this.listeners.end();
    }
  }
}
