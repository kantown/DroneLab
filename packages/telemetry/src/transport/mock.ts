import { createRng, type Rng } from '@dronelab/sim-sensors';

import { Listeners, type ByteListener, type Transport } from './types';

export interface MockFaults {
  // Probability that a send is lost whole.
  drop?: number;
  // Probability, per byte, that one of its bits flips.
  flip?: number;
  // Probability that a send arrives in two pieces.
  split?: number;
  // Probability that a send arrives twice.
  duplicate?: number;
}

export interface MockTransportOptions {
  seed?: number;
  faults?: MockFaults;
}

interface Rates {
  drop: number;
  flip: number;
  split: number;
  duplicate: number;
}

function rates(faults: MockFaults): Rates {
  const out: Rates = { drop: 0, flip: 0, split: 0, duplicate: 0 };
  for (const name of ['drop', 'flip', 'split', 'duplicate'] as const) {
    const rate = faults[name] ?? 0;
    if (!(rate >= 0 && rate <= 1)) throw new Error(`${name} must be a probability in [0, 1], got ${rate}`);
    out[name] = rate;
  }
  return out;
}

interface Line {
  closed: boolean;
}

// One end of a connected pair. Bytes arrive at the other end synchronously, inside `send`.
export class MockTransport implements Transport {
  private readonly listeners = new Listeners();
  private peer!: MockTransport;

  private constructor(
    private readonly line: Line,
    private readonly rates: Rates,
    // Each direction draws its faults from its own generator, so one direction's traffic never
    // changes the other's faults.
    private readonly rng: Rng,
  ) {}

  static pair(options: MockTransportOptions = {}): [MockTransport, MockTransport] {
    const seeds = createRng(options.seed ?? 0);
    const line = { closed: false };
    const faults = rates(options.faults ?? {});
    const a = new MockTransport(line, faults, createRng(seeds.uint32()));
    const b = new MockTransport(line, faults, createRng(seeds.uint32()));
    a.peer = b;
    b.peer = a;
    return [a, b];
  }

  listen(listener: ByteListener): () => void {
    return this.listeners.listen(listener);
  }

  send(bytes: Uint8Array): void {
    if (this.line.closed) throw new Error('the transport is closed');
    if (this.happens(this.rates.drop)) return;
    const sent = bytes.slice();
    if (this.rates.flip > 0) {
      for (let i = 0; i < sent.length; i++) {
        if (this.happens(this.rates.flip)) sent[i]! ^= 1 << (this.rng.uint32() & 7);
      }
    }
    let pieces = [sent];
    if (sent.length >= 2 && this.happens(this.rates.split)) {
      const cut = 1 + (this.rng.uint32() % (sent.length - 1));
      pieces = [sent.subarray(0, cut), sent.subarray(cut)];
    }
    const deliveries = this.happens(this.rates.duplicate) ? [pieces, pieces.map((piece) => piece.slice())] : [pieces];
    for (const delivery of deliveries) {
      for (const piece of delivery) this.peer.listeners.bytes(piece);
    }
  }

  // Closes both ends.
  close(): void {
    if (this.line.closed) return;
    this.line.closed = true;
    this.listeners.end();
    this.peer.listeners.end();
  }

  private happens(rate: number): boolean {
    return rate > 0 && this.rng.uniform() < rate;
  }
}
