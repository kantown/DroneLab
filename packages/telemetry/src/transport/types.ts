export interface ByteListener {
  onBytes?(bytes: Uint8Array): void;
  // Everything after timeUs is void, and the bytes that follow may start mid-frame.
  onDiscontinuity?(timeUs: number): void;
  onEnd?(): void;
}

export interface ByteSource {
  // Returns the call that stops listening.
  listen(listener: ByteListener): () => void;
}

export interface ByteSink {
  send(bytes: Uint8Array): void;
}

export interface Transport extends ByteSource, ByteSink {
  close(): void;
}

// After the end, no listener hears anything until the stream resumes. A listener that starts
// listening during a call hears only what comes after it, and one that stops hears nothing more,
// even from the call under way.
export class Listeners implements ByteSource {
  private readonly listeners = new Set<ByteListener>();
  private hasEnded = false;

  listen(listener: ByteListener): () => void {
    this.listeners.add(listener);
    return () => {
      this.listeners.delete(listener);
    };
  }

  get ended(): boolean {
    return this.hasEnded;
  }

  resume(): void {
    this.hasEnded = false;
  }

  bytes(bytes: Uint8Array): void {
    this.each((listener) => listener.onBytes?.(bytes));
  }

  discontinuity(timeUs: number): void {
    this.each((listener) => listener.onDiscontinuity?.(timeUs));
  }

  end(): void {
    if (this.hasEnded) return;
    const listeners = [...this.listeners];
    this.hasEnded = true;
    for (const listener of listeners) {
      if (this.listeners.has(listener)) listener.onEnd?.();
    }
  }

  private each(call: (listener: ByteListener) => void): void {
    for (const listener of [...this.listeners]) {
      if (this.hasEnded) return;
      if (this.listeners.has(listener)) call(listener);
    }
  }
}
