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

export class Listeners implements ByteSource {
  private readonly listeners = new Set<ByteListener>();

  listen(listener: ByteListener): () => void {
    this.listeners.add(listener);
    return () => {
      this.listeners.delete(listener);
    };
  }

  // Copied first, so a listener that starts listening during a call hears only what comes after.
  bytes(bytes: Uint8Array): void {
    for (const listener of [...this.listeners]) listener.onBytes?.(bytes);
  }

  discontinuity(timeUs: number): void {
    for (const listener of [...this.listeners]) listener.onDiscontinuity?.(timeUs);
  }

  end(): void {
    for (const listener of [...this.listeners]) listener.onEnd?.();
  }
}
