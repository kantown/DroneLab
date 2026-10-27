import type { ByteListener, Transport } from '@dronelab/telemetry';
import { SerialPort } from 'serialport';

export const LINK_BAUD = 921_600;

// A board's serial port from Node. Close, an unplugged port and a port error each end the stream.
export class NodeSerialTransport implements Transport {
  private readonly listeners = new Set<ByteListener>();
  private ended = false;
  private closing = false;
  // Writes not yet handed to the port.
  private pending = 0;

  static async open(path: string, baudRate: number): Promise<NodeSerialTransport> {
    const port = new SerialPort({ path, baudRate, autoOpen: false });
    await new Promise<void>((resolve, reject) => port.open((error) => (error ? reject(error) : resolve())));
    return new NodeSerialTransport(port);
  }

  private constructor(private readonly port: SerialPort) {
    // A Buffer's slice is a view, not the copy a Uint8Array's is.
    port.on('data', (data: Buffer) => this.bytes(new Uint8Array(data)));
    port.on('close', () => this.end());
    port.on('error', () => this.close());
  }

  listen(listener: ByteListener): () => void {
    this.listeners.add(listener);
    return () => {
      this.listeners.delete(listener);
    };
  }

  send(bytes: Uint8Array): void {
    if (this.ended) throw new Error('the transport is closed');
    this.pending++;
    this.port.write(Buffer.from(bytes), () => {
      this.pending--;
      if (this.closing && this.pending === 0) this.shut();
    });
  }

  // Queued writes go out first, so a DISARM sent just before close reaches the board. drain() waits
  // only for the write under way, hence the count of those behind it.
  close(): void {
    this.end();
    if (this.closing) return;
    this.closing = true;
    if (this.pending === 0) this.shut();
  }

  private bytes(bytes: Uint8Array) {
    for (const listener of [...this.listeners]) {
      if (this.ended) return;
      if (this.listeners.has(listener)) listener.onBytes?.(bytes);
    }
  }

  private shut() {
    if (this.port.isOpen) this.port.drain(() => this.port.close());
  }

  private end() {
    if (this.ended) return;
    this.ended = true;
    for (const listener of [...this.listeners]) if (this.listeners.has(listener)) listener.onEnd?.();
  }
}
