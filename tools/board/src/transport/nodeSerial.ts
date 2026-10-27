import type { ByteListener, Transport } from '@dronelab/telemetry';
import { SerialPort } from 'serialport';

export const LINK_BAUD = 921_600;

// A board's serial port from Node. Close, an unplugged port and a port error each end the stream.
export class NodeSerialTransport implements Transport {
  private readonly listeners = new Set<ByteListener>();
  private ended = false;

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
    this.port.write(Buffer.from(bytes));
  }

  // Queued writes go out first, so a DISARM sent just before close reaches the board.
  close(): void {
    this.end();
    if (this.port.isOpen) this.port.drain(() => this.port.close());
  }

  private bytes(bytes: Uint8Array) {
    for (const listener of [...this.listeners]) {
      if (this.ended) return;
      if (this.listeners.has(listener)) listener.onBytes?.(bytes);
    }
  }

  private end() {
    if (this.ended) return;
    this.ended = true;
    for (const listener of [...this.listeners]) if (this.listeners.has(listener)) listener.onEnd?.();
  }
}
