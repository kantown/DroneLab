/// <reference types="w3c-web-serial" />
import type { ByteListener, Transport } from '@dronelab/telemetry';

// The ST-Link's, which bridges the Nucleo's USART2 to USB.
export const ST_VENDOR_ID = 0x0483;
export const LINK_BAUD = 921_600;

// Chrome and Edge on desktop, in a secure context.
export function webSerialAvailable(): boolean {
  return typeof navigator !== 'undefined' && 'serial' in navigator;
}

// Opens the browser's port picker, so it must run in a user gesture. Rejects with a NotFoundError
// when the user picks nothing.
export function requestBoardPort(serial: Serial = navigator.serial): Promise<SerialPort> {
  return serial.requestPort({ filters: [{ usbVendorId: ST_VENDOR_ID }] });
}

// A board's serial port in the browser. The port's disconnect, a fatal read error and close each
// end the stream.
export class WebSerialTransport implements Transport {
  // Resolves once the port is closed and may be opened again.
  readonly closed: Promise<void>;

  private readonly listeners = new Set<ByteListener>();
  private readonly writer: WritableStreamDefaultWriter<Uint8Array>;
  private reader: ReadableStreamDefaultReader<Uint8Array> | undefined;
  private ended = false;
  private readonly onDisconnect = () => this.close();

  static async open(port: SerialPort, baudRate = LINK_BAUD): Promise<WebSerialTransport> {
    await port.open({ baudRate });
    return new WebSerialTransport(port);
  }

  private constructor(private readonly port: SerialPort) {
    this.writer = port.writable!.getWriter();
    port.addEventListener('disconnect', this.onDisconnect);
    this.closed = this.read().then(() => this.release());
  }

  listen(listener: ByteListener): () => void {
    this.listeners.add(listener);
    return () => {
      this.listeners.delete(listener);
    };
  }

  send(bytes: Uint8Array): void {
    if (this.ended) throw new Error('the transport is closed');
    // The write is queued, so it takes a copy the caller cannot change meanwhile.
    this.writer.write(bytes.slice()).catch(() => this.close());
  }

  close(): void {
    if (this.ended) return;
    this.ended = true;
    this.port.removeEventListener('disconnect', this.onDisconnect);
    void this.reader?.cancel().catch(() => {});
    for (const listener of [...this.listeners]) if (this.listeners.has(listener)) listener.onEnd?.();
  }

  // A non-fatal error (a framing error, a buffer overrun) loses bytes and replaces the readable, and
  // the frame parser finds its way back; a fatal one leaves no readable.
  private async read() {
    while (!this.ended && this.port.readable) {
      const reader = this.port.readable.getReader();
      this.reader = reader;
      try {
        for (let chunk = await reader.read(); !chunk.done; chunk = await reader.read()) {
          for (const listener of [...this.listeners]) {
            if (this.ended) return;
            if (this.listeners.has(listener)) listener.onBytes?.(chunk.value);
          }
        }
      } catch {
        // Read on while the port has a readable.
      } finally {
        reader.releaseLock();
      }
    }
    this.close();
  }

  // Queued writes go out first, so a DISARM sent just before close reaches the board.
  private async release() {
    await this.writer.close().catch(() => {});
    this.writer.releaseLock();
    await this.port.close().catch(() => {});
  }
}
