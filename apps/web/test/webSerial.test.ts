import { describe, expect, it, vi } from 'vitest';

import { LINK_BAUD, WebSerialTransport } from '../src/transport/webSerial';

// A SerialPort on Web Streams, as Chrome's behaves: closing needs both streams unlocked, and an
// unplugged port errors its readable, drops both streams and fires `disconnect`.
class FakePort extends EventTarget {
  readable: ReadableStream<Uint8Array> | null = null;
  writable: WritableStream<Uint8Array> | null = null;
  baudRate: number | undefined;
  readonly written: number[] = [];
  isOpen = false;
  private incoming!: ReadableStreamDefaultController<Uint8Array>;

  async open({ baudRate }: SerialOptions) {
    this.baudRate = baudRate;
    this.isOpen = true;
    this.readable = new ReadableStream({ start: (controller) => void (this.incoming = controller) });
    this.writable = new WritableStream({ write: (chunk) => void this.written.push(...chunk) });
  }

  async close() {
    if (this.readable?.locked || this.writable?.locked) throw new TypeError('a stream is locked');
    this.isOpen = false;
    this.readable = this.writable = null;
  }

  receive(bytes: number[]) {
    this.incoming.enqueue(Uint8Array.from(bytes));
  }

  unplug() {
    this.incoming.error(new DOMException('The device has been lost.', 'NetworkError'));
    this.readable = this.writable = null;
    this.dispatchEvent(new Event('disconnect'));
  }
}

async function open() {
  const port = new FakePort();
  const transport = await WebSerialTransport.open(port as unknown as SerialPort);
  const heard: number[] = [];
  const onEnd = vi.fn();
  transport.listen({ onBytes: (bytes) => heard.push(...bytes), onEnd });
  return { port, transport, heard, onEnd };
}

describe('WebSerialTransport', () => {
  it('carries bytes both ways at the link rate, and close ends the stream and frees the port', async () => {
    const { port, transport, heard, onEnd } = await open();
    expect(port.baudRate).toBe(LINK_BAUD);
    port.receive([1, 2]);
    port.receive([3]);
    const sent = Uint8Array.of(4, 5);
    transport.send(sent);
    sent[0] = 9;
    transport.send(Uint8Array.of(6));
    await vi.waitFor(() => expect(heard).toEqual([1, 2, 3]));
    transport.close();
    expect(onEnd).toHaveBeenCalledOnce();
    await transport.closed;
    expect(port.written).toEqual([4, 5, 6]);
    expect(port.isOpen).toBe(false);
    expect(() => transport.send(Uint8Array.of(7))).toThrow('closed');
  });

  it('ends the stream when the port is unplugged', async () => {
    const { port, transport, heard, onEnd } = await open();
    port.receive([1]);
    await vi.waitFor(() => expect(heard).toEqual([1]));
    port.unplug();
    expect(onEnd).toHaveBeenCalledOnce();
    await transport.closed;
    transport.close();
    expect(onEnd).toHaveBeenCalledOnce();
  });
});
