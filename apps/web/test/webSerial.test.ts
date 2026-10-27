import { describe, expect, it, vi } from 'vitest';

import { LINK_BAUD, WebSerialTransport } from '../src/transport/webSerial';

// A SerialPort on Web Streams, as Chrome's behaves: each write takes a while, closing needs both
// streams unlocked, a framing error replaces the readable with a new one, and an unplugged port
// errors its readable, drops both streams and fires `disconnect`.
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
    this.fresh();
    this.writable = new WritableStream({
      write: async (chunk) => {
        await new Promise((resolve) => setTimeout(resolve, 5));
        this.written.push(...chunk);
      },
    });
  }

  fresh() {
    this.readable = new ReadableStream({ start: (controller) => void (this.incoming = controller) });
  }

  async close() {
    if (this.readable?.locked || this.writable?.locked) throw new TypeError('a stream is locked');
    this.isOpen = false;
    this.readable = this.writable = null;
  }

  receive(bytes: number[]) {
    this.incoming.enqueue(Uint8Array.from(bytes));
  }

  framingError() {
    const old = this.incoming;
    this.fresh();
    old.error(new DOMException('A framing error was detected.', 'FramingError'));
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
  it('carries bytes both ways at the link rate, and close sends what is queued, ends the stream and frees the port', async () => {
    const { port, transport, heard, onEnd } = await open();
    expect(port.baudRate).toBe(LINK_BAUD);
    port.receive([1, 2]);
    port.receive([3]);
    await vi.waitFor(() => expect(heard).toEqual([1, 2, 3]));
    const sent = Uint8Array.of(4, 5);
    transport.send(sent);
    sent[0] = 9;
    transport.send(Uint8Array.of(6));
    transport.close();
    expect(onEnd).toHaveBeenCalledOnce();
    await transport.closed;
    expect(port.written).toEqual([4, 5, 6]);
    expect(port.isOpen).toBe(false);
    expect(() => transport.send(Uint8Array.of(7))).toThrow('closed');
  });

  it('reads on after a non-fatal error', async () => {
    const { port, transport, heard, onEnd } = await open();
    port.receive([1]);
    await vi.waitFor(() => expect(heard).toEqual([1]));
    port.framingError();
    port.receive([2]);
    await vi.waitFor(() => expect(heard).toEqual([1, 2]));
    expect(onEnd).not.toHaveBeenCalled();
    transport.close();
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
