/// <reference types="w3c-web-serial" />

// A SerialPort on Web Streams, as Chrome's behaves: each write takes a while, an open port does not
// open again, closing needs both streams unlocked, a framing error replaces the readable with a new
// one, and an unplugged port errors its readable, drops both streams and fires `disconnect`.
export class FakePort extends EventTarget {
  readable: ReadableStream<Uint8Array> | null = null;
  writable: WritableStream<Uint8Array> | null = null;
  baudRate: number | undefined;
  readonly written: number[] = [];
  isOpen = false;
  private incoming!: ReadableStreamDefaultController<Uint8Array>;

  async open({ baudRate }: SerialOptions) {
    if (this.isOpen) throw new DOMException('The port is already open.', 'InvalidStateError');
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
