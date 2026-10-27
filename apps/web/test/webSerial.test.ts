import { describe, expect, it, vi } from 'vitest';

import { LINK_BAUD, WebSerialTransport } from '../src/transport/webSerial';
import { FakePort } from './serialPort';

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
