import { FakeBoard, MockTransport, systemClock, type Transport } from '@dronelab/telemetry';

// The board stops when the session closes the line.
export function openFakeBoard(): Transport {
  const [host, device] = MockTransport.pair();
  new FakeBoard(device, { clock: systemClock, seed: Date.now() >>> 0 });
  return host;
}
