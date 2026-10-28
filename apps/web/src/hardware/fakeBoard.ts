import { createFlightCore } from '@dronelab/flight-wasm';
import wasmUrl from '@dronelab/flight-wasm/wasm/flight_core.wasm?url';
import { FakeBoard, FakeHilBoard, MockTransport, systemClock, type Transport } from '@dronelab/telemetry';

// About what a lockstep tick takes through the ST-Link (docs/milestones/m7.md, Throughput).
const HIL_ANSWER_MS = 5;

// The board stops when the session closes the line.
export function openFakeBoard(): Transport {
  const [host, device] = MockTransport.pair();
  new FakeBoard(device, { clock: systemClock, seed: Date.now() >>> 0 });
  return host;
}

// The HIL firmware around the page's own WASM build.
export async function openFakeHilBoard(): Promise<Transport> {
  const response = await fetch(wasmUrl);
  if (!response.ok) throw new Error(`flight_core.wasm: HTTP ${response.status}`);
  const core = await createFlightCore(await response.arrayBuffer());
  const [host, device] = MockTransport.pair();
  new FakeHilBoard(device, { clock: systemClock, core, seed: Date.now() >>> 0, answerDelayMs: HIL_ANSWER_MS });
  return host;
}
