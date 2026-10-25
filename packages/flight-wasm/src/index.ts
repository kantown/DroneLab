import {
  readFlightOutput,
  writeControlTarget,
  writeFlightParams,
  writeSensorFrame,
  type ControlTarget,
  type FlightOutput,
  type FlightParams,
  type SensorFrame,
} from '@dronelab/protocol';

export * from '@dronelab/protocol';

// WebAssembly is a host global (browser, Node), not part of the ES lib. Typed locally so the headless
// packages that import this one typecheck without DOM types.
interface WasmHost {
  instantiate(bytes: ArrayBuffer | ArrayBufferView): Promise<{ instance: { exports: unknown } }>;
}
const wasmHost = (globalThis as unknown as { WebAssembly: WasmHost }).WebAssembly;

interface Exports {
  memory: { buffer: ArrayBuffer };
  _initialize(): void;
  fc_layout(): number;
  fc_layout_len(): number;
  fc_sensors(): number;
  fc_params(): number;
  fc_target(): number;
  fc_output(): number;
  fc_reset(): void;
  fc_update(dt: number): void;
}

export interface FlightCore {
  setParams(params: FlightParams): void;
  reset(): void;
  update(sensors: SensorFrame, target: ControlTarget, dt: number): FlightOutput;
  layout(): number[];
}

export async function createFlightCore(wasm: ArrayBuffer | ArrayBufferView): Promise<FlightCore> {
  const { instance } = await wasmHost.instantiate(wasm);
  const ex = instance.exports as unknown as Exports;
  ex._initialize();
  // Linked with ALLOW_MEMORY_GROWTH=0, so the buffer is never detached and one view stays valid.
  const view = new DataView(ex.memory.buffer);
  const [sensorsPtr, paramsPtr, targetPtr, outputPtr] = [ex.fc_sensors(), ex.fc_params(), ex.fc_target(), ex.fc_output()];
  // The static state starts zeroed, which is not the reset state: its attitude is no rotation.
  ex.fc_reset();
  return {
    setParams(params) {
      writeFlightParams(view, paramsPtr, params);
    },

    reset() {
      ex.fc_reset();
    },

    update(sensors, target, dt) {
      writeSensorFrame(view, sensorsPtr, sensors);
      writeControlTarget(view, targetPtr, target);
      ex.fc_update(dt);
      return readFlightOutput(view, outputPtr);
    },

    layout() {
      const ptr = ex.fc_layout();
      return Array.from({ length: ex.fc_layout_len() }, (_, i) => view.getUint32(ptr + i * 4, true));
    },
  };
}
