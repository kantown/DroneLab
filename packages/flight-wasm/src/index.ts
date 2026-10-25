import {
  readAxisFlightOutput,
  writeAxisControlTarget,
  writeAxisFlightParams,
  writeSensorFrame,
  type AxisControlTarget,
  type AxisFlightOutput,
  type AxisFlightParams,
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
  fc_axis_params(): number;
  fc_sensors(): number;
  fc_axis_target(): number;
  fc_axis_output(): number;
  fc_axis_reset(): void;
  fc_axis_update(dt: number): void;
}

export interface AxisFlightCore {
  setParams(params: AxisFlightParams): void;
  reset(): void;
  update(sensors: SensorFrame, target: AxisControlTarget, dt: number): AxisFlightOutput;
  layout(): number[];
}

export async function createAxisFlightCore(wasm: ArrayBuffer | ArrayBufferView): Promise<AxisFlightCore> {
  const { instance } = await wasmHost.instantiate(wasm);
  const ex = instance.exports as unknown as Exports;
  ex._initialize();

  // Linked with ALLOW_MEMORY_GROWTH=0, so the buffer is never detached and one view stays valid.
  const view = new DataView(ex.memory.buffer);
  const paramsPtr = ex.fc_axis_params();
  const sensorsPtr = ex.fc_sensors();
  const targetPtr = ex.fc_axis_target();
  const outputPtr = ex.fc_axis_output();

  return {
    setParams(params) {
      writeAxisFlightParams(view, paramsPtr, params);
    },

    reset() {
      ex.fc_axis_reset();
    },

    update(sensors, target, dt) {
      writeSensorFrame(view, sensorsPtr, sensors);
      writeAxisControlTarget(view, targetPtr, target);
      ex.fc_axis_update(dt);
      return readAxisFlightOutput(view, outputPtr);
    },

    layout() {
      const ptr = ex.fc_layout();
      return Array.from({ length: ex.fc_layout_len() }, (_, i) => view.getUint32(ptr + i * 4, true));
    },
  };
}
