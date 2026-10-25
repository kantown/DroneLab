import {
  readAxisFlightOutput,
  readFlightOutput,
  writeAxisControlTarget,
  writeAxisFlightParams,
  writeControlTarget,
  writeFlightParams,
  writeSensorFrame,
  type AxisControlTarget,
  type AxisFlightOutput,
  type AxisFlightParams,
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
  fc_axis_params(): number;
  fc_axis_target(): number;
  fc_axis_output(): number;
  fc_axis_reset(): void;
  fc_axis_update(dt: number): void;
}

interface Core<Params, Target, Output> {
  setParams(params: Params): void;
  reset(): void;
  update(sensors: SensorFrame, target: Target, dt: number): Output;
  layout(): number[];
}

export type FlightCore = Core<FlightParams, ControlTarget, FlightOutput>;
export type AxisFlightCore = Core<AxisFlightParams, AxisControlTarget, AxisFlightOutput>;

interface Controller<Params, Target, Output> {
  paramsPtr: number;
  targetPtr: number;
  outputPtr: number;
  writeParams(view: DataView, ptr: number, params: Params): void;
  writeTarget(view: DataView, ptr: number, target: Target): void;
  readOutput(view: DataView, ptr: number): Output;
  reset(): void;
  update(dt: number): void;
}

async function instantiate(wasm: ArrayBuffer | ArrayBufferView) {
  const { instance } = await wasmHost.instantiate(wasm);
  const ex = instance.exports as unknown as Exports;
  ex._initialize();
  // Linked with ALLOW_MEMORY_GROWTH=0, so the buffer is never detached and one view stays valid.
  return { ex, view: new DataView(ex.memory.buffer) };
}

function bind<Params, Target, Output>(ex: Exports, view: DataView, c: Controller<Params, Target, Output>) {
  const sensorsPtr = ex.fc_sensors();
  // The static state starts zeroed, which is not the reset state: its attitude is no rotation.
  c.reset();
  const core: Core<Params, Target, Output> = {
    setParams(params) {
      c.writeParams(view, c.paramsPtr, params);
    },

    reset() {
      c.reset();
    },

    update(sensors, target, dt) {
      writeSensorFrame(view, sensorsPtr, sensors);
      c.writeTarget(view, c.targetPtr, target);
      c.update(dt);
      return c.readOutput(view, c.outputPtr);
    },

    layout() {
      const ptr = ex.fc_layout();
      return Array.from({ length: ex.fc_layout_len() }, (_, i) => view.getUint32(ptr + i * 4, true));
    },
  };
  return core;
}

export async function createFlightCore(wasm: ArrayBuffer | ArrayBufferView): Promise<FlightCore> {
  const { ex, view } = await instantiate(wasm);
  return bind(ex, view, {
    paramsPtr: ex.fc_params(),
    targetPtr: ex.fc_target(),
    outputPtr: ex.fc_output(),
    writeParams: writeFlightParams,
    writeTarget: writeControlTarget,
    readOutput: readFlightOutput,
    reset: () => ex.fc_reset(),
    update: (dt) => ex.fc_update(dt),
  });
}

export async function createAxisFlightCore(wasm: ArrayBuffer | ArrayBufferView): Promise<AxisFlightCore> {
  const { ex, view } = await instantiate(wasm);
  return bind(ex, view, {
    paramsPtr: ex.fc_axis_params(),
    targetPtr: ex.fc_axis_target(),
    outputPtr: ex.fc_axis_output(),
    writeParams: writeAxisFlightParams,
    writeTarget: writeAxisControlTarget,
    readOutput: readAxisFlightOutput,
    reset: () => ex.fc_axis_reset(),
    update: (dt) => ex.fc_axis_update(dt),
  });
}
