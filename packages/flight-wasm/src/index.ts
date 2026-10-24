import { LAYOUT, type ControlTarget, type FlightOutput, type FlightParams, type SensorFrame } from './contract';

export * from './contract';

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
  fc_params(): number;
  fc_sensors(): number;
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
  const setF32 = (ptr: number, value: number) => view.setFloat32(ptr, value, true);
  const getF32 = (ptr: number) => view.getFloat32(ptr, true);

  const paramsPtr = ex.fc_params();
  const sensorsPtr = ex.fc_sensors();
  const targetPtr = ex.fc_target();
  const outputPtr = ex.fc_output();

  return {
    setParams(params) {
      const L = LAYOUT.FlightParams;
      setF32(paramsPtr + L.kp, params.roll.kp);
      setF32(paramsPtr + L.ki, params.roll.ki);
      setF32(paramsPtr + L.kd, params.roll.kd);
      setF32(paramsPtr + L.iLimit, params.roll.iLimit);
      setF32(paramsPtr + L.outLimit, params.roll.outLimit);
      setF32(paramsPtr + L.baseThrottle, params.baseThrottle);
    },

    reset() {
      ex.fc_reset();
    },

    update(sensors, target, dt) {
      setF32(sensorsPtr + LAYOUT.SensorFrame.rollRad, sensors.rollRad);
      setF32(sensorsPtr + LAYOUT.SensorFrame.rollRateRadS, sensors.rollRateRadS);
      setF32(targetPtr + LAYOUT.ControlTarget.rollRad, target.rollRad);

      ex.fc_update(dt);

      const L = LAYOUT.FlightOutput;
      return {
        motorLeft: getF32(outputPtr + L.motorLeft),
        motorRight: getF32(outputPtr + L.motorRight),
        rollPid: {
          p: getF32(outputPtr + L.p),
          i: getF32(outputPtr + L.i),
          d: getF32(outputPtr + L.d),
          out: getF32(outputPtr + L.out),
        },
        flags: view.getUint32(outputPtr + L.flags, true),
      };
    },

    layout() {
      const ptr = ex.fc_layout();
      return Array.from({ length: ex.fc_layout_len() }, (_, i) => view.getUint32(ptr + i * 4, true));
    },
  };
}
