import {
  FLIGHT_MISSION_CAPACITY,
  readFlightOutput,
  readVec3,
  readWaypoint,
  STRUCT_SIZE,
  writeControlTarget,
  writeFlightParams,
  writeSensorFrame,
  writeWaypoint,
  type ControlTarget,
  type FlightOutput,
  type FlightParams,
  type SensorFrame,
  type Vec3,
  type Waypoint,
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
  fc_values(): number;
  fc_values_len(): number;
  fc_messages(): number;
  fc_messages_len(): number;
  fc_schema(): number;
  fc_schema_len(): number;
  fc_contract_hash(): number;
  fc_sensors(): number;
  fc_params(): number;
  fc_target(): number;
  fc_output(): number;
  fc_mission(): number;
  fc_load_mission(count: number, current: number): number;
  fc_mission_items(): number;
  fc_mission_count(): number;
  fc_geo_ned(homeLatitudeBam: number, homeLongitudeBam: number, latitudeBam: number, longitudeBam: number, altitudeM: number): number;
  fc_reset(): void;
  fc_update(dt: number): void;
}

export interface FlightCore {
  setParams(params: FlightParams): void;
  reset(): void;
  update(sensors: SensorFrame, target: ControlTarget, dt: number): FlightOutput;
  // False, keeping the old mission, for more than FLIGHT_MISSION_CAPACITY waypoints or one that does
  // not check. `current` is the waypoint to fly next, clamped into the list.
  loadMission(waypoints: readonly Waypoint[], current: number): boolean;
  // The waypoints the core holds; the index it flies next is in each output.
  mission(): Waypoint[];
  // The core's conversion to world NED from home, for comparing with the TS geodesy; null for a home
  // whose latitude is out of range.
  nedFromHome(home: Pick<Waypoint, 'latitudeBam' | 'longitudeBam'>, point: Waypoint): Vec3 | null;
  layout(): number[];
  values(): number[];
  // Type, payload size, item size, most items and reserved for each message, in table order.
  messages(): number[];
  // The contract description's bytes as the core holds them, and their hash.
  schema(): Uint8Array;
  contractHash(): number;
}

export async function createFlightCore(wasm: ArrayBuffer | ArrayBufferView): Promise<FlightCore> {
  const { instance } = await wasmHost.instantiate(wasm);
  const ex = instance.exports as unknown as Exports;
  ex._initialize();
  // An i32 parameter or field would take any other number modulo 2^32, so a bad angle could pass as
  // a valid one.
  const checkBinaryAngle = (value: number, what: string) => {
    if (!(Number.isInteger(value) && value >= -(2 ** 31) && value < 2 ** 31)) {
      throw new Error(`${what} must be a whole number in [-2^31, 2^31), got ${value}`);
    }
  };
  // Linked with ALLOW_MEMORY_GROWTH=0, so the buffer is never detached and one view stays valid.
  const view = new DataView(ex.memory.buffer);
  const [sensorsPtr, paramsPtr, targetPtr, outputPtr, missionPtr] = [ex.fc_sensors(), ex.fc_params(), ex.fc_target(), ex.fc_output(), ex.fc_mission()];
  const table = (ptr: number, length: number) => Array.from({ length }, (_, i) => view.getUint32(ptr + i * 4, true));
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

    loadMission(waypoints, current) {
      if (!Number.isInteger(current) || current < 0) throw new Error(`current must be a whole number from 0, got ${current}`);
      // Past capacity a write would run over whatever the module keeps after the buffer.
      if (waypoints.length > FLIGHT_MISSION_CAPACITY) return false;
      waypoints.forEach((waypoint, i) => {
        checkBinaryAngle(waypoint.latitudeBam, `waypoints[${i}].latitudeBam`);
        checkBinaryAngle(waypoint.longitudeBam, `waypoints[${i}].longitudeBam`);
        // Only the scratch buffer: the mission changes once the core takes the whole load.
        writeWaypoint(view, missionPtr + i * STRUCT_SIZE.Waypoint, waypoint);
      });
      // The module takes it modulo 2^32, so a larger one would wrap rather than clamp.
      return ex.fc_load_mission(waypoints.length, Math.min(current, 0xffffffff)) !== 0;
    },

    mission() {
      const ptr = ex.fc_mission_items();
      return Array.from({ length: ex.fc_mission_count() }, (_, i) => readWaypoint(view, ptr + i * STRUCT_SIZE.Waypoint));
    },

    nedFromHome(home, point) {
      checkBinaryAngle(home.latitudeBam, 'home.latitudeBam');
      checkBinaryAngle(home.longitudeBam, 'home.longitudeBam');
      checkBinaryAngle(point.latitudeBam, 'point.latitudeBam');
      checkBinaryAngle(point.longitudeBam, 'point.longitudeBam');
      const ptr = ex.fc_geo_ned(home.latitudeBam, home.longitudeBam, point.latitudeBam, point.longitudeBam, point.altitudeM);
      return ptr === 0 ? null : readVec3(view, ptr);
    },

    layout() {
      return table(ex.fc_layout(), ex.fc_layout_len());
    },

    values() {
      return table(ex.fc_values(), ex.fc_values_len());
    },

    messages() {
      return table(ex.fc_messages(), ex.fc_messages_len());
    },

    schema() {
      return new Uint8Array(ex.memory.buffer, ex.fc_schema(), ex.fc_schema_len()).slice();
    },

    contractHash() {
      return ex.fc_contract_hash() >>> 0;
    },
  };
}
