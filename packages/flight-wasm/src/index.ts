import {
  FLIGHT_MISSION_CAPACITY,
  FRAME_MAX_PAYLOAD,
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
  type FrameFault,
  type MessageVerdict,
  type ParseResult,
  type ParserCounters,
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
  fc_core_id(): number;
  fc_source_id(): number;
  fc_core_platform(): number;
  fc_frame_payload(): number;
  fc_frame_out(): number;
  fc_frame_encode(type: number, sequence: number, timestampUs: number, length: number): number;
  fc_frame_check_message(type: number, length: number): number;
  fc_frame_parser_init(): void;
  fc_frame_parser_push(byte: number): number;
  fc_frame_parser_finish(): void;
  fc_frame_parser_next(): number;
  fc_frame_result(): number;
  fc_frame_counters(): number;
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
  // What a log names this core by (docs/milestones/m5.md, Core identity): the sources with the
  // build, the sources alone, and a CorePlatform value.
  readonly coreId: number;
  readonly sourceId: number;
  readonly platform: number;
}

async function instantiate(wasm: ArrayBuffer | ArrayBufferView): Promise<Exports> {
  const { instance } = await wasmHost.instantiate(wasm);
  const ex = instance.exports as unknown as Exports;
  ex._initialize();
  return ex;
}

export async function createFlightCore(wasm: ArrayBuffer | ArrayBufferView): Promise<FlightCore> {
  const ex = await instantiate(wasm);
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

    coreId: ex.fc_core_id() >>> 0,
    sourceId: ex.fc_source_id() >>> 0,
    platform: ex.fc_core_platform(),
  };
}

// flight-core's C frame codec, run in its own module instance so it can be held against the TS one
// in packages/protocol: the encoder, the message check and the parser, fed one byte at a time.
export interface CoreFrameCodec {
  // Null where the TS encoder throws.
  encode(type: number, sequence: number, timestampUs: number, payload: Uint8Array): Uint8Array | null;
  checkMessage(type: number, length: number): MessageVerdict;
  // The module's one parser, emptied.
  parser(): CoreFrameParser;
}

export interface CoreFrameParser {
  // False, dropping the byte, after finish until drained, or while full.
  push(byte: number): boolean;
  finish(): void;
  // A frame's payload is a copy.
  next(): ParseResult | undefined;
  counters(): ParserCounters;
}

// In the order of the C enums in flight_core/frame.h.
const FAULTS: readonly FrameFault[] = ['noSync', 'badVersion', 'badLength', 'badCrc', 'incomplete'];
const VERDICTS: readonly MessageVerdict[] = ['ok', 'wrongLength', 'unknown', 'reserved'];
const RESULT_FRAME = 0;
const RESULT_FAULT = 1;

export async function createCoreFrameCodec(wasm: ArrayBuffer | ArrayBufferView): Promise<CoreFrameCodec> {
  const ex = await instantiate(wasm);
  const memory = new Uint8Array(ex.memory.buffer);
  const view = new DataView(ex.memory.buffer);
  const word = (ptr: number, i: number) => view.getUint32(ptr + 4 * i, true);
  const [payloadPtr, outPtr, resultPtr, countersPtr] = [ex.fc_frame_payload(), ex.fc_frame_out(), ex.fc_frame_result(), ex.fc_frame_counters()];
  const name = <T>(names: readonly T[], value: number): T => {
    const found = names[value];
    if (found === undefined) throw new Error(`the core gave ${value}, which names nothing`);
    return found;
  };
  // The exports take i32s, which would wrap an out-of-range number, or truncate a fraction, into one
  // that encodes.
  const isU32 = (value: number) => Number.isInteger(value) && value >= 0 && value < 2 ** 32;
  return {
    encode(type, sequence, timestampUs, payload) {
      if (![type, sequence, timestampUs].every(isU32)) return null;
      // Past the buffer the write would run over whatever the module keeps after it; C refuses the
      // length unread.
      if (payload.length <= FRAME_MAX_PAYLOAD) memory.set(payload, payloadPtr);
      const written = ex.fc_frame_encode(type, sequence, timestampUs, payload.length);
      return written === 0 ? null : memory.slice(outPtr, outPtr + written);
    },

    checkMessage(type, length) {
      return name(VERDICTS, ex.fc_frame_check_message(type, length));
    },

    parser() {
      ex.fc_frame_parser_init();
      return {
        push(byte) {
          return ex.fc_frame_parser_push(byte) !== 0;
        },

        finish() {
          ex.fc_frame_parser_finish();
        },

        next() {
          if (ex.fc_frame_parser_next() === 0) return undefined;
          const kind = word(resultPtr, 0);
          if (kind === RESULT_FRAME) {
            const payload = word(resultPtr, 6);
            const frame = { type: word(resultPtr, 3), sequence: word(resultPtr, 4), timestampUs: word(resultPtr, 5), payload: memory.slice(payload, payload + word(resultPtr, 7)) };
            return { kind: 'frame', frame };
          }
          if (kind === RESULT_FAULT) return { kind: 'fault', fault: name(FAULTS, word(resultPtr, 1)), skipped: word(resultPtr, 2) };
          return { kind: 'truncated', bytes: word(resultPtr, 2) };
        },

        counters() {
          return {
            frames: word(countersPtr, 0),
            skippedBytes: word(countersPtr, 1),
            badVersion: word(countersPtr, 2),
            badLength: word(countersPtr, 3),
            badCrc: word(countersPtr, 4),
            truncatedBytes: word(countersPtr, 5),
          };
        },
      };
    },
  };
}
