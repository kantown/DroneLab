import { readFileSync } from 'node:fs';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';

import { describe, expect, it } from 'vitest';

import { SCHEMA_PATH, type Schema } from '../codegen/generate';
import * as contract from '../src/contract';
import { CONTRACT_HASH, CONTRACT_SCHEMA, fnv1a32, layoutTable, MESSAGES, valuesTable } from '../src/index';
import { description } from './messages';

const root = fileURLToPath(new URL('../../..', import.meta.url));
const schema = JSON.parse(readFileSync(join(root, SCHEMA_PATH), 'utf8')) as Schema;
const exported = contract as unknown as Record<string, unknown>;

describe('CONTRACT_SCHEMA', () => {
  it('gives back every struct size and every scalar offset of the layout table', () => {
    const leaves = (struct: string, base = 0): number[] =>
      (description.structs[struct]?.fields ?? []).flatMap(([, kind, offset]) => (description.structs[kind] ? leaves(kind, base + offset) : [base + offset]));
    const table = Object.entries(description.structs).flatMap(([name, { size }]) => [size, ...leaves(name)]);
    expect(table).toEqual(layoutTable());
    expect(Object.keys(description.structs)).toEqual(schema.structs.map((s) => s.name));
  });

  it("gives each field its kind: its scalar, u32 for an enum, or its struct's name", () => {
    const enums = new Set((schema.enums ?? []).map((e) => e.name));
    for (const struct of schema.structs) {
      const kinds = description.structs[struct.name]?.fields.map(([name, kind]) => [name, kind]);
      expect(kinds, struct.name).toEqual(struct.fields.map((f) => [f.name, enums.has(f.type) ? 'u32' : f.type]));
    }
  });

  it('gives back every value of the values table, each under its name', () => {
    const named = [
      ...Object.values(description.flagSets).flatMap((set) => Object.entries(set).map(([name, bit]) => [name, 2 ** bit] as const)),
      ...Object.values(description.enums).flatMap((e) => Object.entries(e)),
      ...Object.entries(description.constants),
    ];
    expect(named.map(([, value]) => value).sort((a, b) => a - b)).toEqual(valuesTable().sort((a, b) => a - b));
    for (const [name, value] of named) expect(exported[name], name).toBe(value);
  });

  it('holds the message table', () => {
    for (const row of MESSAGES) {
      const listed = description.messages[row.name];
      if (row.reserved) expect(listed, row.name).toEqual({ id: row.type, reserved: true });
      else
        expect(listed, row.name).toEqual({
          id: row.type,
          ...(row.payload === null ? {} : { payload: row.payload }),
          size: row.size,
          ...(row.item === null ? {} : { item: row.item, itemSize: row.itemSize, maxItems: row.maxItems }),
        });
    }
    expect(Object.keys(description.messages)).toEqual(MESSAGES.map((r) => r.name));
  });

  it('holds no doc string', () => {
    const docs = schema.structs.flatMap((s) => [s.doc, ...s.fields.map((f) => f.doc)]).filter((d): d is string => d !== undefined);
    for (const doc of docs) expect(CONTRACT_SCHEMA).not.toContain(doc);
  });

  it('has its FNV-1a 32 as CONTRACT_HASH', () => {
    expect(fnv1a32(new TextEncoder().encode('a'))).toBe(0xe40c292c);
    expect(fnv1a32(new Uint8Array(0))).toBe(0x811c9dc5);
    expect(CONTRACT_HASH).toBe(fnv1a32(new TextEncoder().encode(CONTRACT_SCHEMA)));
  });
});

describe('sets', () => {
  it('names the enum or flag set of every u32 field that holds one, and the description carries it', () => {
    const u32s = Object.entries(description.structs).flatMap(([struct, { fields }]) =>
      fields.filter(([, kind]) => kind === 'u32').map(([name, , , holds]) => `${struct}.${name}${holds ? ` ${holds}` : ''}`),
    );
    expect(u32s).toEqual([
      'SensorFrame.fresh SensorFresh',
      'EstimatorParams.align_samples',
      'ControlTarget.mode FlightMode',
      'FlightOutput.flags FlightFlags',
      'FlightOutput.mission_index',
      'LogStart.format_version',
      'LogStart.contract_hash',
      'LogStart.core_id',
      'LogStart.source_id',
      'LogStart.session_id',
      'LogStart.platform CorePlatform',
      'LogStart.source LogSource',
      'LogStart.scenario_hash',
      'LogStart.flags LogFlags',
      'SchemaChunk.offset',
      'SchemaChunk.total_length',
      'TickInput.tick',
      'TickOutput.tick',
      'MissionLoad.current',
      'SimTruth.tick',
      'SimTruth.flags SimTruthFlags',
      'Marker.tick',
      'Marker.kind MarkerKind',
      'Heartbeat.contract_hash',
      'Arm.mode ArmMode',
      'ErrorReport.code ErrorCode',
      'ErrorReport.sequence',
      'ErrorReport.detail',
      'DeviceInfo.board Board',
      'DeviceInfo.mcu_id_code',
      'DeviceInfo.unique_id_0',
      'DeviceInfo.unique_id_1',
      'DeviceInfo.unique_id_2',
      'DeviceInfo.flash_size_kb',
      'DeviceInfo.clock_hz',
      'DeviceInfo.firmware_id',
      'DeviceInfo.capabilities DeviceCapabilities',
      'DeviceInfo.loop_rate_hz',
      'DeviceInfo.reset_cause ResetCause',
      'DeviceInfo.boot_count',
      'DeviceInfo.servo_min_us',
      'DeviceInfo.servo_max_us',
      'DeviceInfo.baud_rate',
      'DiagStatus.state BenchState',
      'DiagStatus.disarm_reason DisarmReason',
      'DiagStatus.flags DiagFlags',
      'DiagStatus.uptime_ms',
      'DiagStatus.loop_steps',
      'DiagStatus.period_min_ns',
      'DiagStatus.period_max_ns',
      'DiagStatus.period_mean_ns',
      'DiagStatus.busy_max_ns',
      'DiagStatus.overruns',
      'DiagStatus.frames_received',
      'DiagStatus.bad_crc',
      'DiagStatus.skipped_bytes',
      'DiagStatus.uart_overruns',
      'DiagStatus.sequence_gaps',
      'DiagStatus.frames_dropped',
      'DiagStatus.button_presses',
      'DiagStatus.servo_pulse_us',
      'DiagStatus.i2c_errors',
      'DiagStatus.imu_rate_hz',
      'ImuSample.step',
      'ImuSample.flags ImuSampleFlags',
      'ImuStream.rate_hz',
      'I2cScanResult.answered_0',
      'I2cScanResult.answered_1',
      'I2cScanResult.answered_2',
      'I2cScanResult.answered_3',
      'I2cScanResult.who_am_i',
      'ServoSet.channel',
      'ServoSet.pulse_us',
      'LedSet.mode LedMode',
      'HilStatus.state HilState',
      'HilStatus.disarm_reason DisarmReason',
      'HilStatus.flags HilFlags',
      'HilStatus.uptime_ms',
      'HilStatus.updates',
      'HilStatus.last_tick',
      'HilStatus.compute_min_ns',
      'HilStatus.compute_mean_ns',
      'HilStatus.compute_max_ns',
      'HilStatus.loop_steps',
      'HilStatus.period_min_ns',
      'HilStatus.period_max_ns',
      'HilStatus.period_mean_ns',
      'HilStatus.busy_max_ns',
      'HilStatus.overruns',
      'HilStatus.stale_ticks',
      'HilStatus.skipped_inputs',
      'HilStatus.input_age_mean_us',
      'HilStatus.input_age_max_us',
      'HilStatus.frames_received',
      'HilStatus.bad_crc',
      'HilStatus.skipped_bytes',
      'HilStatus.uart_overruns',
      'HilStatus.sequence_gaps',
      'HilStatus.frames_dropped',
      'HilStatus.button_presses',
      'HilTick.step',
      'HilTick.input_tick',
      'HilTick.input_age_us',
      'HilTick.compute_ns',
      'HilTick.flags FlightFlags',
    ]);
    expect(Object.keys(description.flagSets)).toEqual(['FlightFlags', 'SensorFresh', 'LogFlags', 'SimTruthFlags', 'DiagFlags', 'ImuSampleFlags', 'DeviceCapabilities', 'HilFlags']);
  });
});

describe('frozen', () => {
  // A reader needs these before it has any description: changing one breaks every log already written.
  it('keeps the frame constants, LogStart, SchemaChunk, their ids and the values LogStart holds', () => {
    expect(description.constants).toMatchObject({
      FRAME_SYNC_FIRST: 0xf5,
      FRAME_SYNC_SECOND: 0xc1,
      FRAME_VERSION: 1,
      FRAME_HEADER_SIZE: 14,
      FRAME_CRC_SIZE: 4,
      FRAME_MAX_PAYLOAD: 1024,
      FRAME_SCHEMA_CHUNK_MAX: 1016,
    });
    expect(description.messages.MESSAGE_TYPE_LOG_START).toEqual({ id: 2, payload: 'LogStart', size: 52 });
    expect(description.messages.MESSAGE_TYPE_SCHEMA).toEqual({ id: 3, payload: 'SchemaChunk', size: 8, item: 'u8', itemSize: 1, maxItems: 1016 });
    expect(description.structs.LogStart).toEqual({
      size: 52,
      fields: [
        ['format_version', 'u32', 0],
        ['contract_hash', 'u32', 4],
        ['core_id', 'u32', 8],
        ['source_id', 'u32', 12],
        ['session_id', 'u32', 16],
        ['platform', 'u32', 20, 'CorePlatform'],
        ['source', 'u32', 24, 'LogSource'],
        ['scenario_hash', 'u32', 28],
        ['control_dt_s', 'f32', 32],
        ['origin_latitude_bam', 'i32', 36],
        ['origin_longitude_bam', 'i32', 40],
        ['origin_altitude_m', 'f32', 44],
        ['flags', 'u32', 48, 'LogFlags'],
      ],
    });
    expect(description.structs.SchemaChunk).toEqual({ size: 8, fields: [['offset', 'u32', 0], ['total_length', 'u32', 4]] });
    expect(description.enums.CorePlatform).toMatchObject({ CORE_PLATFORM_UNKNOWN: 0, CORE_PLATFORM_NATIVE: 1, CORE_PLATFORM_WASM: 2, CORE_PLATFORM_STM32: 3 });
    expect(description.enums.LogSource).toMatchObject({ LOG_SOURCE_SIM: 0, LOG_SOURCE_HIL: 1, LOG_SOURCE_FLIGHT: 2, LOG_SOURCE_BENCH: 3 });
    expect(description.flagSets.LogFlags).toMatchObject({ LOG_FLAG_ORIGIN: 0, LOG_FLAG_ZERO_SIGNS_LOST: 1 });
  });

  // Two contracts must always recognise each other, and always be able to stop.
  it('keeps HEARTBEAT and DISARM, and what HEARTBEAT carries', () => {
    expect(description.messages.MESSAGE_TYPE_HEARTBEAT).toEqual({ id: 1, payload: 'Heartbeat', size: 4 });
    expect(description.structs.Heartbeat).toEqual({ size: 4, fields: [['contract_hash', 'u32', 0]] });
    expect(description.messages.MESSAGE_TYPE_DISARM).toEqual({ id: 17, size: 0 });
  });
});
