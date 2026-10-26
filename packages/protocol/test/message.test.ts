import { describe, expect, it } from 'vitest';

import {
  checkMessage,
  CONTRACT_MESSAGE_TABLE,
  decodeMessage,
  encodeFrame,
  encodeMessage,
  FRAME_MAX_PAYLOAD,
  FRAME_SCHEMA_CHUNK_MAX,
  FrameParser,
  MESSAGE_TYPE_ARM,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_DISARM,
  MESSAGE_TYPE_ERROR,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_HEARTBEAT,
  MESSAGE_TYPE_LOG,
  MESSAGE_TYPE_MARKER,
  MESSAGE_TYPE_MISSION_LOAD,
  MESSAGE_TYPE_PARAMETER_GET,
  MESSAGE_TYPE_PARAMETER_SET,
  MESSAGE_TYPE_RESET,
  MESSAGE_TYPE_SCHEMA,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGES,
  messageTable,
  STRUCT_SIZE,
  type Message,
  type MessageVerdict,
  type Waypoint,
} from '../src/index';
import { crc32 } from '../src/frame';
import { sample, sampleMessages, tickMessages } from './messages';

const RESERVED = [MESSAGE_TYPE_HEARTBEAT, MESSAGE_TYPE_ARM, MESSAGE_TYPE_DISARM, MESSAGE_TYPE_PARAMETER_GET, MESSAGE_TYPE_PARAMETER_SET, MESSAGE_TYPE_LOG, MESSAGE_TYPE_ERROR];
const UNKNOWN = [0, 12, 15, 22, 0xee, 255];
const waypoints = (count: number) => Array.from({ length: count }, (_, i) => sample('Waypoint', i).value as unknown as Waypoint);
const mission = (count: number): Message => ({ type: MESSAGE_TYPE_MISSION_LOAD, payload: { current: 1 }, items: waypoints(count) });
const schemaChunk = (bytes: number): Message => ({ type: MESSAGE_TYPE_SCHEMA, payload: { offset: 0, totalLength: bytes }, items: new Uint8Array(bytes).fill(0x20) });

describe('encodeMessage and decodeMessage', () => {
  it.each(sampleMessages().map((s) => [MESSAGES.find((r) => r.type === s.message.type)?.name, s] as const))(
    'round-trip %s, f32s rounded as writeX rounds them',
    (_, { message, decoded }) => {
      const bytes = encodeMessage(message);
      expect(decodeMessage(message.type, bytes)).toEqual(decoded);
      // Decoding never holds on to the bytes it was given.
      const copy = decodeMessage(message.type, bytes);
      bytes.fill(0);
      expect(copy).toEqual(decoded);
    },
  );

  it('lays a payload out as C does: the struct, then its items back to back', () => {
    const bytes = encodeMessage(mission(2));
    expect(bytes.length).toBe(STRUCT_SIZE.MissionLoad + 2 * STRUCT_SIZE.Waypoint);
    const view = new DataView(bytes.buffer);
    expect(view.getUint32(0, true)).toBe(1);
    expect(view.getInt32(4 + STRUCT_SIZE.Waypoint, true)).toBe(waypoints(2)[1]?.latitudeBam);
    expect(encodeMessage({ type: MESSAGE_TYPE_RESET })).toEqual(new Uint8Array(0));
  });

  it("takes a mission's item count from its length, and refuses one that does not divide or holds more than 32", () => {
    const three = encodeMessage(mission(3));
    expect(decodeMessage(MESSAGE_TYPE_MISSION_LOAD, three)).toMatchObject({ items: { length: 3 } });
    expect(decodeMessage(MESSAGE_TYPE_MISSION_LOAD, encodeMessage(mission(0)))).toEqual({ type: MESSAGE_TYPE_MISSION_LOAD, payload: { current: 1 }, items: [] });
    expect(decodeMessage(MESSAGE_TYPE_MISSION_LOAD, encodeMessage(mission(32)))).toMatchObject({ items: { length: 32 } });
    expect(() => decodeMessage(MESSAGE_TYPE_MISSION_LOAD, new Uint8Array(three.length + 5))).toThrow('MESSAGE_TYPE_MISSION_LOAD: 45 bytes is the wrong length');
    expect(() => decodeMessage(MESSAGE_TYPE_MISSION_LOAD, new Uint8Array(4 + 12 * 33))).toThrow('MESSAGE_TYPE_MISSION_LOAD: 400 bytes is the wrong length');
    expect(() => decodeMessage(MESSAGE_TYPE_MISSION_LOAD, new Uint8Array(3))).toThrow('3 bytes is the wrong length');
    expect(() => encodeMessage(mission(33))).toThrow('MESSAGE_TYPE_MISSION_LOAD: 400 bytes is the wrong length');
  });

  it('carries a schema chunk of up to 1016 bytes', () => {
    expect(FRAME_SCHEMA_CHUNK_MAX).toBe(1016);
    const full = encodeMessage(schemaChunk(1016));
    expect(full.length).toBe(FRAME_MAX_PAYLOAD);
    expect(decodeMessage(MESSAGE_TYPE_SCHEMA, full)).toEqual(schemaChunk(1016));
    expect(() => encodeMessage(schemaChunk(1017))).toThrow('a payload of 1025 bytes is over FRAME_MAX_PAYLOAD (1024)');
  });
});

describe('refusals', () => {
  const payload = (type: number) => new Uint8Array(CONTRACT_MESSAGE_TABLE.get(type)?.size ?? 0);

  it.each(RESERVED)('refuse the reserved type %i, in encodeFrame, encodeMessage and decodeMessage', (type) => {
    const name = CONTRACT_MESSAGE_TABLE.get(type)?.name;
    expect(() => encodeFrame(type, 0, 0, new Uint8Array(0))).toThrow(`${name}: reserved, so nothing encodes or decodes it`);
    expect(() => encodeMessage({ type } as unknown as Message)).toThrow(`${name}: reserved`);
    expect(() => decodeMessage(type, new Uint8Array(0))).toThrow(`${name}: reserved`);
  });

  it.each(UNKNOWN)('refuse the unknown type %i', (type) => {
    expect(() => encodeFrame(type, 0, 0, new Uint8Array(0))).toThrow(`message type ${type}: not in the contract`);
    expect(() => encodeMessage({ type } as unknown as Message)).toThrow(`message type ${type}: not in the contract`);
    expect(() => decodeMessage(type, new Uint8Array(0))).toThrow(`message type ${type}: not in the contract`);
  });

  it('refuse a payload over the maximum and a wrong length for a known type', () => {
    expect(() => encodeFrame(MESSAGE_TYPE_SCHEMA, 0, 0, new Uint8Array(FRAME_MAX_PAYLOAD + 1))).toThrow('over FRAME_MAX_PAYLOAD');
    expect(() => encodeFrame(MESSAGE_TYPE_FLIGHT_OUTPUT, 0, 0, new Uint8Array(STRUCT_SIZE.TickOutput + 4))).toThrow('MESSAGE_TYPE_FLIGHT_OUTPUT: 192 bytes is the wrong length');
    expect(() => encodeFrame(MESSAGE_TYPE_FLIGHT_OUTPUT, 0, 0, new Uint8Array(STRUCT_SIZE.TickOutput - 1))).toThrow('187 bytes is the wrong length');
    expect(() => encodeFrame(MESSAGE_TYPE_RESET, 0, 0, new Uint8Array(1))).toThrow('MESSAGE_TYPE_RESET: 1 bytes is the wrong length');
    expect(encodeFrame(MESSAGE_TYPE_SCHEMA, 0, 0, new Uint8Array(FRAME_MAX_PAYLOAD))).toHaveLength(FRAME_MAX_PAYLOAD + 18);
    expect(encodeFrame(MESSAGE_TYPE_CONTROL_TARGET, 0, 0, payload(MESSAGE_TYPE_CONTROL_TARGET))).toHaveLength(58);
  });

  it('refuse a message missing its payload or items, or carrying what its type takes none of', () => {
    const [sensor] = tickMessages(2);
    expect(() => encodeMessage({ type: MESSAGE_TYPE_SENSOR_FRAME } as Message)).toThrow('MESSAGE_TYPE_SENSOR_FRAME: needs its TickInput payload');
    expect(() => encodeMessage({ type: MESSAGE_TYPE_MISSION_LOAD, payload: { current: 0 } } as Message)).toThrow(
      'MESSAGE_TYPE_MISSION_LOAD: needs its items, an empty list for none',
    );
    expect(() => encodeMessage({ type: MESSAGE_TYPE_SCHEMA, payload: { offset: 0, totalLength: 0 } } as Message)).toThrow('MESSAGE_TYPE_SCHEMA: needs its items');
    expect(() => encodeMessage({ type: MESSAGE_TYPE_RESET, payload: { current: 0 } } as unknown as Message)).toThrow('MESSAGE_TYPE_RESET: takes no payload');
    expect(() => encodeMessage({ ...sensor, items: [] } as unknown as Message)).toThrow('MESSAGE_TYPE_SENSOR_FRAME: takes no items');
    expect(() => encodeMessage({ type: MESSAGE_TYPE_RESET, items: new Uint8Array(0) } as unknown as Message)).toThrow('MESSAGE_TYPE_RESET: takes no items');
  });

  it.each([-1, 2 ** 32, 1.5, Number.NaN])('refuse a sequence or timestamp of %d', (bad) => {
    const reset = new Uint8Array(0);
    expect(() => encodeFrame(MESSAGE_TYPE_RESET, bad, 0, reset)).toThrow(`sequence must be a whole number in [0, 2^32), got ${bad}`);
    expect(() => encodeFrame(MESSAGE_TYPE_RESET, 0, bad, reset)).toThrow(`timestampUs must be a whole number in [0, 2^32), got ${bad}`);
  });
});

describe('checkMessage', () => {
  const verdict = (type: number, length: number) => checkMessage(CONTRACT_MESSAGE_TABLE, type, length);

  it('passes each known type at its length, and no other', () => {
    for (const row of MESSAGES.filter((r) => !r.reserved && r.itemSize === 0)) {
      expect(verdict(row.type, row.size), row.name).toBe('ok');
      expect(verdict(row.type, row.size + 1), row.name).toBe('wrongLength');
      if (row.size > 0) expect(verdict(row.type, row.size - 1), row.name).toBe('wrongLength');
    }
  });

  it('passes whole items up to their maximum', () => {
    expect([0, 1, 32].map((n) => verdict(MESSAGE_TYPE_MISSION_LOAD, 4 + 12 * n))).toEqual(['ok', 'ok', 'ok']);
    expect([3, 4 + 6, 4 + 12 * 33].map((n) => verdict(MESSAGE_TYPE_MISSION_LOAD, n))).toEqual(['wrongLength', 'wrongLength', 'wrongLength']);
    expect([8, 9, 8 + 1016].map((n) => verdict(MESSAGE_TYPE_SCHEMA, n))).toEqual(['ok', 'ok', 'ok']);
    expect([7, 8 + 1017].map((n) => verdict(MESSAGE_TYPE_SCHEMA, n))).toEqual(['wrongLength', 'wrongLength']);
  });

  it('counts the unknown and the reserved types, which pass as reserved, undecoded', () => {
    expect(UNKNOWN.map((type) => verdict(type, 0))).toEqual(UNKNOWN.map(() => 'unknown'));
    expect(RESERVED.map((type) => verdict(type, 0))).toEqual(RESERVED.map(() => 'reserved'));
    expect(RESERVED.map((type) => verdict(type, 13))).toEqual(RESERVED.map(() => 'reserved'));
  });

  it('drops a known type at the wrong length, and the next frame decodes', () => {
    // Built by hand: encodeFrame refuses it.
    const wrong = new Uint8Array(14 + 192 + 4);
    const view = new DataView(wrong.buffer);
    wrong.set([0xf5, 0xc1, 1, MESSAGE_TYPE_FLIGHT_OUTPUT]);
    view.setUint16(4, 192, true);
    view.setUint32(14 + 192, crc32(wrong.subarray(2, 14 + 192)), true);
    const [sensor] = tickMessages(5);
    const parser = new FrameParser();
    parser.push(wrong);
    parser.push(encodeFrame(MESSAGE_TYPE_SENSOR_FRAME, 1, 0, encodeMessage(sensor ?? { type: MESSAGE_TYPE_RESET })));
    parser.finish();
    const counts: Partial<Record<MessageVerdict, number>> = {};
    const decoded: Message[] = [];
    for (let result = parser.next(); result !== undefined; result = parser.next()) {
      if (result.kind !== 'frame') continue;
      const { type, payload } = result.frame;
      const v = checkMessage(CONTRACT_MESSAGE_TABLE, type, payload.length);
      counts[v] = (counts[v] ?? 0) + 1;
      if (v === 'ok') decoded.push(decodeMessage(type, payload));
    }
    expect(counts).toEqual({ wrongLength: 1, ok: 1 });
    expect(decoded).toHaveLength(1);
    expect(decoded[0]?.type).toBe(MESSAGE_TYPE_SENSOR_FRAME);
  });

  it("checks against the stream's own table: one giving FLIGHT_OUTPUT 4 more bytes passes that frame", () => {
    const wider = messageTable(MESSAGES.map((row) => (row.type === MESSAGE_TYPE_FLIGHT_OUTPUT ? { ...row, size: row.size + 4 } : row)));
    expect(checkMessage(wider, MESSAGE_TYPE_FLIGHT_OUTPUT, STRUCT_SIZE.TickOutput + 4)).toBe('ok');
    expect(checkMessage(wider, MESSAGE_TYPE_FLIGHT_OUTPUT, STRUCT_SIZE.TickOutput)).toBe('wrongLength');
    expect(checkMessage(wider, MESSAGE_TYPE_MARKER, STRUCT_SIZE.Marker)).toBe('ok');
    expect(checkMessage(CONTRACT_MESSAGE_TABLE, MESSAGE_TYPE_FLIGHT_OUTPUT, STRUCT_SIZE.TickOutput + 4)).toBe('wrongLength');
  });
});
