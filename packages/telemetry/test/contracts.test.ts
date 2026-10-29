import { readFileSync } from 'node:fs';

import {
  ARM_MODE_BENCH,
  CONTRACT_HASH,
  CONTRACT_SCHEMA,
  CORE_PLATFORM_STM32,
  DEVICE_CAPABILITY_BUTTON,
  DEVICE_CAPABILITY_I2C_SCAN,
  DEVICE_CAPABILITY_IMU,
  DEVICE_CAPABILITY_LED,
  DEVICE_CAPABILITY_SERVO,
  ERROR_NOT_ARMED,
  FLIGHT_FLAG_FAILSAFE,
  FLIGHT_FLAG_NO_HEADING,
  FLIGHT_MODE_MISSION,
  FRAME_CRC_SIZE,
  FRAME_HEADER_SIZE,
  LOG_SOURCE_BENCH,
  LOG_SOURCE_HIL,
  MARKER_KIND_KICK,
  MESSAGES,
  MESSAGE_TYPE_ARM,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_DEVICE_INFO,
  MESSAGE_TYPE_DIAG_STATUS,
  MESSAGE_TYPE_DISARM,
  MESSAGE_TYPE_ERROR,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_HEARTBEAT,
  MESSAGE_TYPE_HIL_STATUS,
  MESSAGE_TYPE_HIL_TICK,
  MESSAGE_TYPE_I2C_SCAN_RESULT,
  MESSAGE_TYPE_IMU_SAMPLE,
  MESSAGE_TYPE_LED_SET,
  MESSAGE_TYPE_LOG,
  MESSAGE_TYPE_LOG_START,
  MESSAGE_TYPE_MARKER,
  MESSAGE_TYPE_MISSION_LOAD,
  MESSAGE_TYPE_RESET,
  MESSAGE_TYPE_SCHEMA,
  MESSAGE_TYPE_SERVO_SET,
  MESSAGE_TYPE_SIM_TRUTH,
  SIM_TRUTH_FLAG_CONTACT,
  decodeMessage,
  fnv1a32,
  type Message,
} from '@dronelab/protocol';
import { createRng } from '@dronelab/sim-sensors';
import { describe, expect, it } from 'vitest';

import {
  Link,
  LogContract,
  LogReader,
  MockTransport,
  OWN_DESCRIPTION,
  ReplayTransport,
  TelemetryModel,
  compareRuns,
  leaves,
  parseDescription,
  readLog,
  type ContractDescription,
  type LinkOptions,
  type LogModel,
  type ReadLogResult,
  type TickView,
  type TimedChunk,
} from '../src';
import { changed, contractOf, encodeByName, foreignLog, laidOut, offsetOf, type Raw } from './contracts';
import { DT_US, bytesOf, concat, flipped, framesOf, logStart, rawFrame, rearranged, sample, simMessages, writeLog, type ParsedFrame, type Timed } from './logs';

function read(bytes: Uint8Array): Extract<ReadLogResult, { ok: true }> {
  const result = readLog(bytes);
  if (!result.ok) throw new Error(result.reason);
  return result;
}

const ticksOf = (model: LogModel): TickView[] => Array.from({ length: model.tickCount }, (_, i) => model.tick(i));

function player(chunks: readonly TimedChunk[], options: LinkOptions) {
  const replay = new ReplayTransport(chunks);
  const link = new Link(replay, options);
  return { replay, link, telemetry: new TelemetryModel(link) };
}

function playThrough(chunks: readonly TimedChunk[], options: LinkOptions) {
  const played = player(chunks, options);
  played.replay.seek(played.replay.endUs);
  return played;
}

// Sends bytes in pieces on a fault-free line, to a link at the far end.
function feed(pieces: readonly Uint8Array[], options: LinkOptions = {}) {
  const [a, b] = MockTransport.pair();
  const link = new Link(b, options);
  const telemetry = new TelemetryModel(link);
  for (const piece of pieces) a.send(piece);
  a.close();
  return { link, telemetry };
}

const idOf = (description: ContractDescription, type: number) => description.messages[MESSAGES.find((row) => row.type === type)!.name]!.id;

// Each header copy's frames, LOG_START first.
function copiesOf(frames: readonly ParsedFrame[]): ParsedFrame[][] {
  const copies: ParsedFrame[][] = [];
  for (const frame of frames) {
    if (frame.type === MESSAGE_TYPE_LOG_START) copies.push([frame]);
    else if (frame.type === MESSAGE_TYPE_SCHEMA) copies.at(-1)!.push(frame);
  }
  return copies;
}

// The log without the frames `lost` picks from each header copy, by its number.
function losing(bytes: Uint8Array, lost: (copy: number) => readonly number[]): Uint8Array {
  const gone = new Set(copiesOf(framesOf(bytes)).flatMap((copy, i) => lost(i).map((at) => copy[at]!.offset)));
  return rearranged(bytes, (frames) => frames.filter((frame) => !gone.has(frame.offset)));
}

const fields = (description: ContractDescription, struct: string) =>
  description.structs[struct]!.fields.map(([name, kind, , holds]) => (holds === undefined ? ([name, kind] as const) : ([name, kind, holds] as const)));

// The contract the Done-when names: FlightOutput gains an f32, renames a field and changes one's
// kind, with its fields reordered; SimTruth loses one; TickInput has its tick last; an enum value, a
// flag bit and message ids, FLIGHT_OUTPUT's among them, are renumbered.
const OLDER = changed((d) => {
  const output = fields(d, 'FlightOutput').map((field) => (field[0] === 'collective' ? (['collective_cmd', 'f32'] as const) : field[0] === 'mission_index' ? (['mission_index', 'i32'] as const) : field));
  const flags = output.find(([name]) => name === 'flags')!;
  d.structs.FlightOutput = laidOut(d, [flags, ['thrust_estimate_n', 'f32'], ...output.filter((field) => field !== flags)]);
  d.structs.TickOutput = laidOut(d, fields(d, 'TickOutput'));
  d.structs.TickInput = laidOut(d, fields(d, 'TickInput').reverse());
  d.messages.MESSAGE_TYPE_FLIGHT_OUTPUT!.size = d.structs.TickOutput.size;
  d.structs.SimTruth = laidOut(d, fields(d, 'SimTruth').filter(([name]) => name !== 'velocity_m_s'));
  d.messages.MESSAGE_TYPE_SIM_TRUTH!.size = d.structs.SimTruth.size;
  d.enums.FlightMode!.FLIGHT_MODE_MISSION = 7;
  d.flagSets.FlightFlags!.FLIGHT_FLAG_NO_HEADING = 6;
  d.messages.MESSAGE_TYPE_FLIGHT_OUTPUT!.id = 10;
  d.messages.MESSAGE_TYPE_SIM_TRUTH!.id = 9;
  d.messages.MESSAGE_TYPE_CONTROL_TARGET!.id = 30;
  d.messages.MESSAGE_TYPE_ARM!.id = 45;
});

const TICKS = 400;
const KICK: Timed = { message: { type: MESSAGE_TYPE_MARKER, payload: { tick: 200, kind: MARKER_KIND_KICK, deltaBodyRateRadS: { x: 0.5, y: -0.25, z: 1 } } }, timeUs: 200 * DT_US };
const MISSION: Timed = { message: { type: MESSAGE_TYPE_MISSION_LOAD, payload: { current: 1 }, items: [sample('Waypoint', 3), sample('Waypoint', 4)] }, timeUs: 250 * DT_US };
const RUN: Timed[] = [...simMessages({ ticks: TICKS, targetChanges: [150] }), KICK, MISSION].sort((a, b) => a.timeUs - b.timeUs);
const ARM_US = 100 * DT_US;
// The run, with an ARM, which only the log of another contract holds.
const ARMED: Timed[] = [...RUN.filter((entry) => entry.timeUs < ARM_US), { message: { type: MESSAGE_TYPE_ARM, payload: { mode: ARM_MODE_BENCH } }, timeUs: ARM_US }, ...RUN.filter((entry) => entry.timeUs >= ARM_US)];

const current = read(writeLog(RUN));
// The run as a log from before M8 holds it, with no contact flag.
const BEFORE_M8: Timed[] = RUN.map((entry) =>
  entry.message.type === MESSAGE_TYPE_SIM_TRUTH
    ? { ...entry, message: { ...entry.message, payload: { ...entry.message.payload, flags: entry.message.payload.flags & ~SIM_TRUTH_FLAG_CONTACT } } }
    : entry,
);
const beforeM8 = read(writeLog(BEFORE_M8));
const olderBytes = foreignLog(OLDER, ARMED);
const older = read(olderBytes);

// A tick of the current run as the older log holds it.
function asOlder(view: TickView): TickView {
  const output = { ...view.output };
  delete output.collective;
  delete output.missionIndex;
  const truth = { ...view.truth };
  delete truth.velocityMS;
  return { ...view, output, truth };
}

describe('a log under an older contract', () => {
  it('reads every FLIGHT_OUTPUT, of a length this contract does not have, by name', () => {
    const outputs = framesOf(olderBytes).filter((frame) => frame.type === idOf(OLDER.description, MESSAGE_TYPE_FLIGHT_OUTPUT));
    expect(outputs.length).toBe(TICKS);
    expect(outputs.every((frame) => frame.size - FRAME_HEADER_SIZE - FRAME_CRC_SIZE === 192)).toBe(true);
    expect(MESSAGES.find((row) => row.type === MESSAGE_TYPE_FLIGHT_OUTPUT)!.size).toBe(188);
    expect(older.report).toMatchObject({ wrongLength: 0, unknownType: 0, gaps: [], lostTicks: 0, orphanOutputs: 0 });
    expect(older.model.tickCount).toBe(TICKS);
    expect(ticksOf(older.model).every((view) => view.output !== undefined)).toBe(true);
  });

  it('plays back through ReplayTransport, Link and TelemetryModel with the shared fields equal, the renumbered value and messages read by name', () => {
    const expected = ticksOf(current.model).map(asOlder);
    const { link, telemetry } = playThrough(older.model.chunks(), { log: older.model });
    expect(telemetry.ticks).toStrictEqual(expected);
    expect(ticksOf(older.model)).toStrictEqual(expected);
    expect(link.report).toEqual(older.report);
    expect(telemetry.ticks.filter((view) => view.target?.mode === FLIGHT_MODE_MISSION).length).toBeGreaterThan(0);
    expect(telemetry.ticks.filter((view) => view.output!.flags! & FLIGHT_FLAG_NO_HEADING).length).toBeGreaterThan(0);
    const markers = [{ timeUs: ARM_US, kind: 'arm' }, ...current.model.markers];
    expect(telemetry.markers).toEqual(markers);
    expect(older.model.markers).toEqual(markers);
    expect(older.model.targets.map(({ tick, value }) => [tick, value])).toEqual(current.model.targets.map(({ tick, value }) => [tick, value]));
    expect(older.model.missions.map(({ value }) => value)).toEqual(current.model.missions.map(({ value }) => value));
    expect(older.model.missions.map(({ value }) => value.current)).toEqual([0, 1]);
  });

  it("compares with the same run under this contract field by field, the reader's fields it lacks absent and its own ignored", () => {
    const comparison = compareRuns(current.model.columns, older.model.columns);
    expect(comparison.onlyA).toEqual(['output.collective', 'output.mission_index', 'truth.velocity_m_s.x', 'truth.velocity_m_s.y', 'truth.velocity_m_s.z']);
    expect(comparison.onlyB).toEqual([]);
    const shared = [...current.model.columns.columns].filter(([path, column]) => !comparison.onlyA.includes(path) && !column.flags).map(([path]) => path);
    expect(comparison.fields.map((field) => field.path)).toEqual(shared.sort());
    for (const field of comparison.fields) expect({ path: field.path, compared: field.compared, rms: field.rms, divergence: field.firstDivergence }).toEqual({ path: field.path, compared: TICKS, rms: 0, divergence: undefined });
    expect(comparison.flags.map((flag) => flag.path)).toEqual(['output.flags', 'sensors.fresh', 'truth.flags']);
    for (const flag of comparison.flags) expect(flag).toMatchObject({ compared: TICKS, differing: 0, onlyA: [], onlyB: [] });
    expect(comparison.derived.map((derived) => [derived.path, derived.largest?.value])).toEqual([
      ['output.attitude', 0],
      ['truth.attitude', 0],
      ['output.position_m', 0],
      ['truth.position_m', 0],
    ]);
    expect(Array.from(older.model.columns.columns.get('target.mode')!.values)).toEqual(Array.from(current.model.columns.columns.get('target.mode')!.values));
  });

  it('reports the fields it lacks, adds and changes, once each, in lists of each report its own', () => {
    playThrough(older.model.chunks(), { log: older.model }).link.report.contract.missingFields.push('Nothing.here');
    expect(older.report.contract).toEqual({
      missingFields: ['FlightOutput.collective', 'SimTruth.velocity_m_s'],
      unknownFields: ['FlightOutput.thrust_estimate_n', 'FlightOutput.collective_cmd'],
      changedFields: ['FlightOutput.mission_index'],
      unreadMessages: {},
      unknownValues: {},
      unknownBits: {},
    });
    expect(older.model.description).toBe(OLDER.text);
    expect(older.model.contract.hash).toBe(OLDER.hash);
  });

  it('seeks back and forth to the ticks of a straight play, reporting its fields after each seek', () => {
    const chunks = older.model.chunks();
    const straight = playThrough(chunks, { log: older.model }).telemetry.ticks;
    const rng = createRng(5);
    const { replay, link, telemetry } = player(chunks, { log: older.model });
    for (let i = 0; i < 30; i++) {
      replay.seek(replay.startUs + (rng.uint32() % (replay.endUs - replay.startUs + 1)));
      for (let n = rng.uint32() % 3; n > 0; n--) replay.step();
      expect(link.report.contract.missingFields).toEqual(older.report.contract.missingFields);
    }
    replay.seek(replay.endUs);
    expect(telemetry.ticks).toStrictEqual(straight);
  });

  it('given its header and contract, reports over a faulty line what readLog reports for the same bytes', () => {
    const frames = framesOf(olderBytes);
    const [a, b] = MockTransport.pair({ seed: 3, faults: { drop: 0.01, flip: 2e-5, split: 0.3, duplicate: 0.03 } });
    const received: Uint8Array[] = [];
    b.listen({ onBytes: (piece) => received.push(piece.slice()) });
    const link = new Link(b, { header: older.model.start, contract: older.model.contract });
    const telemetry = new TelemetryModel(link);
    for (const frame of frames) a.send(bytesOf(olderBytes, frame));
    a.close();
    const { model, report } = read(concat(...received));
    expect(report.duplicates + report.gaps.length).toBeGreaterThan(0);
    expect(link.report).toEqual(report);
    expect(telemetry.ticks).toStrictEqual(ticksOf(model));
  });
});

// main's description when M6 began, as an M5 log carries it: ARM and DISARM reserved, so frames
// without a payload.
const M5_TEXT = readFileSync(new URL('./m5-contract.json', import.meta.url), 'utf8');
const M5 = contractOf(JSON.parse(M5_TEXT) as ContractDescription, M5_TEXT);

describe('a log under the M5 contract', () => {
  it('reads and plays through its description, its reserved ARM and DISARM still markers', () => {
    expect(M5.hash).toBe(0x715fe056);
    const endUs = BEFORE_M8.at(-1)!.timeUs;
    const reserved = (type: number, timeUs: number): Raw => ({ raw: { type: idOf(M5.description, type), payload: new Uint8Array() }, timeUs });
    const entries = [
      ...BEFORE_M8.filter((entry) => entry.timeUs < ARM_US),
      reserved(MESSAGE_TYPE_ARM, ARM_US),
      ...BEFORE_M8.filter((entry) => entry.timeUs >= ARM_US),
      reserved(MESSAGE_TYPE_DISARM, endUs),
    ];
    const { model, report } = read(foreignLog(M5, entries));
    expect(report).toMatchObject({ wrongLength: 0, unknownType: 0, gaps: [], reserved: { MESSAGE_TYPE_ARM: 1, MESSAGE_TYPE_DISARM: 1 } });
    expect(ticksOf(model)).toStrictEqual(ticksOf(beforeM8.model));
    const markers = [{ timeUs: ARM_US, kind: 'arm' }, ...beforeM8.model.markers, { timeUs: endUs, kind: 'disarm' }];
    expect(model.markers).toEqual(markers);
    const { link, telemetry } = playThrough(model.chunks(), { log: model });
    expect(link.report).toEqual(report);
    expect(telemetry.ticks).toStrictEqual(ticksOf(model));
    expect(telemetry.markers).toEqual(markers);
  });
});

// main's description when M7 began, as an M6 bench log carries it.
const M6_TEXT = readFileSync(new URL('./m6-contract.json', import.meta.url), 'utf8');
const M6 = contractOf(JSON.parse(M6_TEXT) as ContractDescription, M6_TEXT);

describe('a bench log under the M6 contract', () => {
  it('reads with no fault, and plays its messages through Link as the board sent them', () => {
    expect(M6.hash).toBe(0x26ec5f52);
    const capabilities = DEVICE_CAPABILITY_LED | DEVICE_CAPABILITY_BUTTON | DEVICE_CAPABILITY_SERVO | DEVICE_CAPABILITY_IMU | DEVICE_CAPABILITY_I2C_SCAN;
    const sent: Message[] = [
      { type: MESSAGE_TYPE_DEVICE_INFO, payload: { ...sample('DeviceInfo', 1), capabilities } },
      { type: MESSAGE_TYPE_HEARTBEAT, payload: { contractHash: M6.hash } },
      { type: MESSAGE_TYPE_DIAG_STATUS, payload: sample('DiagStatus', 2) },
      { type: MESSAGE_TYPE_I2C_SCAN_RESULT, payload: sample('I2cScanResult', 3) },
      { type: MESSAGE_TYPE_ARM, payload: { mode: ARM_MODE_BENCH } },
      { type: MESSAGE_TYPE_SERVO_SET, payload: sample('ServoSet', 4) },
      { type: MESSAGE_TYPE_IMU_SAMPLE, payload: sample('ImuSample', 5) },
      { type: MESSAGE_TYPE_LED_SET, payload: sample('LedSet', 6) },
      { type: MESSAGE_TYPE_DISARM },
      { type: MESSAGE_TYPE_ERROR, payload: { code: ERROR_NOT_ARMED, sequence: 41, detail: 0 } },
    ];
    const types = sent.map(({ type }) => type);
    const start = logStart({ contractHash: M6.hash, platform: CORE_PLATFORM_STM32, source: LOG_SOURCE_BENCH });
    const { model, report } = read(foreignLog(M6, sent.map((message, i) => ({ message, timeUs: 100_000 * i })), { start }));
    expect(report).toMatchObject({ wrongLength: 0, unknownType: 0, gaps: [], reserved: {} });
    expect(report.contract).toEqual({ missingFields: [], unknownFields: [], changedFields: [], unreadMessages: {}, unknownValues: {}, unknownBits: {} });
    expect(model.start).toMatchObject({ platform: CORE_PLATFORM_STM32, source: LOG_SOURCE_BENCH });
    const decoded: Message[] = [];
    const { replay, link } = player(model.chunks(), { log: model });
    link.listen({ onMessage: (message) => void (types.includes(message.type) && decoded.push(message as Message)) });
    replay.seek(replay.endUs);
    expect(decoded).toEqual(sent);
  });
});

// main's description when M8 began, as an M7 HIL log carries it: no wind or motors marker, no
// contact flag.
const M7_TEXT = readFileSync(new URL('./m7-contract.json', import.meta.url), 'utf8');
const M7 = contractOf(JSON.parse(M7_TEXT) as ContractDescription, M7_TEXT);

describe('a HIL log under the M7 contract', () => {
  it('reads with no fault, its ticks and markers as this contract reads them, its HIL messages as the board sent them', () => {
    expect(M7.hash).toBe(0xc17ffb09);
    const hil: Message[] = [
      { type: MESSAGE_TYPE_HIL_STATUS, payload: sample('HilStatus', 1) },
      { type: MESSAGE_TYPE_HIL_TICK, payload: sample('HilTick', 2) },
    ];
    const entries = [...BEFORE_M8, ...hil.map((message, i) => ({ message, timeUs: (TICKS + i) * DT_US }))];
    const start = logStart({ contractHash: M7.hash, source: LOG_SOURCE_HIL });
    const { model, report } = read(foreignLog(M7, entries, { start }));
    expect(report).toMatchObject({ wrongLength: 0, unknownType: 0, gaps: [], reserved: {} });
    expect(report.contract).toEqual({ missingFields: [], unknownFields: [], changedFields: [], unreadMessages: {}, unknownValues: {}, unknownBits: {} });
    expect(ticksOf(model)).toStrictEqual(ticksOf(beforeM8.model));
    expect(model.markers).toEqual(beforeM8.model.markers);
    const decoded: Message[] = [];
    const { replay, link } = player(model.chunks(), { log: model });
    link.listen({ onMessage: (message) => void (hil.some(({ type }) => type === message.type) && decoded.push(message as Message)) });
    replay.seek(replay.endUs);
    expect(decoded).toEqual(hil);
  });
});

describe('the decoders by name', () => {
  // The same contract described with other bytes, so read by name.
  const SAME = contractOf(OWN_DESCRIPTION, JSON.stringify(OWN_DESCRIPTION, null, 1));
  const byName = new LogContract(SAME.text);
  const bytes = writeLog(RUN);

  it('are taken only under another hash', () => {
    expect(byName.own).toBe(false);
    expect(LogContract.OWN.own).toBe(true);
    expect(LogContract.OWN.hash).toBe(CONTRACT_HASH);
  });

  it('give for a log under this contract exactly what the generated readers give', () => {
    const frames = framesOf(bytes);
    const kinds = new Set(frames.map((frame) => frame.type));
    for (const type of [MESSAGE_TYPE_LOG_START, MESSAGE_TYPE_SCHEMA, MESSAGE_TYPE_MISSION_LOAD, MESSAGE_TYPE_CONTROL_TARGET, MESSAGE_TYPE_MARKER, MESSAGE_TYPE_SIM_TRUTH]) expect(kinds.has(type)).toBe(true);
    for (const frame of frames) {
      const payload = bytes.subarray(frame.offset + FRAME_HEADER_SIZE, frame.offset + frame.size - FRAME_CRC_SIZE);
      expect(byName.decode(frame.type, payload)).toStrictEqual(decodeMessage(frame.type, payload));
    }
    for (const struct of ['TickInput', 'ControlTarget', 'TickOutput', 'SimTruth']) {
      const strip = ({ path, kind, offset, flags }: ReturnType<typeof leaves>[number]) => ({ path, kind, offset, flags });
      expect(byName.leaves(struct, 'x.').map(strip)).toEqual(leaves(OWN_DESCRIPTION, struct, 'x.').map(strip));
    }
  });

  it('read a log described with other bytes as the generated readers read it under this hash', () => {
    const { model, report } = read(foreignLog(SAME, RUN));
    expect(model.contract.own).toBe(false);
    expect(ticksOf(model)).toStrictEqual(ticksOf(current.model));
    for (const list of ['params', 'targets', 'missions', 'resets', 'markers'] as const) {
      const strip = (change: object) => ({ ...change, frame: undefined });
      expect(model[list].map(strip)).toStrictEqual(current.model[list].map(strip));
    }
    const columns = current.model.columns.columns;
    expect([...model.columns.columns.keys()]).toEqual([...columns.keys()]);
    for (const [path, column] of model.columns.columns) {
      expect(Array.from(column.values), path).toEqual(Array.from(columns.get(path)!.values));
      expect(column.flags, path).toEqual(columns.get(path)!.flags);
    }
    expect(report.contract).toEqual({ missingFields: [], unknownFields: [], changedFields: [], unreadMessages: {}, unknownValues: {}, unknownBits: {} });
  });
});

describe('the description', () => {
  const bytes = foreignLog(OLDER, RUN);
  const reference = ticksOf(read(bytes).model);
  const refusal = `the log's contract 0x${OLDER.hash.toString(16).padStart(8, '0')} has no complete description in any header copy`;

  it('under another contract, takes a chunk lost in the first header from a copy', () => {
    const { model, report } = read(losing(bytes, (copy) => (copy === 0 ? [3] : [])));
    expect(report.lostFrames).toBe(1);
    expect(model.description).toBe(OLDER.text);
    expect(ticksOf(model)).toStrictEqual(reference);
  });

  it('puts together chunks lost from different copies', () => {
    const { model } = read(losing(bytes, (copy) => [copy === 0 ? 2 : 5]));
    expect(ticksOf(model)).toStrictEqual(reference);
  });

  it('keeps the chunks of a copy over those of a later one that hashes otherwise', () => {
    const wrong = OLDER.text.replace('"FLIGHT_MODE_MISSION":7', '"FLIGHT_MODE_MISSION":8');
    expect(wrong.length).toBe(OLDER.text.length);
    const log = foreignLog(OLDER, RUN, { intervalUs: 100 * DT_US, copy: (copy) => (copy === 1 ? wrong : OLDER.text) });
    expect(copiesOf(framesOf(log)).map((copy) => copy.length)).toEqual([13, 13, 13, 13, 13]);
    // The first two lose the chunk at index 6, which only the third brings.
    const { model } = read(losing(log, (copy) => (copy < 2 ? [6] : copy === 2 ? [1, 2, 3, 4, 5, 7, 8, 9, 10, 11, 12] : [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12])));
    expect(model.description).toBe(OLDER.text);
  });

  it('refuses a log with no complete description in any copy, naming the hash', () => {
    expect(readLog(losing(bytes, () => [4]))).toEqual({ ok: false, reason: refusal });
  });

  it("takes the description from the first session's copies only", () => {
    const second = foreignLog(OLDER, RUN, { start: logStart({ sessionId: 0xb0b }) });
    expect(read(concat(bytes, second)).report.restarts).toBe(1);
    expect(readLog(concat(losing(bytes, () => [4]), second))).toEqual({ ok: false, reason: refusal });
  });

  it('under this contract, reads a log with no complete description at all', () => {
    const { model } = read(losing(writeLog(RUN), () => [4]));
    expect(model.description).toBeUndefined();
    expect(ticksOf(model)).toStrictEqual(ticksOf(current.model));
  });

  it('does not use a copy whose description hashes otherwise, and refuses a log with no copy that checks', () => {
    // A whole description, of a contract that lays FlightOutput out otherwise, under OLDER's hash.
    const other = changed((d) => void (d.structs.FlightOutput = laidOut(d, fields(d, 'FlightOutput').reverse()))).text;
    const { model } = read(foreignLog(OLDER, RUN, { copy: (copy) => (copy === 0 ? other : OLDER.text) }));
    expect(model.description).toBe(OLDER.text);
    expect(ticksOf(model)).toStrictEqual(reference);
    expect(readLog(foreignLog(OLDER, RUN, { copy: () => other }))).toEqual({ ok: false, reason: refusal });
  });

  it('refuses a log whose description it cannot read, naming the hash and why', () => {
    for (const [text, why] of [
      ['{"structs":', /JSON/],
      ['{"structs":{},"messages":{}}', /it is not a contract description/],
    ] as const) {
      const contract = contractOf(OWN_DESCRIPTION, text);
      const result = readLog(foreignLog(contract, [], { copy: () => text }));
      expect(result.ok).toBe(false);
      expect(!result.ok && result.reason).toMatch(new RegExp(`^the description of the log's contract 0x${contract.hash.toString(16).padStart(8, '0')} cannot be read: `));
      expect(!result.ok && result.reason).toMatch(why);
    }
  });

  it('refuses, in readLog and Link alike, a description that is not UTF-8 or starts with a BOM', () => {
    const text = new TextEncoder().encode(OLDER.text);
    const notUtf8 = text.slice();
    notUtf8[OLDER.text.indexOf('FLIGHT_MODE_MISSION')] = 0xff;
    for (const [bytes, why] of [
      [notUtf8, /not valid/],
      [concat(Uint8Array.of(0xef, 0xbb, 0xbf), text), /JSON/],
    ] as const) {
      const hash = fnv1a32(bytes);
      const log = foreignLog({ ...OLDER, hash }, RUN, { copy: () => bytes });
      const result = readLog(log);
      expect(result.ok).toBe(false);
      expect(!result.ok && result.reason).toMatch(new RegExp(`^the description of the log's contract 0x${hash.toString(16).padStart(8, '0')} cannot be read: `));
      expect(!result.ok && result.reason).toMatch(why);
      expect(feed([log]).link.report.refusal).toBe(!result.ok && result.reason);
    }
  });

  it('is needed by a LogReader under another contract', () => {
    expect(() => new LogReader(logStart({ contractHash: OLDER.hash }))).toThrow(`the log's contract 0x${OLDER.hash.toString(16).padStart(8, '0')} needs its description`);
    expect(() => new LogReader(logStart({ contractHash: OLDER.hash }), LogContract.OWN)).toThrow(/needs its description/);
    const reader = new LogReader(logStart({ contractHash: OLDER.hash }), new LogContract(OLDER.text));
    expect(reader.finish(new Uint8Array()).model.description).toBe(OLDER.text);
  });

  it('starts a copy at a chunk not past the one before, as the copies of a one-chunk description come', () => {
    const tiny = contractOf(OWN_DESCRIPTION, '{"constants":{"A":1},"enums":{},"flagSets":{},"structs":{},"messages":{}}');
    const entry: Raw = { raw: { type: 40, payload: new Uint8Array() }, timeUs: 0 };
    const log = foreignLog(tiny, [entry], { copy: (copy) => (copy === 0 ? tiny.text.replace('1', '2') : tiny.text) });
    expect(copiesOf(framesOf(log)).map((copy) => copy.length)).toEqual([2, 2]);
    expect(read(log).model.description).toBe(tiny.text);
  });

  it("checks and decodes LOG_START and SCHEMA as frozen, whatever the log's table says of them", () => {
    const contract = changed((d) => {
      d.structs.LogStart = laidOut(d, fields(d, 'LogStart').filter(([name]) => name !== 'flags'));
      d.messages.MESSAGE_TYPE_LOG_START = { id: 12, payload: 'LogStart', size: d.structs.LogStart.size };
      d.messages.MESSAGE_TYPE_BATTERY = { id: MESSAGE_TYPE_SCHEMA, size: 0 };
    });
    const size = contract.description.structs.LogStart!.size;
    const bytes = foreignLog(contract, [...RUN, { raw: { type: 12, payload: new Uint8Array(size) }, timeUs: RUN.at(-1)!.timeUs }]);
    const { model, report } = read(bytes);
    expect(report).toMatchObject({ wrongLength: 0, unknownType: 1, headers: copiesOf(framesOf(bytes)).length, headerMismatches: 0 });
    expect(model.description).toBe(contract.text);
    expect(ticksOf(model)).toStrictEqual(ticksOf(current.model));
    const starts: unknown[] = [];
    const { replay, link } = player(model.chunks(), { log: model });
    link.listen({ onMessage: (message) => void (message.type === MESSAGE_TYPE_LOG_START && starts.push(message)) });
    replay.seek(replay.endUs);
    expect(starts).toEqual(copiesOf(framesOf(bytes)).map(() => ({ type: MESSAGE_TYPE_LOG_START, payload: model.start })));
  });
});

describe('parseDescription', () => {
  const own = () => structuredClone(OWN_DESCRIPTION) as unknown as Record<string, Record<string, unknown>>;
  const malformed = (change: (d: Record<string, Record<string, unknown>>) => void) => {
    const d = own();
    change(d);
    return JSON.stringify(d);
  };
  const struct = (d: Record<string, Record<string, unknown>>, name: string) => d.structs![name] as { size: unknown; fields: unknown[] };
  const message = (d: Record<string, Record<string, unknown>>, name: string) => d.messages![name] as Record<string, unknown>;

  it('takes the generated description', () => {
    expect(parseDescription(CONTRACT_SCHEMA)).toEqual(OWN_DESCRIPTION);
    expect(parseDescription(malformed((d) => void (message(d, 'MESSAGE_TYPE_LOG').size = -1)))).toBeDefined();
  });

  it.each([
    ['not a record', '[]', 'it is not a contract description'],
    ['no structs', malformed((d) => void delete d.structs), 'it is not a contract description'],
    ['no messages', malformed((d) => void delete d.messages), 'it is not a contract description'],
    ['no enums', malformed((d) => void delete d.enums), 'it is not a contract description'],
    ['no flag sets', malformed((d) => void delete d.flagSets), 'it is not a contract description'],
    ['an enum not a record', malformed((d) => void (d.enums!.FlightMode = 3)), 'set FlightMode is malformed'],
    ['a flag set not a record', malformed((d) => void (d.flagSets!.FlightFlags = null)), 'set FlightFlags is malformed'],
    ['a struct not a record', malformed((d) => void (d.structs!.Vec3 = [])), 'struct Vec3 is malformed'],
    ['a struct size not whole', malformed((d) => void (struct(d, 'Vec3').size = 12.5)), 'struct Vec3 is malformed'],
    ['a struct larger than a frame', malformed((d) => void (struct(d, 'Vec3').size = 1025)), 'struct Vec3 is malformed'],
    ['struct fields not a list', malformed((d) => void Object.assign(struct(d, 'Vec3'), { fields: {} })), 'struct Vec3 is malformed'],
    ['a field not a list', malformed((d) => void (struct(d, 'Vec3').fields[0] = 'x')), 'Vec3.undefined is malformed'],
    ['a field name not a string', malformed((d) => void (struct(d, 'Vec3').fields[0] = [1, 'f32', 0])), 'Vec3.1 is malformed'],
    ['a field of an unknown kind', malformed((d) => void (struct(d, 'Vec3').fields[0] = ['x', 'f64', 0])), 'Vec3.x is malformed'],
    ['a field of a struct listed after it', malformed((d) => void (struct(d, 'Vec3').fields[0] = ['x', 'Quat', 0])), 'Vec3.x is malformed'],
    ['a field past its struct', malformed((d) => void (struct(d, 'Vec3').fields[2] = ['z', 'f32', 9])), 'Vec3.z is malformed'],
    ['a field at a negative offset', malformed((d) => void (struct(d, 'Vec3').fields[2] = ['z', 'f32', -1])), 'Vec3.z is malformed'],
    ['a message not a record', malformed((d) => void (d.messages!.MESSAGE_TYPE_RESET = 5)), 'MESSAGE_TYPE_RESET is malformed'],
    ['a message size not whole', malformed((d) => void (message(d, 'MESSAGE_TYPE_RESET').size = 'none')), 'MESSAGE_TYPE_RESET is laid out wrong'],
    ['a message larger than a frame', malformed((d) => void (message(d, 'MESSAGE_TYPE_RESET').size = 1025)), 'MESSAGE_TYPE_RESET is laid out wrong'],
    ['a payload of an unknown struct', malformed((d) => void (message(d, 'MESSAGE_TYPE_PARAMS').payload = 'Params')), 'MESSAGE_TYPE_PARAMS is laid out wrong'],
    ['a payload larger than its message', malformed((d) => void (message(d, 'MESSAGE_TYPE_PARAMS').size = 236)), 'MESSAGE_TYPE_PARAMS is laid out wrong'],
    ['a payload without a size', malformed((d) => void delete message(d, 'MESSAGE_TYPE_PARAMS').size), 'MESSAGE_TYPE_PARAMS is laid out wrong'],
    ['an item of an unknown struct', malformed((d) => void (message(d, 'MESSAGE_TYPE_MISSION_LOAD').item = 'Point')), 'MESSAGE_TYPE_MISSION_LOAD is laid out wrong'],
    ['an item larger than its stride', malformed((d) => void (message(d, 'MESSAGE_TYPE_MISSION_LOAD').itemSize = 11)), 'MESSAGE_TYPE_MISSION_LOAD is laid out wrong'],
    ['an item without a stride', malformed((d) => void delete message(d, 'MESSAGE_TYPE_MISSION_LOAD').itemSize), 'MESSAGE_TYPE_MISSION_LOAD is laid out wrong'],
    ['an item stride not whole', malformed((d) => void (message(d, 'MESSAGE_TYPE_MISSION_LOAD').itemSize = 12.5)), 'MESSAGE_TYPE_MISSION_LOAD is laid out wrong'],
    ['a byte item without a stride', malformed((d) => void (message(d, 'MESSAGE_TYPE_SCHEMA').itemSize = 0)), 'MESSAGE_TYPE_SCHEMA is laid out wrong'],
  ])('refuses %s', (_, text, why) => {
    expect(() => parseDescription(text)).toThrow(why);
  });
});

describe('what this reader does not know', () => {
  it('skips and reports a message it does not know, or reads otherwise, with no gap', () => {
    const contract = changed((d) => {
      d.structs.Battery = laidOut(d, [['voltage_v', 'f32']]);
      d.messages.MESSAGE_TYPE_BATTERY = { id: 30, payload: 'Battery', size: 4 };
      d.structs.Point = d.structs.Waypoint!;
      d.messages.MESSAGE_TYPE_MISSION_LOAD!.item = 'Point';
      d.structs.Mark = d.structs.Marker!;
      d.messages.MESSAGE_TYPE_MARKER!.payload = 'Mark';
      d.structs.SimTruth!.fields = d.structs.SimTruth!.fields.map((field) => (field[0] === 'tick' ? ['step', 'u32', 0] : field));
    });
    const battery = (timeUs: number): Raw => ({ raw: { type: 30, payload: new Uint8Array(4) }, timeUs });
    const entries = RUN.flatMap((entry) => (entry.message.type === MESSAGE_TYPE_SIM_TRUTH && entry.timeUs % (50 * DT_US) === 0 ? [entry, battery(entry.timeUs)] : [entry]));
    const bytes = foreignLog(contract, entries);
    const { model, report } = read(bytes);
    expect(report.contract.unreadMessages).toEqual({ MESSAGE_TYPE_BATTERY: TICKS / 50, MESSAGE_TYPE_MISSION_LOAD: 2, MESSAGE_TYPE_MARKER: 1, MESSAGE_TYPE_SIM_TRUTH: TICKS });
    expect(report.gaps).toEqual([]);
    expect(model.missions).toEqual([]);
    expect(model.markers).toEqual([]);
    const unread = Array.from({ length: model.frameCount }, (_, i) => model.frame(i)).filter((frame) => frame.status === 'unread');
    expect(unread.length).toBe(TICKS / 50 + 2 + 1 + TICKS);
    expect(unread.every((frame) => frame.timeUs !== undefined)).toBe(true);
    const withoutTruth = ticksOf(current.model).map((view) => {
      const copy = { ...view };
      delete copy.truth;
      return copy;
    });
    expect(ticksOf(model)).toStrictEqual(withoutTruth);
    const seen: Message['type'][] = [];
    const { replay, link, telemetry } = player(model.chunks(), { log: model });
    link.listen({ onMessage: (message) => seen.push(message.type) });
    replay.seek(replay.endUs);
    expect(link.report).toEqual(report);
    expect(telemetry.ticks).toStrictEqual(withoutTruth);
    expect(seen.length).toBe(Array.from({ length: model.frameCount }, (_, i) => model.frame(i)).filter((frame) => frame.status === 'accepted').length);
    expect(seen.filter((type) => type === MESSAGE_TYPE_MISSION_LOAD || type === MESSAGE_TYPE_SIM_TRUTH)).toEqual([]);
  });

  it('takes a field holding another set, or a set the log lacks or has of the other kind, as changed', () => {
    const contract = changed((d) => {
      d.structs.FlightOutput!.fields = d.structs.FlightOutput!.fields.map((field) => (field[0] === 'flags' ? ['flags', 'u32', field[2], 'LogFlags'] : field));
      delete d.flagSets.SensorFresh;
      d.enums.SimTruthFlags = d.flagSets.SimTruthFlags!;
      delete d.flagSets.SimTruthFlags;
    });
    const { model, report } = read(foreignLog(contract, RUN));
    expect([...report.contract.changedFields].sort()).toEqual(['FlightOutput.flags', 'SensorFrame.fresh', 'SimTruth.flags']);
    expect(report.contract.missingFields).toEqual([]);
    expect(report.contract.unknownFields).toEqual([]);
    const without = ticksOf(current.model).map((view) => {
      const sensors = { ...view.sensors };
      delete sensors.fresh;
      const output = { ...view.output };
      delete output.flags;
      const truth = { ...view.truth };
      delete truth.flags;
      return { ...view, sensors, output, truth };
    });
    expect(ticksOf(model)).toStrictEqual(without);
    for (const path of ['sensors.fresh', 'output.flags', 'truth.flags']) expect(model.columns.columns.has(path), path).toBe(false);
  });

  it('passes up as reserved, of any length, a message either side reserves', () => {
    const contract = changed((d) => {
      d.structs.LogLine = laidOut(d, [['uptime_s', 'u32']]);
      d.messages.MESSAGE_TYPE_LOG = { id: 50, payload: 'LogLine', size: 4 };
      d.messages.MESSAGE_TYPE_RESET = { id: 51, reserved: true };
    });
    const entries = RUN.flatMap((entry): (Timed | Raw)[] => {
      if (entry.message.type === MESSAGE_TYPE_RESET) return [{ raw: { type: 51, payload: new Uint8Array(4) }, timeUs: entry.timeUs }];
      if (entry.message.type !== MESSAGE_TYPE_SIM_TRUTH || entry.timeUs % (100 * DT_US) !== 0) return [entry];
      return [entry, { raw: { type: 50, payload: new Uint8Array(4) }, timeUs: entry.timeUs }];
    });
    const { model, report } = read(foreignLog(contract, entries));
    expect(report.reserved).toEqual({ MESSAGE_TYPE_RESET: 1, MESSAGE_TYPE_LOG: TICKS / 100 });
    expect(report.contract.unreadMessages).toEqual({});
    expect(model.resets).toEqual([]);
    expect(ticksOf(model)).toStrictEqual(ticksOf(current.model));
    const reserved: [number, string][] = [];
    const { replay, link } = player(model.chunks(), { log: model });
    link.listen({ onReserved: (type, name) => reserved.push([type, name]) });
    replay.seek(replay.endUs);
    expect(reserved).toEqual([[MESSAGE_TYPE_RESET, 'MESSAGE_TYPE_RESET'], ...Array.from({ length: TICKS / 100 }, () => [MESSAGE_TYPE_LOG, 'MESSAGE_TYPE_LOG'])]);
  });

  it('has no item to audit, as no item struct of this contract holds an enum or flag set', () => {
    const items = Object.values(OWN_DESCRIPTION.messages).flatMap((message) => (message.item === undefined || message.item === 'u8' ? [] : [message.item]));
    expect(items.length).toBeGreaterThan(0);
    const holds = (struct: string): boolean => OWN_DESCRIPTION.structs[struct]!.fields.some(([, kind, , set]) => set !== undefined || (kind in OWN_DESCRIPTION.structs && holds(kind)));
    expect(items.filter(holds)).toEqual([]);
    expect(holds('TickOutput')).toBe(true);
  });

  it('drops and reports a flag bit it does not know, the known bits keeping their names', () => {
    const contract = changed((d) => {
      d.flagSets.FlightFlags!.FLIGHT_FLAG_NO_HEADING = 7;
      d.flagSets.FlightFlags!.FLIGHT_FLAG_ICING = 2;
    });
    const at = offsetOf(contract.description, 'TickOutput', 'output.flags');
    const known = 2 ** 7 + 2 ** 0;
    const entries = RUN.map((entry): Timed | Raw => {
      if (entry.message.type !== MESSAGE_TYPE_FLIGHT_OUTPUT || entry.timeUs !== 10 * DT_US) return entry;
      const { type, payload } = encodeByName(contract, entry.message);
      new DataView(payload.buffer).setUint32(at, known + 2 ** 2 + 2 ** 9 + 2 ** 31, true);
      return { raw: { type, payload }, timeUs: entry.timeUs };
    });
    const { model, report } = read(foreignLog(contract, entries));
    expect(model.tick(10).output!.flags).toBe(FLIGHT_FLAG_NO_HEADING + FLIGHT_FLAG_FAILSAFE);
    expect(report.contract.unknownBits).toEqual({ 'FlightFlags.FLIGHT_FLAG_ICING': 1, 'FlightFlags.bit 9': 1, 'FlightFlags.bit 31': 1 });
    const column = model.columns.columns.get('output.flags')!;
    expect(column.values[10]).toBe(FLIGHT_FLAG_NO_HEADING + FLIGHT_FLAG_FAILSAFE);
    expect(column.flags!.map(({ name }) => name)).toEqual(Object.keys(OWN_DESCRIPTION.flagSets.FlightFlags!));
    expect(ticksOf(model).filter((_, tick) => tick !== 10)).toStrictEqual(ticksOf(current.model).filter((_, tick) => tick !== 10));
    const { link, telemetry } = playThrough(model.chunks(), { log: model });
    expect(link.report.contract.unknownBits).toEqual(report.contract.unknownBits);
    expect(telemetry.ticks[10]!.output!.flags).toBe(FLIGHT_FLAG_NO_HEADING + FLIGHT_FLAG_FAILSAFE);
  });

  it('counts no output an orphan when it cannot read the inputs', () => {
    const contract = changed((d) => void (d.structs.TickInput!.fields = d.structs.TickInput!.fields.map((field) => (field[0] === 'tick' ? ['step', 'u32', field[2]] : field))));
    const { model, report } = read(foreignLog(contract, RUN));
    expect(report.contract.unreadMessages).toEqual({ MESSAGE_TYPE_SENSOR_FRAME: TICKS });
    expect(report).toMatchObject({ orphanOutputs: 0, lostTicks: 0 });
    expect(ticksOf(model).map((view) => view.output)).toStrictEqual(ticksOf(current.model).map((view) => view.output));
  });

  it('lists in a column the bits both sets name', () => {
    const contract = changed((d) => void delete d.flagSets.FlightFlags!.FLIGHT_FLAG_UNALIGNED);
    const { model } = read(foreignLog(contract, RUN));
    expect(model.columns.columns.get('output.flags')!.flags!.map(({ name }) => name)).toEqual(['FLIGHT_FLAG_FAILSAFE', 'FLIGHT_FLAG_NO_HEADING', 'FLIGHT_FLAG_NO_ALTITUDE', 'FLIGHT_FLAG_NO_POSITION']);
  });

  it('makes a field absent for an enum value it does not know, and reports it', () => {
    const contract = changed((d) => {
      d.enums.FlightMode!.FLIGHT_MODE_ACRO = 3;
      d.enums.FlightMode!.FLIGHT_MODE_MISSION = 4;
    });
    const at = offsetOf(contract.description, 'ControlTarget', 'mode');
    const raw = (entry: Timed, mode: number): Raw => {
      const { type, payload } = encodeByName(contract, entry.message);
      new DataView(payload.buffer).setUint32(at, mode, true);
      return { raw: { type, payload }, timeUs: entry.timeUs };
    };
    const target = RUN.findIndex((entry) => entry.message.type === MESSAGE_TYPE_CONTROL_TARGET && entry.timeUs > 0);
    const entries = [...RUN.slice(0, target + 1), raw(RUN[target]!, 3), raw(RUN[target]!, 9), raw(RUN[target]!, 4), ...RUN.slice(target + 1)];
    const { model, report } = read(foreignLog(contract, entries));
    expect(report.contract.unknownValues).toEqual({ 'FlightMode.FLIGHT_MODE_ACRO': 1, 'FlightMode.9': 1 });
    expect(model.targets.slice(-3).map(({ value }) => value.mode)).toEqual([undefined, undefined, FLIGHT_MODE_MISSION]);
    expect('mode' in model.targets.at(-3)!.value).toBe(false);
    expect(model.targets.at(-3)!.value).toEqual({ ...current.model.targets.at(-1)!.value, mode: undefined });
    const { telemetry } = playThrough(model.chunks(), { log: model });
    expect(telemetry.ticks).toStrictEqual(ticksOf(model));
  });

  it('leaves a value it does not know out of its column', () => {
    const contract = changed((d) => void (d.enums.FlightMode!.FLIGHT_MODE_ANGLE = 9));
    const at = offsetOf(contract.description, 'ControlTarget', 'mode');
    const entries = RUN.map((entry): Timed | Raw => {
      if (entry.message.type !== MESSAGE_TYPE_CONTROL_TARGET || entry.timeUs !== 0) return entry;
      const { type, payload } = encodeByName(contract, entry.message);
      new DataView(payload.buffer).setUint32(at, 0, true);
      return { raw: { type, payload }, timeUs: entry.timeUs };
    });
    const { model } = read(foreignLog(contract, entries));
    const values = Array.from(model.columns.columns.get('target.mode')!.values);
    expect(values.slice(0, 150)).toEqual(Array.from({ length: 150 }, () => undefined));
    expect(values.slice(150)).toEqual(Array.from(current.model.columns.columns.get('target.mode')!.values).slice(150));
  });
});

describe('a Link over a log under another contract', () => {
  const LONG = simMessages({ ticks: 12_501, targetChanges: [5100] });
  const bytes = foreignLog(OLDER, LONG);
  const reference = read(bytes);
  const frames = framesOf(bytes);
  const copies = copiesOf(frames);
  // The first target comes at the start, before anything a link joining later keeps.
  const untargeted = (ticks: readonly TickView[]) =>
    ticks.map((tick) => {
      const copy = { ...tick };
      delete copy.target;
      return copy;
    });

  it('without a header, holds frames until a copy completes the description, and drops those older than one interval', () => {
    expect(copies.map(([start]) => start!.timestampUs)).toEqual([0, 10_000_000, 20_000_000, 25_000_000]);
    const from = frames.findIndex((f) => f.timestampUs >= 500_000);
    const damaged = flipped(bytes, copies[1]![3]!.offset + 40);
    const { link, telemetry } = feed([damaged.subarray(frames[from]!.offset)]);
    const late = frames.slice(from).filter((f) => f.timestampUs < 10_000_000);
    expect(link.report.heldDropped).toBe(late.length);
    expect(link.report.gaps).toEqual([{ sequence: copies[1]![3]!.sequence + 1, lost: 1 }]);
    expect(link.report.contract).toEqual(reference.report.contract);
    expect(link.header).toEqual(reference.model.start);
    expect(untargeted(telemetry.ticks)).toStrictEqual(untargeted(ticksOf(reference.model).filter((view) => view.timeUs >= 10_000_000)));
  });

  it('without a header, joining mid-copy, takes no chunk before a LOG_START', () => {
    const { link, telemetry } = feed([bytes.subarray(copies[1]![2]!.offset)]);
    expect(link.report.heldDropped).toBe(0);
    expect(link.header).toEqual(reference.model.start);
    expect(untargeted(telemetry.ticks)).toStrictEqual(untargeted(ticksOf(reference.model).filter((view) => view.timeUs >= 10_000_000)));
  });

  it('without a header, reads on when the LOG_START it waited on was held too long', () => {
    const damaged = flipped(bytes, copies[1]![3]!.offset + 40);
    const from = frames.findIndex((f) => f.timestampUs >= 500_000);
    const { link, telemetry } = feed([damaged.subarray(frames[from]!.offset)], { holdUs: 5_000_000 });
    expect(link.header).toEqual(reference.model.start);
    expect(untargeted(telemetry.ticks)).toStrictEqual(untargeted(ticksOf(reference.model).filter((view) => view.timeUs >= 15_000_000)));
  });

  it("given the log, or its header and contract, reads from past the only complete copy", () => {
    const lossy = losing(bytes, (copy) => (copy === 0 ? [] : [5]));
    const { model } = read(lossy);
    const tail = lossy.subarray(framesOf(lossy).find((frame) => frame.timestampUs >= 1_000_000)!.offset);
    const expected = untargeted(ticksOf(model).filter((view) => view.timeUs >= 1_000_000));
    expect(untargeted(feed([tail], { log: model }).telemetry.ticks)).toStrictEqual(expected);
    expect(untargeted(feed([tail], { header: model.start, contract: model.contract }).telemetry.ticks)).toStrictEqual(expected);
    expect(feed([tail], { header: model.start }).telemetry.ticks).toEqual([]);
  });

  it("drops, before the LOG_START it waits on, another session's LOG_START and every frame before it", () => {
    const a = losing(foreignLog(OLDER, RUN, { start: logStart({ sessionId: 0xa }) }), () => [4]);
    const aFrames = framesOf(a);
    const from = aFrames.findIndex((frame) => frame.timestampUs >= 100 * DT_US);
    const lastStart = aFrames.reduce((last, frame, i) => (frame.type === MESSAGE_TYPE_LOG_START ? i : last), -1);
    // A session under this contract whose sequence runs on past the other's.
    const b = writeLog(RUN, logStart({ sessionId: 0xb0b }));
    const shifted = concat(...framesOf(b).map((frame) => rawFrame(frame.type, frame.sequence + 100_000, frame.timestampUs, b.subarray(frame.offset + FRAME_HEADER_SIZE, frame.offset + frame.size - FRAME_CRC_SIZE))));
    // Up to its last LOG_START: the chunks after it would pass the sequence rule as the other's.
    const { link, telemetry } = feed([a.subarray(aFrames[from]!.offset, aFrames[lastStart]!.offset + aFrames[lastStart]!.size), shifted]);
    expect(link.report.restarts).toBe(0);
    expect(link.report.heldDropped).toBe(lastStart - from + 1);
    expect(link.header).toEqual(logStart({ sessionId: 0xb0b }));
    expect(telemetry.ticks).toStrictEqual(ticksOf(read(shifted).model));
  });

  it('given only its header, waits for the description', () => {
    const { link, telemetry } = feed([bytes], { header: reference.model.start });
    expect(link.report).toEqual(reference.report);
    expect(telemetry.ticks).toStrictEqual(ticksOf(reference.model));
  });

  it('restarts into another contract, waiting for its description, put together from its own copies only', () => {
    const a = writeLog(RUN);
    const b = losing(foreignLog(OLDER, RUN, { start: logStart({ sessionId: 0xb0b }) }), (copy) => [copy === 0 ? 2 : 5]);
    // In pieces, so the frame layer reuses its buffer while the LOG_START waits.
    const bytes = concat(a, b);
    const { link, telemetry } = feed(Array.from({ length: Math.ceil(bytes.length / 97) }, (_, i) => bytes.subarray(i * 97, (i + 1) * 97)));
    expect(link.report.restarts).toBe(1);
    expect(link.report.heldDropped).toBe(0);
    expect(link.header).toEqual(logStart({ sessionId: 0xb0b, contractHash: OLDER.hash }));
    expect(telemetry.ticks).toStrictEqual(ticksOf(read(b).model));
  });

  it('restarts into a session of the same contract without waiting for its description', () => {
    const a = foreignLog(OLDER, RUN);
    const b = losing(foreignLog(OLDER, RUN, { start: logStart({ sessionId: 0xb0b }) }), () => [4]);
    const { link, telemetry } = feed([a, b]);
    expect(link.report.restarts).toBe(1);
    expect(link.report.heldDropped).toBe(0);
    expect(telemetry.ticks).toStrictEqual(ticksOf(older.model));
  });

  it('refuses a session whose description it cannot read, and drops what it held', () => {
    const text = '{"structs":{}}';
    const contract = contractOf(OWN_DESCRIPTION, text);
    const log = foreignLog(contract, [], { copy: () => text });
    const { link, telemetry } = feed([log]);
    expect(link.report.refusal).toMatch(/cannot be read: it is not a contract description/);
    expect(link.report.heldDropped).toBe(1);
    expect(telemetry.ticks).toEqual([]);
  });
});
