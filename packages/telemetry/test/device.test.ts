import {
  ARM_MODE_BENCH,
  BENCH_STATE_BENCH,
  BENCH_STATE_DISARMED,
  BOARD_NUCLEO_F411RE,
  CONTRACT_HASH,
  CORE_PLATFORM_STM32,
  DISARM_REASON_WATCHDOG_RESET,
  ERROR_NOT_ARMED,
  ERROR_OUT_OF_RANGE,
  FRAME_CRC_SIZE,
  FRAME_HEADER_SIZE,
  FrameParser,
  LED_MODE_ON,
  LOG_SOURCE_BENCH,
  MESSAGE_TYPE_ARM,
  MESSAGE_TYPE_DISARM,
  MESSAGE_TYPE_HEADER_REQUEST,
  MESSAGE_TYPE_HEARTBEAT,
  MESSAGE_TYPE_I2C_SCAN,
  MESSAGE_TYPE_IMU_STREAM,
  MESSAGE_TYPE_LED_SET,
  MESSAGE_TYPE_LOG_START,
  MESSAGE_TYPE_SERVO_SET,
  RESET_CAUSE_PIN,
  RESET_CAUSE_POWER,
  RESET_CAUSE_WATCHDOG,
  decodeMessage,
  type Frame,
  type Message,
} from '@dronelab/protocol';
import { createRng } from '@dronelab/sim-sensors';
import { describe, expect, it } from 'vitest';

import {
  DeviceSession,
  FakeBoard,
  Link,
  ManualClock,
  MockTransport,
  OWN_DESCRIPTION,
  ReplayTransport,
  SAVE_CAP_BYTES,
  readLog,
  type DeviceClock,
  type FakeBoardOptions,
  type LinkState,
  type LogModel,
  type LogReport,
} from '../src';
import { SessionBytes } from '../src/device/saved';
import { concat } from './logs';

interface Sent {
  atMs: number;
  message: Message;
}

// A board that has run for `connectAfterMs` before the session joins it, and the host's frames as
// the board's end of the line receives them.
function bench(options: Omit<FakeBoardOptions, 'clock'> = {}, connectAfterMs = 0) {
  const clock = new ManualClock();
  const [host, device] = MockTransport.pair();
  const board = new FakeBoard(device, { clock, ...options });
  clock.advance(connectAfterMs);
  const sent: Sent[] = [];
  const parser = new FrameParser();
  device.listen({
    onBytes: (bytes) => {
      parser.push(bytes);
      for (let result = parser.next(); result; result = parser.next()) {
        if (result.kind === 'frame') sent.push({ atMs: clock.now(), message: decodeMessage(result.frame.type, result.frame.payload) });
      }
    },
  });
  const session = new DeviceSession(host, { clock });
  // Loses the next frames of a type the board sends, as corrupted ones would be.
  const lose = (type: number, count: number) => {
    const send = device.send.bind(device);
    device.send = (bytes) => {
      if (count === 0 || firstFrame(bytes).type !== type) return send(bytes);
      count--;
    };
  };
  return { clock, board, session, sent, lose };
}

const commands = (sent: Sent[]) => sent.map(({ message }) => message).filter(({ type }) => type !== MESSAGE_TYPE_HEARTBEAT && type !== MESSAGE_TYPE_HEADER_REQUEST);

function firstFrame(bytes: Uint8Array): Frame {
  const parser = new FrameParser();
  parser.push(bytes);
  const result = parser.next();
  if (result?.kind !== 'frame') throw new Error('no frame first');
  return result.frame;
}

const clean = (midSessionAt?: number) => ({
  frames: expect.any(Number) as number,
  skippedBytes: 0,
  badVersion: 0,
  badLength: 0,
  badCrc: 0,
  truncatedBytes: 0,
  damagedTailBytes: 0,
  wrongLength: 0,
  unknownType: 0,
  reserved: {},
  duplicates: 0,
  repeats: 0,
  gaps: [],
  lostFrames: 0,
  headers: expect.any(Number) as number,
  headerMismatches: 0,
  restarts: 0,
  timestampStepsBack: 0,
  lostTicks: 0,
  tickRepeats: 0,
  orphanOutputs: 0,
  heldDropped: 0,
  contract: { missingFields: [], unknownFields: [], changedFields: [], unreadMessages: {}, unknownValues: {}, unknownBits: {} },
  midSessionAt,
});

// Two saved sessions: one joined 3.3 s into the board's run, with the IMU streaming, and the one
// after a reset 2 s later, run past its first periodic header copy.
function restartedBench() {
  const { clock, board, session } = bench({}, 3_333);
  session.start();
  clock.advance(10);
  session.imuRate(250);
  clock.advance(2_000);
  board.restart(RESET_CAUSE_PIN);
  clock.advance(12_000);
  return session.sessions();
}

function readClean(bytes: Uint8Array): { model: LogModel; report: LogReport } {
  const result = readLog(bytes);
  if (!result.ok) throw new Error(result.reason);
  return result;
}

// The session joined mid-stream, read and played back through a Link given its model.
function joinedPlayback() {
  const [joined] = restartedBench();
  const { model, report } = readClean(joined!.bytes);
  const replay = new ReplayTransport(model.chunks());
  return { report, replay, link: new Link(replay, { log: model }) };
}

describe('DeviceSession against FakeBoard', () => {
  it('sends HEADER_REQUEST on start, then a heartbeat every 200 ms with its contract hash', () => {
    const { clock, session, sent } = bench();
    session.start();
    clock.advance(1_000);
    expect(sent.map(({ atMs, message }) => [atMs, message.type])).toEqual([
      [0, MESSAGE_TYPE_HEADER_REQUEST],
      ...[0, 200, 400, 600, 800, 1_000].map((atMs) => [atMs, MESSAGE_TYPE_HEARTBEAT]),
    ]);
    expect(sent.slice(1).every(({ message }) => message.type === MESSAGE_TYPE_HEARTBEAT && message.payload.contractHash === CONTRACT_HASH)).toBe(true);
  });

  it('takes in the identity, the status, the IMU samples and the scan result', () => {
    const { clock, session } = bench({}, 3_050);
    session.start();
    clock.advance(10);
    expect(session.contract).toBe('match');
    expect(session.header).toMatchObject({ platform: CORE_PLATFORM_STM32, source: LOG_SOURCE_BENCH });
    expect(session.info).toMatchObject({ board: BOARD_NUCLEO_F411RE, loopRateHz: 500, resetCause: RESET_CAUSE_POWER, bootCount: 1 });
    session.imuRate(100);
    session.scan();
    clock.advance(1_000);
    expect(session.status).toMatchObject({ state: BENCH_STATE_DISARMED, imuRateHz: 100 });
    expect(session.scanResult).toEqual({ answered0: 0, answered1: 0, answered2: 0, answered3: 2 ** 8, whoAmI: 0x68 });
    const imu = session.imu();
    // The first at 3070 ms, the step after the request, then every 10 ms to 4060 ms.
    expect(imu).toHaveLength(100);
    expect(imu.slice(1).every(({ sample }, i) => sample.step === imu[i]!.sample.step! + 5)).toBe(true);
    expect(imu[0]!.sample.accelMS2!.z).toBeCloseTo(9.81, 0);
  });

  it('reads the link lost after 1 s without a frame, and live again on the next', () => {
    const { clock, board, session } = bench();
    const told: LinkState[] = [];
    session.subscribe(() => told.push(session.linkState));
    session.start();
    clock.advance(500);
    expect(session.linkState).toBe('live');
    board.silence(true);
    clock.advance(999);
    expect(session.linkState).toBe('live');
    clock.advance(1);
    expect(session.linkState).toBe('lost');
    // No bytes come to tell it, so the next heartbeat does.
    clock.advance(200);
    expect(told.at(-1)).toBe('lost');
    board.silence(false);
    clock.advance(100);
    expect(session.linkState).toBe('live');
    expect(told.at(-1)).toBe('live');
  });

  it('shows a board restart as a restart, with its reset cause, and disarmed', () => {
    const { clock, board, session } = bench();
    session.start();
    clock.advance(10);
    session.arm();
    session.imuRate(100);
    session.scan();
    clock.advance(290);
    expect(session.armed).toBe(true);
    expect(session.scanResult).toBeDefined();
    expect(session.imu()).not.toHaveLength(0);
    const bootCounts: (number | undefined)[] = [];
    session.subscribe(() => bootCounts.push(session.info?.bootCount));
    board.restart(RESET_CAUSE_WATCHDOG);
    expect(session.restarts).toEqual([{ sessionId: session.header!.sessionId, atMs: 300, resetCause: RESET_CAUSE_WATCHDOG }]);
    expect(session.armed).toBe(false);
    // The new boot's LOG_START comes before its DEVICE_INFO, and clears the old boot's.
    expect(bootCounts[0]).toBeUndefined();
    expect(session.info?.bootCount).toBe(2);
    clock.advance(100);
    expect(session.status).toMatchObject({ state: BENCH_STATE_DISARMED, disarmReason: DISARM_REASON_WATCHDOG_RESET });
    expect(session.scanResult).toBeUndefined();
    expect(session.imu()).toEqual([]);
  });

  it.each([1, 2])('asks for the header again, once a second, until it comes, when a reset’s first %i LOG_STARTs are lost', (lost) => {
    const { clock, board, session, sent, lose } = bench();
    session.start();
    clock.advance(30_000);
    session.arm();
    clock.advance(300);
    expect(session.armed).toBe(true);

    lose(MESSAGE_TYPE_LOG_START, lost);
    board.restart(RESET_CAUSE_PIN);
    clock.advance(lost * 1_000);
    expect(session.restarts).toEqual([{ sessionId: session.header!.sessionId, atMs: expect.any(Number) as number, resetCause: RESET_CAUSE_PIN }]);
    expect(session.armed).toBe(false);

    clock.advance(5_000);
    expect(sent.filter(({ message }) => message.type === MESSAGE_TYPE_HEADER_REQUEST)).toHaveLength(1 + lost);
  });

  it('takes a silence longer than the clock can tell from a step back for no reset', () => {
    const { clock, board, session, sent } = bench();
    session.start();
    clock.advance(1_000);
    board.silence(true);
    clock.advance(40 * 60_000);
    board.silence(false);
    clock.advance(5_000);
    expect(session.linkState).toBe('live');
    expect(sent.filter(({ message }) => message.type === MESSAGE_TYPE_HEADER_REQUEST)).toHaveLength(1);
  });

  it('turns read-only on a board of another contract, and still sends disarm', () => {
    const other = structuredClone(OWN_DESCRIPTION);
    other.enums.LedMode!.LED_MODE_PULSE = 3;
    const { clock, session, sent } = bench({ description: JSON.stringify(other) });
    session.start();
    clock.advance(10);
    expect(session.contract).toBe('mismatch');
    expect(session.readOnly).toMatch(/contract/);
    expect(session.info?.board).toBe(BOARD_NUCLEO_F411RE);
    expect([session.arm(), session.servo(1_500), session.led(LED_MODE_ON), session.imuRate(100), session.scan()]).toEqual([false, false, false, false, false]);
    expect(session.disarm()).toBe(true);
    clock.advance(10);
    expect(commands(sent)).toEqual([{ type: MESSAGE_TYPE_DISARM }]);
    expect(session.errors).toEqual([]);
  });

  it('sends each command as its frame, and matches an ERROR to the command it refuses', () => {
    const { clock, session, sent } = bench();
    session.start();
    clock.advance(10);
    session.servo(1_500);
    session.arm();
    session.servo(1_600);
    session.servo(2_500);
    session.led(LED_MODE_ON);
    session.imuRate(50);
    session.scan();
    clock.advance(100);
    expect(session.status).toMatchObject({ state: BENCH_STATE_BENCH, servoPulseUs: 1_600, imuRateHz: 50 });
    session.disarm();
    clock.advance(100);
    expect(session.armed).toBe(false);
    expect(commands(sent)).toEqual([
      { type: MESSAGE_TYPE_SERVO_SET, payload: { channel: 0, pulseUs: 1_500 } },
      { type: MESSAGE_TYPE_ARM, payload: { mode: ARM_MODE_BENCH } },
      { type: MESSAGE_TYPE_SERVO_SET, payload: { channel: 0, pulseUs: 1_600 } },
      { type: MESSAGE_TYPE_SERVO_SET, payload: { channel: 0, pulseUs: 2_500 } },
      { type: MESSAGE_TYPE_LED_SET, payload: { mode: LED_MODE_ON } },
      { type: MESSAGE_TYPE_IMU_STREAM, payload: { rateHz: 50 } },
      { type: MESSAGE_TYPE_I2C_SCAN },
      { type: MESSAGE_TYPE_DISARM },
    ]);
    expect(session.errors.map(({ code, detail, command }) => ({ code, detail, command }))).toEqual([
      { code: ERROR_NOT_ARMED, detail: 0, command: { type: MESSAGE_TYPE_SERVO_SET, payload: { channel: 0, pulseUs: 1_500 } } },
      { code: ERROR_OUT_OF_RANGE, detail: 2_500, command: { type: MESSAGE_TYPE_SERVO_SET, payload: { channel: 0, pulseUs: 2_500 } } },
    ]);
  });

  it('stops on close: the transport closes, the heartbeat stops, and no command is sent', () => {
    const clock = new ManualClock();
    const [host, device] = MockTransport.pair();
    new FakeBoard(device, { clock });
    let ended = false;
    device.listen({
      onEnd: () => {
        ended = true;
      },
    });
    let timers = 0;
    const counted: DeviceClock = {
      now: () => clock.now(),
      every: (periodMs, run) => {
        timers++;
        const stop = clock.every(periodMs, run);
        return () => {
          timers--;
          stop();
        };
      },
    };
    const session = new DeviceSession(host, { clock: counted });
    session.start();
    clock.advance(10);
    expect(timers).toBe(1);
    session.close();
    expect(ended).toBe(true);
    expect(timers).toBe(0);
    expect(session.linkState).toBe('closed');
    expect([session.arm(), session.disarm(), session.servo(1_500), session.led(LED_MODE_ON), session.imuRate(100), session.scan()]).toEqual([false, false, false, false, false, false]);
  });

  it('saves the session joined mid-stream and the one after a restart, each a log that reads clean', () => {
    const [joined, rebooted] = restartedBench();
    expect(joined!.sessionId).not.toBe(rebooted!.sessionId);
    const start = firstFrame(joined!.bytes).sequence;
    expect(start).toBeGreaterThan(0);
    for (const [saved, midSessionAt] of [
      [joined!, start],
      [rebooted!, undefined],
    ] as const) {
      const result = readLog(saved.bytes);
      if (!result.ok) throw new Error(result.reason);
      expect(result.model.start.sessionId).toBe(saved.sessionId);
      expect(result.report).toEqual(clean(midSessionAt));
    }
  });

  it('reads a file that starts at sequence 0 as before: a lost first frame is a gap of one', () => {
    const [, rebooted] = restartedBench();
    expect(firstFrame(rebooted!.bytes).sequence).toBe(0);
    const first = firstFrame(rebooted!.bytes);
    const result = readLog(rebooted!.bytes.subarray(FRAME_HEADER_SIZE + first.payload.length + FRAME_CRC_SIZE));
    if (!result.ok) throw new Error(result.reason);
    expect(result.report).toMatchObject({ gaps: [{ sequence: 1, lost: 1 }], lostFrames: 1 });
    expect(result.report.midSessionAt).toBeUndefined();
  });
});

describe('a saved bench session', () => {
  it('plays back through a Link given its model as readLog reads it, from its first frame', () => {
    const { report, replay, link } = joinedPlayback();
    replay.seek(replay.endUs);
    expect(link.report).toEqual(report);
  });

  it('plays on without a gap after a seek back to its start', () => {
    const { replay, link } = joinedPlayback();
    replay.seek(replay.endUs);
    replay.seek(0);
    replay.seek(replay.endUs);
    expect(link.report).toMatchObject({ gaps: [], lostFrames: 0 });
  });

  it('comes out the same however the reads cut the stream', () => {
    // From 1 s into the board's run, past its header copy at 10 s and a restart at 11 s.
    const clock = new ManualClock();
    const [host, device] = MockTransport.pair();
    const board = new FakeBoard(device, { clock });
    clock.advance(1_000);
    const sends: Uint8Array[] = [];
    host.listen({ onBytes: (bytes) => sends.push(bytes.slice()) });
    clock.advance(10_000);
    board.restart(RESET_CAUSE_PIN);
    clock.advance(1_000);

    const aligned = new SessionBytes(SAVE_CAP_BYTES);
    for (const bytes of sends) aligned.push(bytes);
    const stream = concat(...sends);
    const rng = createRng(5);
    const cut = new SessionBytes(SAVE_CAP_BYTES);
    for (let at = 0; at < stream.length; ) {
      const end = Math.min(stream.length, at + 1 + (rng.uint32() % 300));
      cut.push(stream.subarray(at, end));
      at = end;
    }
    const [joined, rebooted] = aligned.sessions();
    expect(cut.sessions()).toEqual([joined, rebooted]);
    expect(readClean(joined!.bytes).report).toEqual(clean(firstFrame(joined!.bytes).sequence));
    expect(readClean(rebooted!.bytes).report).toEqual(clean());
  });
});
