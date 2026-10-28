import {
  ARM_MODE_HIL_LOCKSTEP,
  CORE_PLATFORM_STM32,
  FrameParser,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_MISSION_LOAD,
  MESSAGE_TYPE_PARAMS,
  MESSAGE_TYPE_RESET,
  MESSAGE_TYPE_SENSOR_FRAME,
  RESET_CAUSE_PIN,
  decodeMessage,
  type ControlTarget,
  type FlightOutput,
  type Message,
} from '@dronelab/protocol';
import { describe, expect, it } from 'vitest';

import { DeviceSession, FakeBoard, FakeHilBoard, HilCore, ManualClock, MockTransport, type FakeHilBoardOptions } from '../src';
import { ALIGNED, MISSION, PARAMS, flightCore, sensors, target } from './core-runs';

const DT_S = Math.fround(0.002);
const CALL_TYPES = new Set<number>([MESSAGE_TYPE_PARAMS, MESSAGE_TYPE_RESET, MESSAGE_TYPE_MISSION_LOAD, MESSAGE_TYPE_CONTROL_TARGET, MESSAGE_TYPE_SENSOR_FRAME]);

// A HIL board the session has joined, with the host's frames as the board receives them, and a
// HilCore over the session. Armed in lockstep unless told not to, then 100 ms on, so the session has
// a status saying so.
async function hil(options: Omit<FakeHilBoardOptions, 'clock' | 'core'> = {}, arm = true) {
  const clock = new ManualClock();
  const [host, device] = MockTransport.pair();
  const received: Message[] = [];
  const parser = new FrameParser();
  device.listen({
    onBytes: (bytes) => {
      parser.push(bytes);
      for (let result = parser.next(); result; result = parser.next()) if (result.kind === 'frame') received.push(decodeMessage(result.frame.type, result.frame.payload));
    },
  });
  const board = new FakeHilBoard(device, { clock, core: await flightCore(), ...options });
  const session = new DeviceSession(host, { clock });
  session.start();
  if (arm) {
    session.arm(ARM_MODE_HIL_LOCKSTEP);
    clock.advance(100);
  }
  const core = new HilCore(session, clock);
  const calls = () => received.filter(({ type }) => CALL_TYPES.has(type));
  return { clock, board, session, core, received, calls };
}

// The run's start, as the sim makes it.
function begin(core: HilCore) {
  core.setParams(PARAMS);
  core.reset();
  core.loadMission(MISSION, 0);
}

// What a fresh WASM core gives for ticks 0 to `ticks` - 1 after the same start.
async function reference(ticks: number, aim: ControlTarget = target()): Promise<FlightOutput[]> {
  const core = await flightCore();
  core.setParams(PARAMS);
  core.reset();
  core.loadMission(MISSION, 0);
  return Array.from({ length: ticks }, (_, tick) => core.update(sensors(tick), aim, DT_S));
}

const kinds = (messages: Message[]) => messages.map((message) => (message.type === MESSAGE_TYPE_SENSOR_FRAME ? `SENSOR_FRAME ${message.payload.tick}` : message.type));

describe('HilCore against FakeHilBoard', () => {
  it('sends the calls in order before the SENSOR_FRAME, and the target only when it changed', async () => {
    const { core, calls } = await hil();
    begin(core);
    const turned = target({ rollRad: Math.fround(0.1) });
    await core.update(sensors(0), target(), DT_S);
    await core.update(sensors(1), target(), DT_S);
    await core.update(sensors(2), turned, DT_S);
    expect(kinds(calls())).toEqual([
      MESSAGE_TYPE_PARAMS,
      MESSAGE_TYPE_RESET,
      MESSAGE_TYPE_MISSION_LOAD,
      MESSAGE_TYPE_CONTROL_TARGET,
      'SENSOR_FRAME 0',
      'SENSOR_FRAME 1',
      MESSAGE_TYPE_CONTROL_TARGET,
      'SENSOR_FRAME 2',
    ]);
    expect(calls().at(-2)).toEqual({ type: MESSAGE_TYPE_CONTROL_TARGET, payload: turned });
  });

  it('sends the target again after reset(), and after a board restart goes on only once reset', async () => {
    const { clock, board, session, core, calls } = await hil();
    begin(core);
    await core.update(sensors(0), target(), DT_S);
    core.reset();
    await core.update(sensors(0), target(), DT_S);
    expect(kinds(calls()).slice(5)).toEqual([MESSAGE_TYPE_RESET, MESSAGE_TYPE_CONTROL_TARGET, 'SENSOR_FRAME 1']);

    // It booted with its params, mission and state wiped.
    board.restart(RESET_CAUSE_PIN);
    clock.advance(200);
    session.arm(ARM_MODE_HIL_LOCKSTEP);
    await expect(core.update(sensors(1), target(), DT_S)).rejects.toThrow('the board restarted: the run must be reset');
    const afterRestart = calls().length;
    begin(core);
    const [expected] = await reference(1);
    await expect(core.update(sensors(0), target(), DT_S)).resolves.toEqual(expected);
    expect(kinds(calls()).slice(afterRestart)).toEqual([
      MESSAGE_TYPE_PARAMS,
      MESSAGE_TYPE_RESET,
      MESSAGE_TYPE_MISSION_LOAD,
      MESSAGE_TYPE_CONTROL_TARGET,
      'SENSOR_FRAME 2',
    ]);
  });

  it('after a disarm between updates goes on only once reset, though armed again', async () => {
    const { clock, board, session, core } = await hil();
    begin(core);
    await core.update(sensors(0), target(), DT_S);
    board.pressButton();
    clock.advance(100);
    session.arm(ARM_MODE_HIL_LOCKSTEP);
    clock.advance(100);
    await expect(core.update(sensors(1), target(), DT_S)).rejects.toThrow('the board disarmed: the run must be reset');

    begin(core);
    const [expected] = await reference(1);
    await expect(core.update(sensors(0), target(), DT_S)).resolves.toEqual(expected);
  });

  it('keeps the wire ticks going up for the next HilCore on the same session', async () => {
    const { clock, session, core } = await hil();
    begin(core);
    for (let tick = 0; tick < 3; tick++) await core.update(sensors(tick), target(), DT_S);
    core.close();

    const next = new HilCore(session, clock);
    begin(next);
    const expected = await reference(2);
    for (let tick = 0; tick < 2; tick++) {
      const update = next.update(sensors(tick), target(), DT_S);
      clock.advance(250);
      await expect(update).resolves.toEqual(expected[tick]);
    }
  });

  it('has its calls taken while disarmed, and an update refused until armed', async () => {
    const { session, core } = await hil({}, false);
    begin(core);
    await expect(core.update(sensors(0), target(), DT_S)).rejects.toThrow(/^the board refused SENSOR_FRAME of tick 0 \(sequence \d+\): not armed$/);
    expect(session.errors.map(({ command }) => command?.type)).toEqual([MESSAGE_TYPE_SENSOR_FRAME]);

    session.arm(ARM_MODE_HIL_LOCKSTEP);
    const [expected] = await reference(1);
    await expect(core.update(sensors(0), target(), DT_S)).resolves.toEqual(expected);
  });

  it('resolves an update with the output of its own tick, not a late one of the tick before', async () => {
    const ticks = ALIGNED + 12;
    const expected = await reference(ticks);
    const { clock, board, core } = await hil();
    begin(core);
    for (let tick = 0; tick < ticks - 2; tick++) expect(await core.update(sensors(tick), target(), DT_S)).toEqual(expected[tick]);

    // Its output comes at 300 ms, while the next tick is in flight.
    board.answerDelayMs = 300;
    const late = core.update(sensors(ticks - 2), target(), DT_S);
    clock.advance(260);
    await expect(late).rejects.toThrow(`no output for tick ${ticks - 2} in 250 ms`);
    board.answerDelayMs = 50;
    const next = core.update(sensors(ticks - 1), target(), DT_S);
    clock.advance(50);
    expect(expected[ticks - 1]).not.toEqual(expected[ticks - 2]);
    await expect(next).resolves.toEqual(expected[ticks - 1]);
  });

  it('fails the update after a refused or lost frame since the last one, naming it', async () => {
    const refused = await hil();
    refused.board.refuseMissions(true);
    begin(refused.core);
    await expect(refused.core.update(sensors(0), target(), DT_S)).rejects.toThrow(/^the board refused MISSION_LOAD \(sequence \d+\): out of range$/);

    // The run's PARAMS is lost, and the RESET after it, two on, must not forgive it.
    const lostIn = await hil();
    lostIn.board.dropNext('in');
    begin(lostIn.core);
    await expect(lostIn.core.update(sensors(0), target(), DT_S)).rejects.toThrow(
      /^the board refused SENSOR_FRAME of tick 0 \(sequence \d+\): it did not get PARAMS \(sequence \d+\)$/,
    );

    const lostOut = await hil();
    begin(lostOut.core);
    lostOut.board.dropNext('out');
    const update = lostOut.core.update(sensors(0), target(), DT_S);
    lostOut.clock.advance(100);
    await expect(update).rejects.toThrow('a frame from the board was lost');
  });

  it('fails the update in flight on silence, a disarm, a restart and a closed link, saying which', async () => {
    const silent = await hil();
    begin(silent.core);
    silent.board.silence(true);
    const unanswered = silent.core.update(sensors(0), target(), DT_S);
    silent.clock.advance(250);
    await expect(unanswered).rejects.toThrow('no output for tick 0 in 250 ms');

    const disarmed = await hil({ answerDelayMs: 150 });
    begin(disarmed.core);
    const button = disarmed.core.update(sensors(0), target(), DT_S);
    disarmed.board.pressButton();
    disarmed.clock.advance(100);
    await expect(button).rejects.toThrow('the board disarmed, by its button');

    const restarted = await hil({ answerDelayMs: 150 });
    begin(restarted.core);
    const rebooted = restarted.core.update(sensors(0), target(), DT_S);
    restarted.board.restart(RESET_CAUSE_PIN);
    await expect(rebooted).rejects.toThrow('the board restarted');

    const closed = await hil({ answerDelayMs: 150 });
    begin(closed.core);
    const cut = closed.core.update(sensors(0), target(), DT_S);
    closed.session.close();
    await expect(cut).rejects.toThrow('the link closed');
  });

  it("names the board's ids and platform, not the page's core's", async () => {
    const { session, core } = await hil();
    const page = await flightCore();
    const header = session.header!;
    expect({ coreId: core.coreId, sourceId: core.sourceId, platform: core.platform }).toEqual({
      coreId: header.coreId,
      sourceId: page.sourceId,
      platform: CORE_PLATFORM_STM32,
    });
    expect(core.coreId).not.toBe(page.coreId);
  });
});

describe('DeviceSession', () => {
  it('tells the HIL firmware from the diagnostics one by its capabilities, and reads it armed', async () => {
    const { session } = await hil();
    expect(session.firmware).toBe('hil');
    expect(session.armed).toBe(true);

    const clock = new ManualClock();
    const [host, device] = MockTransport.pair();
    new FakeBoard(device, { clock });
    const bench = new DeviceSession(host, { clock });
    expect(bench.firmware).toBeUndefined();
    bench.start();
    clock.advance(2);
    expect(bench.firmware).toBe('diagnostics');
  });
});

