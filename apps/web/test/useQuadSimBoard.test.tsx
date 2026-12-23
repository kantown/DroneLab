// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import {
  ARM_MODE_HIL_LOCKSTEP,
  CORE_PLATFORM_STM32,
  createFlightCore,
  decodeMessage,
  FrameParser,
  LOG_SOURCE_HIL,
  MESSAGE_TYPE_SENSOR_FRAME,
  RESET_CAUSE_POWER,
} from '@dronelab/flight-wasm';
import { createQuadSim, quadRollRecovery, quadSquareMission } from '@dronelab/scenarios';
import { DeviceSession, FakeHilBoard, HilCore, ManualClock, MockTransport } from '@dronelab/telemetry';
import { act, cleanup, renderHook, waitFor } from '@testing-library/react';
import { afterEach, expect, it } from 'vitest';

import { runLogModel } from '../src/compareRun';
import { boardCore, hilRunCore, STOP_ALL_REASON } from '../src/hil';
import { runLogInput } from '../src/runLog';
import { useQuadSim } from '../src/useQuadSim';
import { useTimeline } from '../src/useTimeline';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const scenario = quadRollRecovery;

afterEach(cleanup);

// The hook over a HIL board joined on a mock link, the board not armed; `frames` holds the
// SENSOR_FRAME ticks as the board receives them. The timeline plays from the start.
async function boardRun(answerDelayMs = 0, flown = scenario) {
  const clock = new ManualClock();
  const [host, device] = MockTransport.pair();
  const frames: number[] = [];
  const parser = new FrameParser();
  device.listen({
    onBytes: (bytes) => {
      parser.push(bytes);
      for (let result = parser.next(); result; result = parser.next()) {
        if (result.kind !== 'frame') continue;
        const message = decodeMessage(result.frame.type, result.frame.payload);
        if (message.type === MESSAGE_TYPE_SENSOR_FRAME) frames.push(message.payload.tick);
      }
    },
  });
  const board = new FakeHilBoard(device, { clock, core: await createFlightCore(wasm), answerDelayMs });
  const session = new DeviceSession(host, { clock });
  session.start();
  const hil = new HilCore(session, clock);
  const core = boardCore(session, hil);
  const view = renderHook(() => {
    const { live } = useQuadSim(flown, core);
    return { live, timeline: useTimeline(live, flown.controlDtS) };
  });
  const live = () => view.result.current.live!;
  const timeline = () => view.result.current.timeline;
  // Before the board is armed, so no frame asks for ticks.
  act(() => timeline().pause());
  // Then 100 ms on, so the session has the board's status saying so.
  const arm = async () => {
    session.arm(ARM_MODE_HIL_LOCKSTEP);
    await act(async () => clock.advance(100));
  };
  // Each answer comes answerDelayMs after its frame, and the next frame goes once it is in.
  const answer = async (count: number) => {
    for (let i = 0; i < count; i++) await act(async () => clock.advance(answerDelayMs));
  };
  return { clock, board, session, hil, live, timeline, frames, arm, answer };
}

// The samples of the same scenario on a WASM core, ticks 0 to `ticks` - 1.
async function onWasm(ticks: number) {
  const sim = createQuadSim(scenario, await createFlightCore(wasm));
  for (let i = 0; i < ticks; i++) sim.step();
  return sim.samples;
}

it('sends no update before the board is armed, and runs the ticks asked for once it is', async () => {
  const { live, frames, arm } = await boardRun();
  await act(async () => live().step(3));
  expect(frames).toEqual([]);
  expect(live().halted).toBeUndefined();

  await arm();
  await act(async () => live().step(3));
  await waitFor(() => expect(live().tick).toBe(3));
  expect(frames).toHaveLength(3);
});

it('runs one round trip at a time in tick order, and drops the output of an update a reset overtook', async () => {
  const { live, frames, arm, answer } = await boardRun(5);
  await arm();
  await act(async () => live().step(3));
  expect(frames).toHaveLength(1);
  await answer(3);
  await waitFor(() => expect(live().tick).toBe(3));
  expect(frames).toEqual([frames[0], frames[0]! + 1, frames[0]! + 2]);
  expect(live().samples).toEqual(await onWasm(3));

  await act(async () => live().step(2));
  act(() => live().reset());
  await act(async () => live().step(2));
  expect(frames).toHaveLength(4);
  await answer(3);
  await waitFor(() => expect(live().tick).toBe(2));
  expect(live().samples).toEqual(await onWasm(2));
});

it('stops the run with the reason when an update fails, and on STOP ALL sends no more', async () => {
  const silent = await boardRun(5);
  await silent.arm();
  silent.board.silence(true);
  await act(async () => silent.live().step(10));
  await act(async () => silent.clock.advance(250));
  expect(silent.live().halted).toBe(`no output for tick ${silent.frames[0]} in 250 ms`);

  const stopped = await boardRun(5);
  await stopped.arm();
  await act(async () => stopped.live().step(10));
  act(() => {
    stopped.session.disarm();
    stopped.live().halt(STOP_ALL_REASON);
  });
  await stopped.answer(3);
  expect(stopped.live().halted).toBe(STOP_ALL_REASON);
  expect(stopped.frames).toHaveLength(1);
  expect(stopped.live().tick).toBe(0);
});

it('stops the run with the reason when the sim itself fails', async () => {
  // A drag the physics step cannot follow, which the scenario's checks take.
  const { live, arm } = await boardRun(0, { ...quadSquareMission, vehicle: { ...quadSquareMission.vehicle, dragKgS: 1e4 } });
  await arm();
  await act(async () => live().step(1_000));
  await waitFor(() => expect(live().halted).toBe('angle must be finite, got NaN'));
});

it('saves a log naming the STM32 core and hardware in the loop', async () => {
  const { live, hil, arm } = await boardRun();
  await arm();
  await act(async () => live().step(3));
  await waitFor(() => expect(live().tick).toBe(3));
  const { start } = runLogModel(runLogInput(scenario, live(), null, hilRunCore(hil))!);
  expect(start).toMatchObject({ platform: CORE_PLATFORM_STM32, source: LOG_SOURCE_HIL, coreId: hil.coreId });
});

it('stops the run when the board disarmed between updates, though armed again', async () => {
  const { clock, board, live, arm } = await boardRun();
  await arm();
  await act(async () => live().step(3));
  await waitFor(() => expect(live().tick).toBe(3));
  board.pressButton();
  await act(async () => clock.advance(100));
  await arm();
  await act(async () => live().step(3));
  expect(live().halted).toBe('the board disarmed: the run must be reset');
});

it("sends a reset run's calls once the update in flight is answered, so the board's refusal stops it", async () => {
  const { board, live, arm, answer } = await boardRun(5);
  await arm();
  await act(async () => live().step(3));
  board.refuseMissions(true);
  act(() => live().reset());
  await act(async () => live().step(3));
  await answer(3);
  expect(live().halted).toMatch(/^the board refused MISSION_LOAD \(sequence \d+\): out of range$/);
});

it('goes on after a frame from the board was lost while nothing was asked of it', async () => {
  const { clock, board, live, arm } = await boardRun();
  await arm();
  await act(async () => live().step(3));
  await waitFor(() => expect(live().tick).toBe(3));
  board.dropNext('out');
  await act(async () => clock.advance(200));
  act(() => live().reset());
  await act(async () => live().step(3));
  expect(live().halted).toBeUndefined();
  await waitFor(() => expect(live().tick).toBe(3));
});

it('names the build the board runs now, after it was flashed with another', async () => {
  const { clock, board, hil } = await boardRun();
  const run = hilRunCore(hil);
  const reflashed = (hil.coreId + 1) >>> 0;
  Object.assign(board, { coreId: reflashed });
  board.restart(RESET_CAUSE_POWER);
  clock.advance(100);
  expect({ ...run }).toEqual({ coreId: reflashed, sourceId: hil.sourceId, platform: CORE_PLATFORM_STM32, source: LOG_SOURCE_HIL });
});

it('asks the board for no more ticks on Pause, also when running to the end, which shows as playing', async () => {
  const { live, timeline, frames, arm, answer } = await boardRun(5);
  await arm();
  act(() => timeline().runToEnd());
  expect(timeline().playing).toBe(true);
  await answer(3);
  const sent = frames.length;
  act(() => timeline().togglePlay());
  expect(timeline().playing).toBe(false);
  await answer(5);
  expect(frames).toHaveLength(sent);
  await waitFor(() => expect(live().tick).toBe(sent));
});
