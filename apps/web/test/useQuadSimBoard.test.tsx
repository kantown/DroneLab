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
} from '@dronelab/flight-wasm';
import { createQuadSim, quadRollRecovery } from '@dronelab/scenarios';
import { DeviceSession, FakeHilBoard, HilCore, ManualClock, MockTransport } from '@dronelab/telemetry';
import { act, cleanup, renderHook, waitFor } from '@testing-library/react';
import { afterEach, expect, it } from 'vitest';

import { runLogModel } from '../src/compareRun';
import { boardCore, hilRunCore, STOP_ALL_REASON } from '../src/hil';
import { runLogInput } from '../src/runLog';
import { useQuadSim } from '../src/useQuadSim';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const scenario = quadRollRecovery;

afterEach(cleanup);

// The hook over a HIL board joined on a mock link, the board not armed; `frames` holds the
// SENSOR_FRAME ticks as the board receives them.
async function boardRun(answerDelayMs = 0) {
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
  const view = renderHook(() => useQuadSim(scenario, core));
  const live = () => view.result.current.live!;
  // Then 100 ms on, so the session has the board's status saying so.
  const arm = async () => {
    session.arm(ARM_MODE_HIL_LOCKSTEP);
    await act(async () => clock.advance(100));
  };
  // Each answer comes answerDelayMs after its frame, and the next frame goes once it is in.
  const answer = async (count: number) => {
    for (let i = 0; i < count; i++) await act(async () => clock.advance(answerDelayMs));
  };
  return { clock, board, session, hil, live, frames, arm, answer };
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

it('saves a log naming the STM32 core and hardware in the loop', async () => {
  const { live, hil, arm } = await boardRun();
  await arm();
  await act(async () => live().step(3));
  await waitFor(() => expect(live().tick).toBe(3));
  const { start } = runLogModel(runLogInput(scenario, live(), null, hilRunCore(hil))!);
  expect(start).toMatchObject({ platform: CORE_PLATFORM_STM32, source: LOG_SOURCE_HIL, coreId: hil.coreId });
});
