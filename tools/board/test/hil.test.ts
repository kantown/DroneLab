import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore } from '@dronelab/flight-wasm';
import { CORE_PLATFORM_STM32, FrameParser, LOG_SOURCE_HIL, MESSAGE_TYPE_CONTROL_TARGET } from '@dronelab/protocol';
import { QUAD_SAMPLE_FIELDS, quadAltitudeStep, quadAltitudeStepSchedule } from '@dronelab/scenarios';
import { emptyReport, FakeHilBoard, ManualClock, MockTransport, readLog, type Transport } from '@dronelab/telemetry';
import { describe, expect, it } from 'vitest';

import { hil, type HilScenario } from '../src/hil';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const wasmCore = () => createFlightCore(wasm);

// Its setpoints change the target at 5 s and 7.5 s.
const ALTITUDE_STEP: HilScenario = { scenario: quadAltitudeStep, schedule: quadAltitudeStepSchedule, bounded: true };

// Over a FakeHilBoard around the page's WASM build. `lose` picks the host frames lost on the way,
// by type and how many of that type came before.
async function bench(lose: (type: number, before: number) => boolean = () => false) {
  const clock = new ManualClock();
  const [host, device] = MockTransport.pair();
  new FakeHilBoard(device, { clock, core: await wasmCore() });
  const sent = new Map<number, number>();
  const lossy: Transport = {
    listen: (listener) => host.listen(listener),
    send: (bytes) => {
      const parser = new FrameParser();
      parser.push(bytes);
      const result = parser.next();
      const type = result?.kind === 'frame' ? result.frame.type : -1;
      const before = sent.get(type) ?? 0;
      sent.set(type, before + 1);
      if (!lose(type, before)) host.send(bytes);
    },
    close: () => host.close(),
  };
  return hil(lossy, [ALTITUDE_STEP], { clock, wait: async (ms) => clock.advance(ms), wasmCore, simId: 0x51d });
}

const whole = await bench();
const [completed] = whole.runs;
// The setpoint at 5 s.
const lost = await bench((type, before) => type === MESSAGE_TYPE_CONTROL_TARGET && before === 1);
const [failed] = lost.runs;

describe('a lockstep HIL run against FakeHilBoard', () => {
  it('equals the WASM run bit for bit, under the scenario with its schedule', () => {
    expect(completed!.checks.filter(({ ok }) => !ok)).toEqual([]);
    expect(completed!.hil).toHaveLength(completed!.wasm.length);
    const differing = QUAD_SAMPLE_FIELDS.filter(([, get]) => completed!.hil.some((sample, tick) => !Object.is(get(sample), get(completed!.wasm[tick]!))));
    expect(differing.map(([path]) => path)).toEqual([]);
  });

  it("logs the run as HIL under the board's ids, a log that reads without faults and replays through WASM as a match", async () => {
    const read = readLog(completed!.log!);
    if (!read.ok) throw new Error(read.reason);
    expect(read.report).toEqual({ ...emptyReport(), frames: read.report.frames, headers: read.report.headers });
    const { coreId, sourceId } = whole.board!;
    expect(read.model.start).toMatchObject({ source: LOG_SOURCE_HIL, platform: CORE_PLATFORM_STM32, coreId, sourceId });
    expect(coreId).not.toBe((await wasmCore()).coreId);
    // The fake names a build of its own, around the very WASM build it replays through.
    expect(completed!.replay).toMatchObject({ verdict: { kind: 'match', ticks: completed!.wasm.length }, expectation: 'same sources, other build' });
  });

  it('fails the run at a lost frame, naming the tick', () => {
    expect(failed!.checks[0]).toEqual({
      name: 'run',
      ok: false,
      detail: expect.stringMatching(/^failed at tick 2500 \(5\.000 s\): the board refused SENSOR_FRAME of tick 2500 \(sequence \d+\): it did not get CONTROL_TARGET \(sequence \d+\)$/),
    });
    expect(failed!.hil).toHaveLength(2500);
  });

  it('leaves the board disarmed when the run ends, also when it fails', () => {
    for (const { checks } of [completed!, failed!]) expect(checks.at(-1)).toEqual({ name: 'disarm', ok: true, detail: 'disarmed after the run' });
  });
});
