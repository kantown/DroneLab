import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore } from '@dronelab/flight-wasm';
import { CORE_PLATFORM_STM32, FrameParser, LOG_SOURCE_HIL, MESSAGE_TYPE_CONTROL_TARGET } from '@dronelab/protocol';
import { QUAD_SAMPLE_FIELDS, quadAltitudeStep, quadAltitudeStepSchedule, quadGust, quadGustSchedule, quadHover } from '@dronelab/scenarios';
import { emptyReport, FakeHilBoard, ManualClock, MockTransport, readLog, type DeviceClock, type Transport } from '@dronelab/telemetry';
import { describe, expect, it } from 'vitest';

import { HIL_SCENARIOS, HIL_SUITE, hil, type HilScenario, type HilRun } from '../src/hil';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const wasmCore = () => createFlightCore(wasm);

// Its setpoints change the target at 5 s and 7.5 s.
const ALTITUDE_STEP: HilScenario = { scenario: quadAltitudeStep, schedule: quadAltitudeStepSchedule, bounded: true };
// Settled from 2 s, so it fails on WASM as on the board.
const SHORT_HOVER: HilScenario = { scenario: { ...quadHover, durationS: 1 }, schedule: [], bounded: true };
// Cut a second after the gust from 20 s to 22 s.
const GUST: HilScenario = { scenario: { ...quadGust, durationS: 23 }, schedule: quadGustSchedule, bounded: false };

interface Bench {
  entry?: HilScenario;
  // Picks the host frames lost on the way, by type and how many of that type came before.
  lose?(type: number, before: number): boolean;
  // How long each WASM core's making takes on the clock, with no timer firing, as on an event loop
  // the reference run blocks.
  stallMs?: number;
}

// Over a FakeHilBoard around the page's WASM build.
async function bench({ entry = ALTITUDE_STEP, lose = () => false, stallMs = 0 }: Bench = {}) {
  const manual = new ManualClock();
  let stalledMs = 0;
  const clock: DeviceClock = { now: () => manual.now() + stalledMs, every: (periodMs, run) => manual.every(periodMs, run) };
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
  const stalled = () => {
    stalledMs += stallMs;
    return wasmCore();
  };
  return hil(lossy, [entry], { clock, wait: async (ms) => manual.advance(ms), wasmCore: stalled, simId: 0x51d });
}

const whole = await bench();
const [completed] = whole.runs;
// The setpoint at 5 s.
const [failed] = (await bench({ lose: (type, before) => type === MESSAGE_TYPE_CONTROL_TARGET && before === 1 })).runs;
const [short] = (await bench({ entry: SHORT_HOVER, stallMs: 700 })).runs;
const [gust] = (await bench({ entry: GUST })).runs;

const differing = (run: HilRun) => QUAD_SAMPLE_FIELDS.filter(([, get]) => run.hil.some((sample, tick) => !Object.is(get(sample), get(run.wasm[tick]!)))).map(([path]) => path);

describe('a lockstep HIL run against FakeHilBoard', () => {
  it('equals the WASM run bit for bit, under the scenario with its schedule', () => {
    expect(completed!.checks.filter(({ ok }) => !ok)).toEqual([]);
    expect(completed!.hil).toHaveLength(completed!.wasm.length);
    expect(differing(completed!)).toEqual([]);
    expect(short!.checks.find(({ name }) => name === 'verdict')).toEqual({ name: 'verdict', ok: true, detail: 'fail (no samples at or after t=2 s), as on WASM' });
  });

  it('equals the WASM run bit for bit through a gust, the wind on the host', () => {
    expect(gust!.checks.filter(({ ok }) => !ok)).toEqual([]);
    expect(gust!.hil).toHaveLength(gust!.wasm.length);
    expect(differing(gust!)).toEqual([]);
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

  it('arms after a WASM run that held up the heartbeat past the 500 ms the board allows', () => {
    expect(short!.checks[0]).toEqual({ name: 'run', ok: true, detail: '501 ticks' });
  });

  it('leaves the board disarmed when the run ends, also when it fails', () => {
    for (const { checks } of [completed!, failed!]) expect(checks.at(-1)).toEqual({ name: 'disarm', ok: true, detail: 'disarmed after the run' });
  });
});

it('the bench suite flies the ground and the wind', () => {
  expect(HIL_SUITE).toEqual(expect.arrayContaining(['takeoff and landing', 'gust']));
  const known = HIL_SCENARIOS.map(({ scenario }) => scenario.name);
  expect(HIL_SUITE.filter((name) => !known.includes(name))).toEqual([]);
});
