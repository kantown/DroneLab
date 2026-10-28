import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createFlightCore } from '@dronelab/flight-wasm';
import { FLIGHT_FLAG_UNALIGNED, FrameParser, LOG_FLAG_REAL_TIME, MESSAGE_TYPE_HIL_TICK, MESSAGE_TYPE_SENSOR_FRAME, decodeMessage, type HilTick } from '@dronelab/protocol';
import { QUAD_SAMPLE_FIELDS, evaluateQuadRun, quadHover, type QuadSample } from '@dronelab/scenarios';
import { emptyReport, FakeHilBoard, ManualClock, MockTransport, readLog, replayOpenLoop } from '@dronelab/telemetry';
import { describe, expect, it } from 'vitest';

import { hil, type HilRun, type HilScenario } from '../src/hil';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const wasmCore = () => createFlightCore(wasm);

const HOVER: HilScenario = { scenario: quadHover, schedule: [], bounded: true };
const CARRIED = ['motorFrontLeft', 'motorFrontRight', 'motorRearRight', 'motorRearLeft', 'flags'] as const;

// Over a FakeHilBoard around the page's WASM build, on one test clock with the host's 1 ms timer.
async function realTime(entries: HilScenario[], rateError = 0) {
  const clock = new ManualClock();
  const [host, device] = MockTransport.pair();
  new FakeHilBoard(device, { clock, core: await wasmCore(), rateError });
  const report = await hil(host, entries, { clock, wait: async (ms) => clock.advance(ms), wasmCore, simId: 0x51d, realTime: true });
  return report.runs;
}

const [hover] = (await realTime([HOVER])) as [HilRun];
// Settled from 2 s.
const [fast] = (await realTime([{ ...HOVER, scenario: { ...quadHover, durationS: 4 } }], 0.01)) as [HilRun];
const SHORT_HOVER: HilScenario = { ...HOVER, scenario: { ...quadHover, durationS: 1 } };
const [, later] = (await realTime([SHORT_HOVER, SHORT_HOVER])) as [HilRun, HilRun];

const carried = ({ output }: QuadSample) => CARRIED.map((field) => output[field]);

describe('a real-time HIL run against FakeHilBoard', () => {
  it("completes a hover flown on the newest HIL_TICK's motors and flags, with NaN in the other outputs and the motors 0 before the first", () => {
    expect(hover.checks.filter(({ ok }) => !ok)).toEqual([]);
    expect(hover.hil).toHaveLength(hover.wasm.length);
    const { hilTicks } = hover.realTime!;
    expect(hilTicks[0]).toEqual([]);
    expect(carried(hover.hil[0]!)).toEqual([0, 0, 0, 0, FLIGHT_FLAG_UNALIGNED]);

    let newest: HilTick | undefined;
    const expected = hilTicks.map((ticks, tick) => {
      newest = ticks.at(-1) ?? newest;
      return newest ? CARRIED.map((field) => newest![field]) : carried(hover.hil[tick]!);
    });
    expect(hover.hil.map(carried)).toEqual(expected);
    const unknown = QUAD_SAMPLE_FIELDS.filter(([path]) => path.startsWith('output.') && !CARRIED.some((field) => path === `output.${field}`));
    expect(unknown.filter(([, get]) => hover.hil.some((sample) => !Number.isNaN(get(sample)))).map(([path]) => path)).toEqual([]);
  });

  it('judges finite values on the fields HIL_TICK carries alone, so a NaN motor command still fails', () => {
    const { criteria } = quadHover;
    expect(evaluateQuadRun(hover.hil, criteria, { realTime: true })).toEqual({ passed: true, failures: [] });
    expect(evaluateQuadRun(hover.hil, criteria).failures).toContain('finite values violated at t=0.000 s');
    const nanMotor = hover.hil.map((sample, tick) => (tick === 1000 ? { ...sample, output: { ...sample.output, motorRearLeft: NaN } } : sample));
    expect(evaluateQuadRun(nanMotor, criteria, { realTime: true }).failures).toContain('finite values violated at t=2.000 s');
  });

  it('counts about 1 % stale ticks on a board clock 1 % fast, and none on the host’s', () => {
    const { updates, staleTicks, skippedInputs } = fast.realTime!;
    expect(fast.checks.filter(({ ok }) => !ok)).toEqual([]);
    expect(staleTicks / updates).toBeGreaterThan(0.008);
    expect(staleTicks / updates).toBeLessThan(0.012);
    expect(skippedInputs).toBe(0);
    expect(hover.realTime).toMatchObject({ staleTicks: 0, skippedInputs: 0 });
  });

  it("measures each frame's round trip to the first HIL_TICK that used it, and the inputs' ages", () => {
    // The fake's link is instant and its clock the host's, so the board's next step uses each frame
    // once: its age there is its round trip.
    const { inputAgeUs } = hover.realTime!;
    expect(inputAgeUs.median).toBeGreaterThan(0);
    expect(inputAgeUs.median).toBeLessThanOrEqual(2000);
    expect(inputAgeUs.p99).toBe(inputAgeUs.median);
    expect(hover.timing!.roundTripMs).toEqual({ median: inputAgeUs.median / 1000, p99: inputAgeUs.p99 / 1000 });
  });

  it("names in a later run's log the frames of that run that its HIL_TICKs used", () => {
    const sensorTicks = new Set<number>();
    const inputTicks = new Set<number>();
    const parser = new FrameParser();
    parser.push(later.log!);
    for (let result = parser.next(); result; result = parser.next()) {
      if (result.kind !== 'frame') continue;
      const message = decodeMessage(result.frame.type, result.frame.payload);
      if (message.type === MESSAGE_TYPE_SENSOR_FRAME) sensorTicks.add(message.payload.tick);
      if (message.type === MESSAGE_TYPE_HIL_TICK) inputTicks.add(message.payload.inputTick);
    }
    expect(inputTicks.size).toBeGreaterThan(0);
    expect([...inputTicks].filter((tick) => !sensorTicks.has(tick))).toEqual([]);
  });

  it('logs the run flagged real-time, a log that reads without faults and that open-loop replay refuses, saying why', async () => {
    const read = readLog(hover.log!);
    if (!read.ok) throw new Error(read.reason);
    expect(read.report).toEqual({ ...emptyReport(), frames: read.report.frames, headers: read.report.headers });
    expect(read.model.start.flags & LOG_FLAG_REAL_TIME).toBe(LOG_FLAG_REAL_TIME);
    expect(replayOpenLoop(read.model, await wasmCore()).run().verdict).toMatchObject({
      kind: 'refused',
      reason: 'the log is a real-time run, whose inputs are not one per update',
    });
  });
});
