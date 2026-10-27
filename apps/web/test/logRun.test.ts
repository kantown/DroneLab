import {
  ARM_MODE_BENCH,
  MARKER_KIND_BARO,
  MARKER_KIND_GPS,
  MARKER_KIND_IMU,
  MARKER_KIND_KICK,
  MARKER_KIND_MAG,
  MARKER_KIND_RELEASE,
  MESSAGE_TYPE_ARM,
  MESSAGE_TYPE_DISARM,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_MARKER,
  MESSAGE_TYPE_MISSION_LOAD,
  MESSAGE_TYPE_SIM_TRUTH,
  type MarkerKind,
  type Waypoint,
} from '@dronelab/flight-wasm';
import { fromBinaryAngle } from '@dronelab/physics';
import { readLog, type TickView } from '@dronelab/telemetry';
import { describe, expect, it } from 'vitest';

import type { ImportedLog } from '../src/logFile';
import { LogSamples, logRunOf } from '../src/logRun';
import { quadTarget, tickSamples } from '../src/tickView';
import { flightSamples, logStart, ORIGIN, tickMessages, tickViews, writeLog, type LogEntry } from './logs';

const START_US = 1_000_000;
const views = tickViews(flightSamples(100)).map((view) => ({ ...view, timeUs: view.timeUs + START_US }));
const waypoint = (i: number): Waypoint => ({ latitudeBam: 300_000_000 + i, longitudeBam: 120_000_000 - i, altitudeM: i });
const marker = (tick: number, kind: MarkerKind, x = 0): LogEntry => ({
  message: { type: MESSAGE_TYPE_MARKER, payload: { tick, kind, deltaBodyRateRadS: { x, y: 0, z: 0 } } },
  timeUs: START_US + tick * 2000,
});
const missionLoad = (tick: number, waypoints: Waypoint[], current: number): LogEntry => ({
  message: { type: MESSAGE_TYPE_MISSION_LOAD, payload: { current }, items: waypoints },
  timeUs: START_US + tick * 2000,
});

// The calls of a run with a mission loaded at the start and again at tick 50, a release, a kick, each
// sensor's change and an ARM and a DISARM between them.
function entries({ truth = true } = {}): LogEntry[] {
  const ticks = tickMessages(views, { truth });
  const at = (tick: number) => ticks.findIndex((entry) => entry.timeUs >= START_US + tick * 2000);
  const inserts: [number, LogEntry[]][] = [
    [0, [missionLoad(0, [waypoint(1), waypoint(2)], 0)]],
    [20, [marker(20, MARKER_KIND_RELEASE)]],
    [30, [marker(30, MARKER_KIND_KICK, 0.5), { message: { type: MESSAGE_TYPE_ARM, payload: { mode: ARM_MODE_BENCH } }, timeUs: START_US + 30 * 2000 }]],
    [50, [missionLoad(50, [waypoint(3)], 0), marker(50, MARKER_KIND_IMU), marker(50, MARKER_KIND_GPS)]],
    [70, [marker(70, MARKER_KIND_BARO), marker(70, MARKER_KIND_MAG), { message: { type: MESSAGE_TYPE_DISARM }, timeUs: START_US + 70 * 2000 }]],
  ];
  for (const [tick, list] of inserts.reverse()) ticks.splice(at(tick), 0, ...list);
  return ticks;
}

function imported(bytes: Uint8Array, fileName = 'flight.dlog'): ImportedLog {
  const read = readLog(bytes);
  if (!read.ok) throw new Error(read.reason);
  return { fileName, model: read.model, report: read.report };
}

describe('logRunOf', () => {
  const log = imported(writeLog(entries()));
  const run = logRunOf(log);

  it('keeps the file, its model and its report', () => {
    expect(run).toMatchObject({ fileName: 'flight.dlog', model: log.model, report: log.report });
    expect(run.chunks).toEqual(log.model.chunks());
  });

  it('times the run from the log’s start, at the header’s control period', () => {
    expect(run.startUs).toBe(START_US);
    expect(run.durationS).toBe(0.198);
    expect(run.controlDtS).toBe(Math.fround(0.002));
  });

  it('places the run at the header’s origin, and nowhere without one', () => {
    expect(run.origin).toEqual({ ...ORIGIN, latitudeRad: fromBinaryAngle(logStart().originLatitudeBam), longitudeRad: fromBinaryAngle(logStart().originLongitudeBam) });
    expect(logRunOf(imported(writeLog(entries(), logStart({ flags: 0 })))).origin).toBeUndefined();
  });

  it('says whether the log has truth', () => {
    expect(run.truth).toBe(true);
    expect(logRunOf(imported(writeLog(entries({ truth: false })))).truth).toBe(false);
    // Of the wrong length, so the reader drops it.
    const dropped: LogEntry = { raw: MESSAGE_TYPE_SIM_TRUTH, timeUs: START_US };
    expect(logRunOf(imported(writeLog([dropped, ...entries({ truth: false })]))).truth).toBe(false);
  });

  it('takes the first target and mission as the run’s, and the later ones and the kicks as its events', () => {
    expect(run.target).toEqual(quadTarget(views[0]!.target!));
    expect(run.mission).toEqual([1, 2].map((i) => ({ latitudeRad: fromBinaryAngle(waypoint(i).latitudeBam), longitudeRad: fromBinaryAngle(waypoint(i).longitudeBam), altitudeM: i })));
    expect(run.events).toEqual([
      { tick: 30, event: { kind: 'kick', deltaBodyRateRadS: { x: 0.5, y: 0, z: 0 } } },
      {
        tick: 50,
        event: {
          kind: 'mission',
          waypoints: [{ latitudeRad: fromBinaryAngle(waypoint(3).latitudeBam), longitudeRad: fromBinaryAngle(waypoint(3).longitudeBam), altitudeM: 3 }],
          current: 0,
        },
      },
      { tick: 60, event: { kind: 'setpoint', target: quadTarget(views[60]!.target!) } },
    ]);
  });

  it('marks the release, the kick, each sensor change, ARM and DISARM on the timeline, at their times', () => {
    expect(run.releaseTick).toBe(20);
    expect(run.markers).toEqual([
      { timeS: 0.04, kind: 'release', label: 'Release' },
      { timeS: 0.06, kind: 'kick', label: 'Kick' },
      { timeS: 0.06, kind: 'arm', label: 'ARM' },
      { timeS: 0.1, kind: 'sensor', label: 'IMU change' },
      { timeS: 0.1, kind: 'sensor', label: 'GPS change' },
      { timeS: 0.14, kind: 'sensor', label: 'Barometer change' },
      { timeS: 0.14, kind: 'sensor', label: 'Magnetometer change' },
      { timeS: 0.14, kind: 'disarm', label: 'DISARM' },
    ]);
  });

  it('starts the 3D view at the first tick’s pose: the truth, or the estimate without it', () => {
    expect(run.initial).toEqual({ positionM: views[0]!.truth!.positionM, attitude: views[0]!.truth!.attitude });
    const truthless = logRunOf(imported(writeLog(entries({ truth: false }))));
    expect(truthless.initial).toEqual({ positionM: views[0]!.output!.positionM, attitude: views[0]!.output!.attitude });
  });

  it('starts the 3D view level at the origin when the first tick has neither truth nor estimate', () => {
    const estimateOrTruth = (type: number) => type === MESSAGE_TYPE_FLIGHT_OUTPUT || type === MESSAGE_TYPE_SIM_TRUTH;
    const bare = logRunOf(imported(writeLog(entries().filter((entry) => !('message' in entry && entry.timeUs === START_US && estimateOrTruth(entry.message.type))))));
    expect(bare.model.tick(0).sensors).toBeDefined();
    expect(bare.initial).toEqual({ positionM: { x: 0, y: 0, z: 0 }, attitude: { w: 1, x: 0, y: 0, z: 0 } });
  });

  it('starts the 3D view level at the origin when the first tick’s estimate has no position', () => {
    const lost = views.map((view, i) => (i === 0 ? { ...view, output: { ...view.output!, positionM: { x: Number.NaN, y: 0, z: 0 } } } : view));
    const run = logRunOf(imported(writeLog(tickMessages(lost, { truth: false }))));
    expect(run.model.tick(0).output?.attitude).toEqual(views[0]!.output!.attitude);
    expect(run.initial).toEqual({ positionM: { x: 0, y: 0, z: 0 }, attitude: { w: 1, x: 0, y: 0, z: 0 } });
  });

  it('starts a log with no tick, target or mission level at the origin, with nothing to fly', () => {
    const empty = logRunOf(imported(writeLog([])));
    expect(empty.initial).toEqual({ positionM: { x: 0, y: 0, z: 0 }, attitude: { w: 1, x: 0, y: 0, z: 0 } });
    expect(Number.isNaN(empty.target.rollRad)).toBe(true);
    expect(empty.mission).toEqual([]);
    expect(empty.events).toEqual([]);
    expect(empty.markers).toEqual([]);
    expect(empty.releaseTick).toBeUndefined();
    expect(empty.durationS).toBe(0);
  });
});

describe('LogSamples', () => {
  const place = { startUs: 0, origin: ORIGIN, truth: true };
  const base = tickViews(flightSamples(10));

  it('converts each view, and hands back the same lists while nothing changes', () => {
    const samples = new LogSamples(place);
    const lists = samples.update(base);
    expect(lists.chart).toEqual(base.map((view) => tickSamples(view, place).chart));
    expect(lists.scene).toEqual(base.map((view) => tickSamples(view, place).scene));
    expect(samples.update(base)).toBe(lists);
    expect(samples.update(base.slice())).toBe(lists);
  });

  it('converts only what is new, and cuts what is gone', () => {
    const samples = new LogSamples(place);
    const first = samples.update(base.slice(0, 6));
    const grown = samples.update(base);
    expect(grown.chart.slice(0, 6)).toEqual(first.chart);
    expect(grown.chart.slice(0, 5).every((sample, i) => sample === first.chart[i])).toBe(true);
    expect(grown.chart).toHaveLength(10);
    const cut = samples.update(base.slice(0, 4));
    expect(cut.chart).toHaveLength(4);
    expect(cut.scene).toHaveLength(4);
    expect(cut.chart.every((sample, i) => sample === grown.chart[i])).toBe(true);
  });

  it('converts the last view again once it has taken more frames', () => {
    const samples = new LogSamples(place);
    const partial: TickView = { tick: 0, timeUs: 0, dtS: base[0]!.dtS, sensors: base[0]!.sensors };
    const list = [partial];
    expect(Number.isNaN(samples.update(list).chart[0]!.output.motorFrontLeft)).toBe(true);
    partial.output = base[0]!.output;
    expect(samples.update(list).chart[0]!.output.motorFrontLeft).toBe(base[0]!.output!.motorFrontLeft);
    partial.truth = base[0]!.truth;
    expect(samples.update(list).chart[0]!.positionM).toBe(base[0]!.truth!.positionM);
  });

  it('converts everything again after a restart gave new views', () => {
    const samples = new LogSamples(place);
    samples.update(base);
    const again = base.map((view) => ({ ...view, timeUs: view.timeUs + 2000 }));
    expect(samples.update(again).chart.map((sample) => sample.tS)).toEqual(again.map((view) => view.timeUs / 1e6));
  });
});
