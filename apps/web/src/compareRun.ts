import { geodeticFromNed, nedFromGeodetic, type Geodetic, type Vec3 } from '@dronelab/physics';
import { quadRunToLog, type QuadEventAt, type QuadLogInput, type QuadSample } from '@dronelab/scenarios';
import { readLog, type LogModel, type ReplayResult } from '@dronelab/telemetry';

import { recordingFileHash, type ImportedFile, type ImportedLog } from './logFile';
import { logRunOf, type LogRun } from './logRun';
import type { ChartPlace, Lacks } from './QuadCharts';
import { isAxisRecording } from './recordingFile';
import { LogClock, type TickClock } from './tickClock';
import { tickSamples } from './tickView';

// The run drawn dashed over the one shown, A, and compared with it.
export interface RunB {
  name: string;
  run: LogRun;
  // Every tick's, as the charts draw a log's.
  samples: readonly QuadSample[];
}

export function readRunLog(bytes: Uint8Array): Omit<ImportedLog, 'fileName'> {
  const result = readLog(bytes);
  if (!result.ok) throw new Error(result.reason);
  return { model: result.model, report: result.report };
}

export function runBOfLog(log: ImportedLog): RunB {
  const run = logRunOf(log);
  const samples = Array.from({ length: run.model.tickCount }, (_, i) => tickSamples(run.model.tick(i), run).chart);
  return { name: log.fileName, run, samples };
}

// A recording is compared as the log Export log would write of it. Throws with what is wrong.
export function runBOf(file: ImportedFile, fileName: string): RunB {
  if (file.path === 'log') return runBOfLog(file.log);
  const { recording } = file;
  if (isAxisRecording(recording)) throw new Error('a single-axis recording has no quad run to compare');
  // The hash only names the log's session, which a comparison does not read.
  const bytes = quadRunToLog({ ...recording, fromRecording: true, recordingHash: recordingFileHash(recording) ?? 0 });
  return runBOfLog({ fileName, ...readRunLog(bytes) });
}

// A run the page flew, as the log Export log writes, so both sides of a comparison are logs.
export const runLogModel = (input: QuadLogInput): LogModel => readRunLog(quadRunToLog(input)).model;

// The replayed run, which has a log unless the replay was refused.
export function runBOfReplay({ log, report }: ReplayResult, name: string): RunB | undefined {
  return log && report && runBOfLog({ fileName: name, model: log, report });
}

// What B is drawn against: where A's ticks are on the page's time axis, from A's start, and what A's
// positions are measured from.
export interface RunA {
  clock: TickClock;
  // The log time A's page time counts from.
  startUs: number;
  // The header's, an f32, as compareRuns compares it.
  controlDtS: number;
  origin?: Geodetic;
}

// B as A's charts draw it: on A's time axis, its truth in A's frame, and what its charts read beside
// the samples, its own.
export interface ChartB {
  samples: readonly QuadSample[];
  lacks: Lacks;
  events: readonly QuadEventAt[];
  // Its start's altitude and its mission, in A's frame; none when A has no place.
  place?: ChartPlace;
  // From the page's time to B's ticks.
  clock: TickClock;
}

const finite = ({ x, y, z }: Vec3) => Number.isFinite(x + y + z);
const sameOrigin = (p: Geodetic, q: Geodetic) => p.latitudeRad === q.latitudeRad && p.longitudeRad === q.longitudeRad && p.altitudeM === q.altitudeM;

// Each B tick where compareRuns pairs it: by tick onto A's clock at the same nominal period, otherwise
// at its own log time, as B is held onto A's ticks by time.
export function placeB({ run, samples }: RunB, a: RunA): ChartB {
  const byTick = run.controlDtS === a.controlDtS;
  const { origin: from } = run;
  const { origin: to } = a;
  const shift = from && to && !sameOrigin(from, to) ? (p: Vec3) => nedFromGeodetic(to, geodeticFromNed(from, p)) : undefined;
  const intoA = (p: Vec3) => (shift && finite(p) ? shift(p) : p);
  const ticks: number[] = [];
  const timesUs: number[] = [];
  const placed = samples.map((sample, i): QuadSample => {
    const { tick, timeUs } = run.model.tickTime(i);
    const tS = byTick ? a.clock.timeS(tick) : (timeUs - a.startUs) / 1e6;
    ticks.push(tick);
    timesUs.push(Math.round(tS * 1e6));
    return { ...sample, tS, positionM: intoA(sample.positionM) };
  });
  const clock = new LogClock({ tickCount: ticks.length, tickTime: (i) => ({ tick: ticks[i]!, timeUs: timesUs[i]!, lastUs: timesUs[i]! }) }, 0, run.controlDtS);
  return {
    samples: placed,
    lacks: { truth: !run.truth, imuParams: true },
    events: run.events,
    ...(to && { place: { origin: to, startAltitudeM: -intoA(run.initial.positionM).z, mission: run.mission } }),
    clock,
  };
}
