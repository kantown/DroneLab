import { quadRunToLog, type QuadLogInput, type QuadSample } from '@dronelab/scenarios';
import { readLog, type RunColumns } from '@dronelab/telemetry';

import { recordingFileHash, type ImportedFile, type ImportedLog } from './logFile';
import { logRunOf, type LogRun } from './logRun';
import { isAxisRecording } from './recordingFile';
import { tickSamples } from './tickView';

// The run drawn dashed over the one shown, A, and compared with it.
export interface RunB {
  name: string;
  run: LogRun;
  // Every tick's, as the charts draw a log's.
  samples: readonly QuadSample[];
}

function read(bytes: Uint8Array): Omit<ImportedLog, 'fileName'> {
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
  return runBOfLog({ fileName, ...read(bytes) });
}

// A run the page flew, through the log Export log writes, so both sides are columns of a log.
export const runColumns = (input: QuadLogInput): RunColumns => read(quadRunToLog(input)).model.columns;
