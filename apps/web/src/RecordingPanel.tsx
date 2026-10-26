import { createQuadRecording, quadRunToLog, type QuadReplayCheck, type QuadScenario } from '@dronelab/scenarios';
import type { LogReport } from '@dronelab/telemetry';
import { useRef, useState, type ChangeEvent } from 'react';

import { runBOf, type RunB } from './compareRun';
import { readImportedFile, recordingFileHash, type ImportedLog } from './logFile';
import { downloadBytes, downloadJson, isAxisRecording, logFileName, recordingFileName, type ImportedRecording } from './recordingFile';
import { runLogInput, type RunCore } from './runLog';
import type { LiveQuadSim } from './useQuadSim';
import './run-tools.css';

interface RecordingPanelProps {
  scenario: QuadScenario;
  live: Pick<LiveQuadSim, 'done' | 'events' | 'samples'>;
  imported: ImportedRecording | null;
  // Null until the replayed run is done.
  check: QuadReplayCheck | null;
  onImport(recording: ImportedRecording): void;
  // A log played back, shown over any recording until it is closed.
  log?: ImportedLog | null;
  onImportLog?(log: ImportedLog): void;
  // The core running the live run, which a log of the run names.
  core?: RunCore | null;
  onClose(): void;
  // The run compared with the one shown, B: drawn dashed over it, and in the Compare charts.
  compared?: RunB | null;
  onCompare?(b: RunB): void;
  onRemoveCompared?(): void;
}

const message = (e: unknown) => (e instanceof Error ? e.message : String(e));

export function RecordingPanel({
  scenario,
  live,
  imported,
  check,
  onImport,
  log = null,
  onImportLog,
  core,
  onClose,
  compared = null,
  onCompare,
  onRemoveCompared,
}: RecordingPanelProps) {
  const fileInput = useRef<HTMLInputElement>(null);
  const compareInput = useRef<HTMLInputElement>(null);
  const [problem, setProblem] = useState<string | null>(null);
  // Export writes the live run, which the page does not show while a recording is viewed or a log plays.
  const viewing = imported !== null && isAxisRecording(imported);
  const covered = viewing || log !== null;
  const replayed = imported && !isAxisRecording(imported) ? imported : null;
  const toLog = covered ? undefined : runLogInput(scenario, live, replayed, core);
  const cannotCompare = log ? null : viewing ? 'A single-axis run has nothing to compare with.' : live.done ? null : 'Compare is available once the run has finished.';

  const exportRun = () => {
    try {
      downloadJson(JSON.stringify(createQuadRecording(scenario, live)), recordingFileName(scenario.name));
      setProblem(null);
    } catch (e) {
      setProblem(`Export failed: ${message(e)}`);
    }
  };

  const exportLog = () => {
    if (!toLog) return;
    try {
      downloadBytes(quadRunToLog(toLog), logFileName(scenario.name, new Date()));
      setProblem(null);
    } catch (e) {
      setProblem(`Export failed: ${message(e)}`);
    }
  };

  const importFile = async (e: ChangeEvent<HTMLInputElement>) => {
    const file = e.target.files?.[0];
    // Cleared so that picking the same file again still fires a change.
    e.target.value = '';
    if (!file) return;
    try {
      const read = await readImportedFile(file);
      if (read.path === 'json') onImport(read.recording);
      else onImportLog?.(read.log);
      setProblem(null);
    } catch (error) {
      setProblem(`Import failed: ${message(error)}`);
    }
  };

  const compareFile = async (e: ChangeEvent<HTMLInputElement>) => {
    const file = e.target.files?.[0];
    e.target.value = '';
    if (!file) return;
    try {
      onCompare?.(runBOf(await readImportedFile(file), file.name));
      setProblem(null);
    } catch (error) {
      setProblem(`Compare failed: ${message(error)}`);
    }
  };

  return (
    <section className="card recording" aria-labelledby="recording-title">
      <header>
        <h2 id="recording-title">Recording</h2>
        <p className="subtitle">
          Save the finished run as JSON or as a log (.dlog), or load either: a JSON run replays on this flight core, a log plays back, and a
          single-axis run loads for viewing. Either can also be compared with the run shown, as B, drawn dashed over it.
        </p>
      </header>
      <div className="recording-actions">
        <button type="button" onClick={exportRun} disabled={!live.done || covered}>
          Export run
        </button>
        <button type="button" onClick={exportLog} disabled={!live.done || !toLog}>
          Export log
        </button>
        <button type="button" onClick={() => fileInput.current?.click()}>
          Import recording…
        </button>
        <input ref={fileInput} type="file" accept=".json,.dlog,application/json" hidden onChange={importFile} aria-label="Recording file" />
        {(imported || log) && (
          <button type="button" onClick={onClose}>
            {viewing && !log ? 'Close recording' : 'Close replay'}
          </button>
        )}
      </div>
      {covered ? (
        <p className="tool-hint">Close the {log ? 'log' : 'recording'} to export the live run.</p>
      ) : !live.done ? (
        <p className="tool-hint">Export is available once the run has finished.</p>
      ) : (
        replayed &&
        recordingFileHash(replayed) === undefined && (
          <p className="tool-hint">Export log needs the hash of the recording’s file, which the browser works out only over https or on localhost.</p>
        )
      )}
      {onCompare && (
        <div className="recording-actions">
          <button type="button" onClick={() => compareInput.current?.click()} disabled={cannotCompare !== null}>
            Compare with a file…
          </button>
          <input ref={compareInput} type="file" accept=".json,.dlog,application/json" hidden onChange={compareFile} aria-label="Comparison file" />
          {compared && (
            <button type="button" onClick={onRemoveCompared}>
              Remove B
            </button>
          )}
        </div>
      )}
      {onCompare && cannotCompare && <p className="tool-hint">{cannotCompare}</p>}
      {problem && (
        <p className="verdict" role="alert">
          <span className="icon critical" aria-hidden="true">
            ✗
          </span>
          {problem}
        </p>
      )}
      <ImportStatus imported={imported} check={check} log={log} compared={compared} />
    </section>
  );
}

// One live region for the panel's whole life: a region inserted already holding its text is not
// reliably announced, so what an import says, a log's report, and then a replay's verdict, fill this
// one.
function ImportStatus({ imported, check, log, compared }: Pick<RecordingPanelProps, 'imported' | 'check' | 'log' | 'compared'>) {
  return (
    <div role="status">
      {log ? (
        <LogStatus log={log} />
      ) : (
        imported &&
        (isAxisRecording(imported) ? (
          <p className="verdict">
            Showing the recorded run: a single-axis run (version {imported.version}) from the pivot this page no longer
            simulates, so it cannot be replayed.
          </p>
        ) : (
          <ReplayStatus check={check} />
        ))
      )}
      {compared && (
        <p className="tool-hint">
          Comparing with B, {compared.name}: {count(compared.run.model.tickCount, 'tick')}.
        </p>
      )}
    </div>
  );
}

const count = (n: number, one: string, many = `${one}s`) => `${n} ${n === 1 ? one : many}`;

// Everything the reader counted, frame layer first: none of it stops a log from playing.
export function logFindings(report: LogReport): string[] {
  const found: string[] = [];
  const add = (n: number, text: string) => {
    if (n > 0) found.push(text);
  };
  add(report.badCrc, `${count(report.badCrc, 'frame')} failed the CRC`);
  add(report.badVersion, `${count(report.badVersion, 'frame')} of an unknown frame version`);
  add(report.badLength, `${count(report.badLength, 'frame')} of an impossible length`);
  add(report.skippedBytes, `${count(report.skippedBytes, 'byte')} skipped between frames`);
  add(report.truncatedBytes, `${count(report.truncatedBytes, 'byte')} of a frame cut short`);
  add(report.damagedTailBytes, `a damaged tail: ${count(report.damagedTailBytes, 'byte')} after the last intact frame`);
  add(report.wrongLength, `${count(report.wrongLength, 'frame')} of the wrong length for its type, dropped`);
  add(report.unknownType, `${count(report.unknownType, 'frame')} of a type this page does not know, skipped`);
  const reserved = Object.entries(report.reserved);
  if (reserved.length > 0) {
    found.push(`reserved frames, counted and not decoded: ${reserved.map(([name, n]) => `${name.replace(/^MESSAGE_TYPE_/, '')} ${n}`).join(', ')}`);
  }
  add(report.lostFrames, `${count(report.lostFrames, 'frame')} lost in ${count(report.gaps.length, 'gap')}`);
  add(report.duplicates, `${count(report.duplicates, 'duplicate frame')}, dropped`);
  add(report.repeats, `${count(report.repeats, 'frame')} from earlier in the sequence, dropped`);
  add(report.headerMismatches, `${count(report.headerMismatches, 'header copy', 'header copies')} differing from the header`);
  add(report.restarts, `${count(report.restarts, 'later session')} after this one, not read`);
  add(report.timestampStepsBack, `${count(report.timestampStepsBack, 'timestamp')} stepping back`);
  add(report.lostTicks, `${count(report.lostTicks, 'tick')} lost`);
  add(report.tickRepeats, `${count(report.tickRepeats, 'tick frame')} repeating a tick or going back, skipped`);
  add(report.orphanOutputs, `${count(report.orphanOutputs, 'output')} without their tick's input`);
  add(report.heldDropped, `${count(report.heldDropped, 'frame')} held too long for a header, dropped`);
  if (report.refusal) found.push(`refused: ${report.refusal}`);
  return found;
}

function LogStatus({ log }: { log: ImportedLog }) {
  const { report, model, fileName } = log;
  const found = logFindings(report);
  return (
    <>
      <p className="verdict">
        Playing the log {fileName}: {count(report.frames, 'frame')}, {count(model.tickCount, 'tick')}.
      </p>
      {found.length === 0 ? (
        <p className="tool-hint">Every frame read intact and in order.</p>
      ) : (
        <ul className="log-findings">
          {found.map((text) => (
            <li key={text}>{text}</li>
          ))}
        </ul>
      )}
    </>
  );
}

export function ReplayStatus({ check }: { check: QuadReplayCheck | null }) {
  return (
    <p className={check ? 'verdict' : 'tool-hint'}>
      {check ? (
        <>
          <span className={check.matches ? 'icon good' : 'icon critical'} aria-hidden="true">
            {check.matches ? '✓' : '✗'}
          </span>
          {check.matches ? 'Replay matches recording' : `Replay differs from recording: ${check.reason}`}
        </>
      ) : (
        'Replaying the recording…'
      )}
    </p>
  );
}
