import {
  createAxisRecording,
  isReplayable,
  parseAxisRecording,
  type AxisReplayCheck,
  type AxisScenario,
  type ImportedAxisRecording,
} from '@dronelab/scenarios';
import { useRef, useState, type ChangeEvent } from 'react';

import { downloadJson, recordingFileName } from './recordingFile';
import type { LiveAxisSim } from './useAxisSim';
import './run-tools.css';

interface RecordingPanelProps {
  scenario: AxisScenario;
  live: Pick<LiveAxisSim, 'done' | 'events' | 'samples'>;
  imported: ImportedAxisRecording | null;
  // Null until the replayed run is done.
  check: AxisReplayCheck | null;
  onImport(recording: ImportedAxisRecording): void;
  onClose(): void;
}

const message = (e: unknown) => (e instanceof Error ? e.message : String(e));

export function RecordingPanel({ scenario, live, imported, check, onImport, onClose }: RecordingPanelProps) {
  const fileInput = useRef<HTMLInputElement>(null);
  const [problem, setProblem] = useState<string | null>(null);
  // Export writes the live run, which the page does not show while a recording is viewed.
  const viewing = imported !== null && !isReplayable(imported);

  const exportRun = () => {
    try {
      downloadJson(JSON.stringify(createAxisRecording(scenario, live)), recordingFileName(scenario.name));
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
      onImport(parseAxisRecording(JSON.parse(await file.text())));
      setProblem(null);
    } catch (error) {
      setProblem(`Import failed: ${message(error)}`);
    }
  };

  return (
    <section className="card recording" aria-labelledby="recording-title">
      <header>
        <h2 id="recording-title">Recording</h2>
        <p className="subtitle">Save the finished run as JSON, or load one to replay it on this flight core.</p>
      </header>
      <div className="recording-actions">
        <button type="button" onClick={exportRun} disabled={!live.done || viewing}>
          Export run
        </button>
        <button type="button" onClick={() => fileInput.current?.click()}>
          Import recording…
        </button>
        <input ref={fileInput} type="file" accept=".json,application/json" hidden onChange={importFile} aria-label="Recording file" />
        {imported && (
          <button type="button" onClick={onClose}>
            {viewing ? 'Close recording' : 'Close replay'}
          </button>
        )}
      </div>
      {viewing ? (
        <p className="tool-hint">Close the recording to export the live run.</p>
      ) : (
        !live.done && <p className="tool-hint">Export is available once the run has finished.</p>
      )}
      {problem && (
        <p className="verdict" role="alert">
          <span className="icon critical" aria-hidden="true">
            ✗
          </span>
          {problem}
        </p>
      )}
      <ImportStatus imported={imported} check={check} />
    </section>
  );
}

// One live region for the panel's whole life: a region inserted already holding its text is not
// reliably announced, so what an import says, and then a replay's verdict, fill this one.
function ImportStatus({ imported, check }: Pick<RecordingPanelProps, 'imported' | 'check'>) {
  return (
    <div role="status">
      {imported &&
        (isReplayable(imported) ? (
          <ReplayStatus check={check} />
        ) : (
          <p className="verdict">
            Showing the recorded run: version {imported.version} was recorded by a controller that read the true roll, so it
            cannot be replayed on this core.
          </p>
        ))}
    </div>
  );
}

export function ReplayStatus({ check }: { check: AxisReplayCheck | null }) {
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
