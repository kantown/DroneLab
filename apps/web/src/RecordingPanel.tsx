import { createQuadRecording, type QuadReplayCheck, type QuadScenario } from '@dronelab/scenarios';
import { useRef, useState, type ChangeEvent } from 'react';

import { downloadJson, isAxisRecording, parseRecording, recordingFileName, type ImportedRecording } from './recordingFile';
import type { LiveQuadSim } from './useQuadSim';
import './run-tools.css';

interface RecordingPanelProps {
  scenario: QuadScenario;
  live: Pick<LiveQuadSim, 'done' | 'events' | 'samples'>;
  imported: ImportedRecording | null;
  // Null until the replayed run is done.
  check: QuadReplayCheck | null;
  onImport(recording: ImportedRecording): void;
  onClose(): void;
}

const message = (e: unknown) => (e instanceof Error ? e.message : String(e));

export function RecordingPanel({ scenario, live, imported, check, onImport, onClose }: RecordingPanelProps) {
  const fileInput = useRef<HTMLInputElement>(null);
  const [problem, setProblem] = useState<string | null>(null);
  // Export writes the live run, which the page does not show while a recording is viewed.
  const viewing = imported !== null && isAxisRecording(imported);

  const exportRun = () => {
    try {
      downloadJson(JSON.stringify(createQuadRecording(scenario, live)), recordingFileName(scenario.name));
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
      onImport(parseRecording(JSON.parse(await file.text())));
      setProblem(null);
    } catch (error) {
      setProblem(`Import failed: ${message(error)}`);
    }
  };

  return (
    <section className="card recording" aria-labelledby="recording-title">
      <header>
        <h2 id="recording-title">Recording</h2>
        <p className="subtitle">
          Save the finished run as JSON, or load one to replay it on this flight core. A single-axis run loads for viewing.
        </p>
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
        (isAxisRecording(imported) ? (
          <p className="verdict">
            Showing the recorded run: a single-axis run (version {imported.version}) from the pivot this page no longer
            simulates, so it cannot be replayed.
          </p>
        ) : (
          <ReplayStatus check={check} />
        ))}
    </div>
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
