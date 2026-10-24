import {
  createAxisRecording,
  parseAxisRecording,
  type AxisRecording,
  type AxisReplayCheck,
  type AxisScenario,
} from '@dronelab/scenarios';
import { useRef, useState, type ChangeEvent } from 'react';

import { downloadJson, recordingFileName } from './recordingFile';
import type { LiveAxisSim } from './useAxisSim';
import './run-tools.css';

interface RecordingPanelProps {
  scenario: AxisScenario;
  live: Pick<LiveAxisSim, 'done' | 'events' | 'samples'>;
  replay: AxisRecording | null;
  // Null until the replayed run is done.
  check: AxisReplayCheck | null;
  onImport(recording: AxisRecording): void;
  onCloseReplay(): void;
}

const message = (e: unknown) => (e instanceof Error ? e.message : String(e));

export function RecordingPanel({ scenario, live, replay, check, onImport, onCloseReplay }: RecordingPanelProps) {
  const fileInput = useRef<HTMLInputElement>(null);
  const [problem, setProblem] = useState<string | null>(null);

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
        <button type="button" onClick={exportRun} disabled={!live.done}>
          Export run
        </button>
        <button type="button" onClick={() => fileInput.current?.click()}>
          Import recording…
        </button>
        <input ref={fileInput} type="file" accept=".json,application/json" hidden onChange={importFile} aria-label="Recording file" />
        {replay && (
          <button type="button" onClick={onCloseReplay}>
            Close replay
          </button>
        )}
      </div>
      {!live.done && <p className="tool-hint">Export is available once the run has finished.</p>}
      {problem && (
        <p className="verdict" role="alert">
          <span className="icon critical" aria-hidden="true">
            ✗
          </span>
          {problem}
        </p>
      )}
      {replay && <ReplayStatus check={check} />}
    </section>
  );
}

// One live region from the import on: a region inserted already holding its text is not reliably
// announced, so the verdict replaces the placeholder inside it.
export function ReplayStatus({ check }: { check: AxisReplayCheck | null }) {
  return (
    <p className={check ? 'verdict' : 'tool-hint'} role="status">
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
