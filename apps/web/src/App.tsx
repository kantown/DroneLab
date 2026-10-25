import { createFlightCore, type FlightCore } from '@dronelab/flight-wasm';
import wasmUrl from '@dronelab/flight-wasm/wasm/flight_core.wasm?url';
import { evaluateAxisRun, rollRecovery, type AxisRecording, type AxisScenario } from '@dronelab/scenarios';
import { useEffect, useMemo, useState } from 'react';

import { everyNth, formatDeg } from './chart';
import { DisturbControl } from './DisturbControl';
import { ImuChart, ImuTable } from './ImuChart';
import { ImuPanel, keepTunedImu } from './ImuPanel';
import { PidChart, PidTable } from './PidChart';
import { RecordingPanel } from './RecordingPanel';
import { RollChart } from './RollChart';
import { RunProgress, Timeline } from './Timeline';
import { keepTunedGains, TuningPanel } from './TuningPanel';
import { useAxisSim } from './useAxisSim';
import { useReplay } from './useReplay';
import { useTimeline } from './useTimeline';

const DEG = 180 / Math.PI;
const TABLE_EVERY_S = 0.1;

async function loadFlightCore(): Promise<FlightCore> {
  const response = await fetch(wasmUrl);
  if (!response.ok) throw new Error(`flight_core.wasm: HTTP ${response.status}`);
  return createFlightCore(await response.arrayBuffer());
}

export function App({ scenario: initialScenario = rollRecovery }: { scenario?: AxisScenario }) {
  const [core, setCore] = useState<FlightCore | null>(null);
  const [loadError, setLoadError] = useState<string | null>(null);
  const [replay, setReplay] = useState<AxisRecording | null>(null);
  const scenario = replay?.scenario ?? initialScenario;

  useEffect(() => {
    loadFlightCore().then(setCore, (e: unknown) => setLoadError(String(e)));
  }, []);

  const { live, error: simError } = useAxisSim(scenario, core);
  const replayCheck = useReplay(live, replay);
  const error = loadError ?? simError;
  const s = scenario;
  // During a replay Reset plays the recording again; otherwise it keeps any retune and IMU change.
  const timeline = useTimeline(
    live,
    s.controlDtS,
    (from) => replay?.events ?? [...keepTunedGains(from, s.flight), ...keepTunedImu(from, s.imu.params)],
  );

  const verdict = useMemo(() => (live?.done ? evaluateAxisRun(live.samples, s.criteria) : null), [live, s.criteria]);
  const tableEvery = Math.round(TABLE_EVERY_S / s.controlDtS);

  return (
    <main>
      <h1>DroneLab</h1>
      <section className="card">
        <header>
          <h2>{s.name.charAt(0).toUpperCase() + s.name.slice(1)}</h2>
          <p className="subtitle">
            {formatDeg(s.initial.rollRad * DEG)} → {formatDeg(s.targetRollRad * DEG)}, pass when |roll − target| &lt;{' '}
            {formatDeg(s.criteria.maxSettledErrorRad * DEG)} for t ∈ [{s.criteria.settledFromS}, {s.durationS}] s
          </p>
        </header>

        {error && <p className="verdict">{error}</p>}
        {!live && !error && <p className="subtitle">Loading flight core…</p>}

        {live && (
          <>
            {verdict ? (
              <p className="verdict">
                <span className={verdict.passed ? 'icon good' : 'icon critical'} aria-hidden="true">
                  {verdict.passed ? '✓' : '✗'}
                </span>
                {verdict.passed ? 'Pass' : `Fail: ${verdict.failures.join('; ')}`}
              </p>
            ) : (
              <RunProgress playing={timeline.playing} tick={live.tick} controlDtS={s.controlDtS} durationS={s.durationS} />
            )}
            <Timeline controls={timeline} tick={live.tick} done={live.done} controlDtS={s.controlDtS} durationS={s.durationS} />
            <DisturbControl live={live} />
            <ul className="legend">
              <li>
                <span className="key series-roll" />
                Roll
              </li>
              <li>
                <span className="key series-target" />
                Target
              </li>
            </ul>
            <RollChart samples={live.samples} scenario={s} />
            <PidChart samples={live.samples} events={live.events} durationS={s.durationS} controlDtS={s.controlDtS} />
            <TuningPanel live={live} defaults={s.flight} replaying={replay !== null} />
            <PidTable samples={live.samples} controlDtS={s.controlDtS} />
            <ImuChart samples={live.samples} events={live.events} durationS={s.durationS} controlDtS={s.controlDtS} />
            <ImuPanel live={live} defaults={s.imu.params} replaying={replay !== null} />
            <ImuTable samples={live.samples} controlDtS={s.controlDtS} />
            <details>
              <summary>Table (every {TABLE_EVERY_S} s)</summary>
              <table>
                <thead>
                  <tr>
                    <th>t (s)</th>
                    <th>Roll</th>
                    <th>Target</th>
                    <th>Motor L</th>
                    <th>Motor R</th>
                  </tr>
                </thead>
                <tbody>
                  {everyNth(live.samples, tableEvery).map((row) => (
                    <tr key={row.tS}>
                      <td>{row.tS.toFixed(1)}</td>
                      <td>{formatDeg(row.rollRad * DEG, 2)}</td>
                      <td>{formatDeg(row.targetRollRad * DEG, 2)}</td>
                      <td>{row.output.motorLeft.toFixed(3)}</td>
                      <td>{row.output.motorRight.toFixed(3)}</td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </details>
          </>
        )}
      </section>
      {live && (
        <RecordingPanel
          scenario={scenario}
          live={live}
          replay={replay}
          check={replayCheck}
          onImport={(recording) => {
            setReplay(recording);
            timeline.play();
          }}
          onCloseReplay={() => setReplay(null)}
        />
      )}
    </main>
  );
}
