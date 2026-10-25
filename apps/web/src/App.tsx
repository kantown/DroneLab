import { createAxisFlightCore, type AxisFlightCore } from '@dronelab/flight-wasm';
import wasmUrl from '@dronelab/flight-wasm/wasm/flight_core.wasm?url';
import {
  evaluateAxisRun,
  isReplayable,
  rollRecovery,
  type AxisRecording,
  type AxisScenario,
  type LegacyAxisRecording,
} from '@dronelab/scenarios';
import { useEffect, useMemo, useState } from 'react';

import { AttitudeChart, AttitudeTable } from './AttitudeChart';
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

async function loadAxisFlightCore(): Promise<AxisFlightCore> {
  const response = await fetch(wasmUrl);
  if (!response.ok) throw new Error(`flight_core.wasm: HTTP ${response.status}`);
  return createAxisFlightCore(await response.arrayBuffer());
}

export function App({ scenario: initialScenario = rollRecovery }: { scenario?: AxisScenario }) {
  const [core, setCore] = useState<AxisFlightCore | null>(null);
  const [loadError, setLoadError] = useState<string | null>(null);
  const [replay, setReplay] = useState<AxisRecording | null>(null);
  // A file this core cannot replay is only viewed, over the live run or a replay: the page shows its
  // recorded run, and the one underneath waits paused until the file is closed, its tools hidden but
  // keeping what was typed in them.
  const [viewed, setViewed] = useState<LegacyAxisRecording | null>(null);
  const scenario = replay?.scenario ?? initialScenario;

  useEffect(() => {
    loadAxisFlightCore().then(setCore, (e: unknown) => setLoadError(String(e)));
  }, []);

  const { live, error: simError } = useAxisSim(scenario, core);
  const replayCheck = useReplay(live, replay);
  const error = loadError ?? simError;
  // During a replay Reset plays the recording again; otherwise it keeps any retune and IMU change.
  const timeline = useTimeline(
    viewed ? null : live,
    scenario.controlDtS,
    (from) => replay?.events ?? [...keepTunedGains(from, scenario.flight), ...keepTunedImu(from, scenario.imu.params)],
  );

  const s = viewed?.scenario ?? scenario;
  const samples = viewed?.samples ?? live?.samples ?? [];
  const events = viewed?.events ?? live?.events ?? [];
  const finished = viewed ?? (live?.done ? live : null);
  const verdict = useMemo(() => finished && evaluateAxisRun(finished.samples, s.criteria), [finished, s.criteria]);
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
            <Timeline
              controls={timeline}
              tick={viewed?.samples.length ?? live.tick}
              done={live.done}
              controlDtS={s.controlDtS}
              durationS={s.durationS}
              disabled={viewed !== null}
            />
            <div hidden={viewed !== null}>
              <DisturbControl live={live} />
            </div>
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
            <RollChart samples={samples} scenario={s} />
            <PidChart samples={samples} events={events} durationS={s.durationS} controlDtS={s.controlDtS} />
            <div hidden={viewed !== null}>
              <TuningPanel live={live} defaults={scenario.flight} replaying={replay !== null} />
            </div>
            <PidTable samples={samples} controlDtS={s.controlDtS} />
            <ImuChart samples={samples} events={events} durationS={s.durationS} controlDtS={s.controlDtS} />
            <div hidden={viewed !== null}>
              <ImuPanel live={live} defaults={scenario.imu.params} replaying={replay !== null} />
            </div>
            <ImuTable samples={samples} controlDtS={s.controlDtS} />
            <AttitudeChart
              samples={viewed ? null : live.samples}
              events={live.events}
              initialImu={scenario.imu.params}
              durationS={s.durationS}
              controlDtS={s.controlDtS}
            />
            <AttitudeTable
              samples={viewed ? null : live.samples}
              events={live.events}
              initialImu={scenario.imu.params}
              controlDtS={s.controlDtS}
            />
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
                  {everyNth(samples, tableEvery).map((row) => (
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
          imported={viewed ?? replay}
          check={replayCheck}
          onImport={(recording) => {
            if (isReplayable(recording)) {
              setViewed(null);
              setReplay(recording);
              timeline.play();
            } else {
              setViewed(recording);
            }
          }}
          onClose={() => (viewed ? setViewed(null) : setReplay(null))}
        />
      )}
    </main>
  );
}
