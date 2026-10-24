import { createFlightCore, type FlightCore } from '@dronelab/flight-wasm';
import wasmUrl from '@dronelab/flight-wasm/wasm/flight_core.wasm?url';
import { evaluateAxisRun, rollRecovery, type AxisScenario } from '@dronelab/scenarios';
import { useEffect, useMemo, useState } from 'react';

import { everyNth, formatDeg } from './chart';
import { RollChart } from './RollChart';
import { useAxisSim } from './useAxisSim';

const DEG = 180 / Math.PI;
const TABLE_EVERY_S = 0.1;

async function loadFlightCore(): Promise<FlightCore> {
  const response = await fetch(wasmUrl);
  if (!response.ok) throw new Error(`flight_core.wasm: HTTP ${response.status}`);
  return createFlightCore(await response.arrayBuffer());
}

export function App({ scenario = rollRecovery }: { scenario?: AxisScenario }) {
  const [core, setCore] = useState<FlightCore | null>(null);
  const [loadError, setLoadError] = useState<string | null>(null);

  useEffect(() => {
    loadFlightCore().then(setCore, (e: unknown) => setLoadError(String(e)));
  }, []);

  const { live, error: simError } = useAxisSim(scenario, core);
  const error = loadError ?? simError;
  useEffect(() => {
    if (live && !live.done) live.step(Number.POSITIVE_INFINITY);
  }, [live]);

  const s = scenario;
  const run = useMemo(
    () => (live?.done ? { samples: live.samples, verdict: evaluateAxisRun(live.samples, s.criteria) } : null),
    [live, s.criteria],
  );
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
        {!run && !error && <p className="subtitle">Running scenario…</p>}

        {run && (
          <>
            <p className="verdict">
              <span className={run.verdict.passed ? 'icon good' : 'icon critical'} aria-hidden="true">
                {run.verdict.passed ? '✓' : '✗'}
              </span>
              {run.verdict.passed ? 'Pass' : `Fail: ${run.verdict.failures.join('; ')}`}
            </p>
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
            <RollChart
              samples={run.samples}
              settledFromS={s.criteria.settledFromS}
              maxSettledErrorRad={s.criteria.maxSettledErrorRad}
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
                  {everyNth(run.samples, tableEvery).map((row) => (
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
    </main>
  );
}
