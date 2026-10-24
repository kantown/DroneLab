import { createFlightCore } from '@dronelab/flight-wasm';
import wasmUrl from '@dronelab/flight-wasm/wasm/flight_core.wasm?url';
import {
  evaluateAxisRun,
  rollRecovery,
  runAxisScenario,
  type AxisSample,
  type AxisScenario,
  type AxisVerdict,
} from '@dronelab/scenarios';
import { useEffect, useState } from 'react';

import { everyNth, formatDeg } from './chart';
import { RollChart } from './RollChart';

const DEG = 180 / Math.PI;
const TABLE_EVERY_S = 0.1;

interface Run {
  samples: AxisSample[];
  verdict: AxisVerdict;
}

async function runScenario(scenario: AxisScenario): Promise<Run> {
  const response = await fetch(wasmUrl);
  if (!response.ok) throw new Error(`flight_core.wasm: HTTP ${response.status}`);
  const samples = runAxisScenario(scenario, await createFlightCore(await response.arrayBuffer()));
  return { samples, verdict: evaluateAxisRun(samples, scenario.criteria) };
}

export function App({ scenario = rollRecovery }: { scenario?: AxisScenario }) {
  const [run, setRun] = useState<Run | null>(null);
  const [error, setError] = useState<string | null>(null);

  useEffect(() => {
    runScenario(scenario).then(setRun, (e: unknown) => setError(String(e)));
  }, [scenario]);

  const s = scenario;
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
