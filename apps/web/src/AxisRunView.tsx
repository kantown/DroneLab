import { AXIS_RECORDING_VERSION, type ImportedAxisRecording } from '@dronelab/scenarios';

import { AttitudeChart, AttitudeTable } from './AttitudeChart';
import { everyNth, formatDeg } from './chart';
import { ImuChart, ImuTable } from './ImuChart';
import { PidChart, PidTable } from './PidChart';
import { RollChart } from './RollChart';

const DEG = 180 / Math.PI;
const TABLE_EVERY_S = 0.1;

export function AxisRunSubtitle({ recording }: { recording: ImportedAxisRecording }) {
  const { initial, targetRollRad, criteria, durationS } = recording.scenario;
  return (
    <p className="subtitle">
      {formatDeg(initial.rollRad * DEG)} → {formatDeg(targetRollRad * DEG)}, pass when |roll − target| &lt;{' '}
      {formatDeg(criteria.maxSettledErrorRad * DEG)} for t ∈ [{criteria.settledFromS}, {durationS}] s
    </p>
  );
}

// A single-axis run as it was recorded, in the charts it was recorded for. Only version 3 has an
// estimator to show.
export function AxisRunCharts({ recording }: { recording: ImportedAxisRecording }) {
  const { scenario, samples, events } = recording;
  const estimated = recording.version === AXIS_RECORDING_VERSION ? recording : null;
  const { durationS, controlDtS } = scenario;

  return (
    <>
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
      <RollChart samples={samples} scenario={scenario} />
      <PidChart samples={samples} events={events} durationS={durationS} controlDtS={controlDtS} />
      <PidTable samples={samples} controlDtS={controlDtS} />
      <ImuChart samples={samples} events={events} durationS={durationS} controlDtS={controlDtS} />
      <ImuTable samples={samples} controlDtS={controlDtS} />
      <AttitudeChart
        samples={estimated?.samples ?? null}
        events={estimated?.events ?? []}
        initialImu={scenario.imu.params}
        durationS={durationS}
        controlDtS={controlDtS}
      />
      <AttitudeTable samples={estimated?.samples ?? null} events={estimated?.events ?? []} initialImu={scenario.imu.params} controlDtS={controlDtS} />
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
            {everyNth(samples, Math.round(TABLE_EVERY_S / controlDtS)).map((row) => (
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
  );
}
