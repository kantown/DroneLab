import { FLIGHT_FLAG_UNALIGNED } from '@dronelab/flight-wasm';
import { attitudeRollRad, wrapRad, type AxisEventAt, type AxisSample } from '@dronelab/scenarios';
import type { ImuParams } from '@dronelab/sim-sensors';
import { useMemo, useState } from 'react';

import { everyNth, formatSigned } from './chart';
import { TimeChartView, useWidth, type TimeSeries } from './TimeChart';
import './attitude.css';

const DEG = 180 / Math.PI;
const HEIGHT = 180;
const TABLE_EVERY_S = 0.1;

const isAligned = (s: AxisSample) => (s.output.flags & FLIGHT_FLAG_UNALIGNED) === 0;
// The core has no estimate before it aligns, whatever its output holds.
const estimateRad = (s: AxisSample) => (isAligned(s) ? attitudeRollRad(s.output.attitude) : NaN);
// At rest the accelerometer reads y = -g sin(roll), z = -g cos(roll) in body FRD.
const accelTiltRad = (s: AxisSample) => Math.atan2(-s.imu.accelMS2.y, -s.imu.accelMS2.z);
// Both angles come within pi of zero; drawn on the true roll's turn, a roll past 180° does not tear
// them a full turn away from it.
const onRollTurn = (s: AxisSample, rad: number) => (s.rollRad + wrapRad(rad - s.rollRad)) * DEG;

// The accelerometer tilt is drawn first, so its noise stays under the roll and the estimate.
const ATTITUDE: readonly TimeSeries<AxisSample>[] = [
  { key: 'tilt', label: 'Accel tilt', value: (s) => onRollTurn(s, accelTiltRad(s)) },
  { key: 'roll', label: 'True roll', value: (s) => s.rollRad * DEG },
  { key: 'estimate', label: 'Estimate', value: (s) => onRollTurn(s, estimateRad(s)) },
];
const ERROR: readonly TimeSeries<AxisSample>[] = [
  { key: 'estimate-error', label: 'Estimate − true', value: (s) => wrapRad(estimateRad(s) - s.rollRad) * DEG },
];

const BIAS = [
  { key: 'bias-true', label: 'True gyro bias x' },
  { key: 'bias-estimate', label: 'Bias estimate' },
] as const;

// The true gyro x bias is not in the samples: it is the run's IMU, the initial one and then each IMU
// change from the tick it was applied at.
function biasSeries(initialImu: ImuParams, events: readonly AxisEventAt[], controlDtS: number): TimeSeries<AxisSample>[] {
  const changes = events.flatMap((e) => (e.event.kind === 'imu' ? [{ tick: e.tick, biasRadS: e.event.params.gyroBiasRadS.x }] : []));
  const trueBiasRadS = (s: AxisSample) => {
    const tick = Math.round(s.tS / controlDtS);
    for (let i = changes.length - 1; i >= 0; i--) {
      const change = changes[i];
      if (change && change.tick <= tick) return change.biasRadS;
    }
    return initialImu.gyroBiasRadS.x;
  };
  return [
    { ...BIAS[0], value: (s) => trueBiasRadS(s) * DEG },
    { ...BIAS[1], value: (s) => (isAligned(s) ? s.output.gyroBiasRadS.x * DEG : NaN) },
  ];
}

const PANELS = {
  attitude: {
    describe: (durationS: number) => `True roll, its estimate and the accelerometer tilt over ${durationS} s, in degrees`,
    format: (v: number) => `${formatSigned(v, 2)}°`,
  },
  error: {
    describe: (durationS: number) => `Estimate error over ${durationS} s, in degrees`,
    format: (v: number) => `${formatSigned(v, 3)}°`,
  },
  bias: {
    describe: (durationS: number) => `Gyro x bias estimate and the true bias over ${durationS} s, in degrees per second`,
    format: (v: number) => `${formatSigned(v, 3)}°/s`,
  },
};
type Panel = keyof typeof PANELS;

const alignedAt = (samples: readonly AxisSample[]) => samples.find(isAligned)?.tS ?? null;

export interface AttitudeChartProps {
  // null for a run recorded before the core had an estimator.
  samples: readonly AxisSample[] | null;
  events: readonly AxisEventAt[];
  // The IMU the run started with, before any IMU change.
  initialImu: ImuParams;
  durationS: number;
  controlDtS: number;
}

// Small multiples rather than one plot: the error is a fraction of a degree under a roll of tens, and
// the bias is a rate.
export function AttitudeChart({ samples, ...rest }: AttitudeChartProps) {
  const { width, measure } = useWidth();
  // Shared by every plot, so one crosshair reads the roll, the error and the bias at the same t.
  const [hoverS, setHoverS] = useState<number | null>(null);
  const alignedS = useMemo(() => samples && alignedAt(samples), [samples]);

  if (!samples) {
    return <p className="pid-caption">This run was recorded before the core estimated its attitude, so it has no estimate to show.</p>;
  }
  const view = (panel: Panel) =>
    width > 0 && <AttitudeChartView {...rest} samples={samples} panel={panel} width={width} hoverS={hoverS} onHover={setHoverS} />;

  return (
    <>
      <p className="pid-caption">
        Roll in degrees: the truth, what the core estimates from the IMU, and the tilt the accelerometer alone reads.{' '}
        {alignedS === null ? 'The core has not aligned yet.' : `The core aligned at t = ${alignedS.toFixed(3)} s.`}
      </p>
      <Legend series={ATTITUDE} />
      <div ref={measure} className="plot attitude-plot">
        {view('attitude')}
      </div>
      <p className="pid-caption">Estimate − true roll in degrees</p>
      <div className="plot attitude-plot">{view('error')}</div>
      <p className="pid-caption">Gyro x bias in °/s: what the core has learned, and the bias the IMU adds</p>
      <Legend series={BIAS} />
      <div className="plot attitude-plot">{view('bias')}</div>
    </>
  );
}

export interface AttitudeChartViewProps extends Omit<AttitudeChartProps, 'samples'> {
  samples: readonly AxisSample[];
  panel: Panel;
  width: number;
  hoverS: number | null;
  onHover(tS: number | null): void;
}

export function AttitudeChartView({ panel, events, initialImu, durationS, ...rest }: AttitudeChartViewProps) {
  const { samples, controlDtS } = rest;
  const alignedS = useMemo(() => alignedAt(samples), [samples]);
  const bias = useMemo(() => biasSeries(initialImu, events, controlDtS), [initialImu, events, controlDtS]);
  const series = panel === 'attitude' ? ATTITUDE : panel === 'error' ? ERROR : bias;
  const { describe, format } = PANELS[panel];
  const marked = alignedS === null ? 'not aligned yet' : `with the alignment at t = ${alignedS.toFixed(3)} s marked`;
  return (
    <TimeChartView
      {...rest}
      durationS={durationS}
      series={series}
      markerTicks={alignedS === null ? [] : [Math.round(alignedS / controlDtS)]}
      markerClass="aligned-marker"
      height={HEIGHT}
      label={`${describe(durationS)}, ${marked}. Arrow keys move the readout.`}
      format={format}
    />
  );
}

function Legend({ series }: { series: readonly Pick<TimeSeries, 'key' | 'label'>[] }) {
  return (
    <ul className="legend pid-legend">
      {series.map((line) => (
        <li key={line.key}>
          <span className={`key series-${line.key}`} />
          {line.label}
        </li>
      ))}
      <li>
        <span className="key aligned" />
        Aligned
      </li>
    </ul>
  );
}

const cell = (value: number, digits: number) => (Number.isFinite(value) ? formatSigned(value, digits) : '–');

export function AttitudeTable({ samples, events, initialImu, controlDtS }: Omit<AttitudeChartProps, 'durationS'>) {
  if (!samples) return null;
  const columns = [
    ...ATTITUDE.map((series) => ({ series, unit: '°', digits: 2 })),
    ...ERROR.map((series) => ({ series, unit: '°', digits: 3 })),
    ...biasSeries(initialImu, events, controlDtS).map((series) => ({ series, unit: '°/s', digits: 3 })),
  ];
  return (
    <details>
      <summary>Attitude table (every {TABLE_EVERY_S} s)</summary>
      <table>
        <thead>
          <tr>
            <th>t (s)</th>
            {columns.map(({ series, unit }) => (
              <th key={series.key}>
                {series.label} ({unit})
              </th>
            ))}
          </tr>
        </thead>
        <tbody>
          {everyNth(samples, Math.round(TABLE_EVERY_S / controlDtS)).map((row) => (
            <tr key={row.tS}>
              <td>{row.tS.toFixed(1)}</td>
              {columns.map(({ series, digits }) => (
                <td key={series.key}>{cell(series.value(row), digits)}</td>
              ))}
            </tr>
          ))}
        </tbody>
      </table>
    </details>
  );
}
