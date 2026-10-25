import type { AxisEventAt, AxisSampleBase, LegacyAxisEventAt } from '@dronelab/scenarios';
import { STANDARD_GRAVITY_MS2 } from '@dronelab/sim-sensors';
import { useMemo, useState } from 'react';

import { everyNth, formatSigned } from './chart';
import { TimeChartView, useWidth, type TimeSeries } from './TimeChart';
import './imu.css';

const DEG = 180 / Math.PI;
const HEIGHT = 180;
const TABLE_EVERY_S = 0.1;

// The true rate is drawn after the gyro, so it stays visible on top of the noise.
const GYRO: readonly TimeSeries[] = [
  { key: 'gyro', label: 'Gyro x', value: (s) => s.imu.gyroRadS.x * DEG },
  { key: 'rate', label: 'True rate', value: (s) => s.rollRateRadS * DEG },
];
const ACCEL: readonly TimeSeries[] = [
  { key: 'accel-y', label: 'Accel y', value: (s) => s.imu.accelMS2.y / STANDARD_GRAVITY_MS2 },
  { key: 'accel-z', label: 'Accel z', value: (s) => s.imu.accelMS2.z / STANDARD_GRAVITY_MS2 },
];

const PANELS = {
  gyro: {
    series: GYRO,
    describe: (durationS: number) => `Gyro x and the true roll rate over ${durationS} s, in degrees per second`,
    format: (v: number) => `${formatSigned(v, 2)}°/s`,
  },
  accel: {
    series: ACCEL,
    describe: (durationS: number) => `Accelerometer y and z over ${durationS} s, in g`,
    format: (v: number) => `${formatSigned(v, 3)} g`,
  },
};
type Panel = keyof typeof PANELS;

export interface ImuChartProps {
  samples: readonly AxisSampleBase[];
  events: readonly (AxisEventAt | LegacyAxisEventAt)[];
  durationS: number;
  controlDtS: number;
}

// Small multiples rather than one plot: rate and specific force have different units.
export function ImuChart(props: ImuChartProps) {
  const { width, measure } = useWidth();
  // Shared by both plots, so one crosshair reads gyro and accelerometer at the same t.
  const [hoverS, setHoverS] = useState<number | null>(null);
  const view = (panel: Panel) =>
    width > 0 && <ImuChartView {...props} panel={panel} width={width} hoverS={hoverS} onHover={setHoverS} />;

  return (
    <>
      <p className="pid-caption">Roll rate in °/s: what the gyro reads on its x axis, and the truth the controller no longer sees</p>
      <Legend series={GYRO} />
      <div ref={measure} className="plot imu-plot">
        {view('gyro')}
      </div>
      <p className="pid-caption">Accelerometer in g, body FRD: −1 on z when level, y tilting with the roll</p>
      <Legend series={ACCEL} />
      <div className="plot imu-plot">{view('accel')}</div>
    </>
  );
}

export interface ImuChartViewProps extends ImuChartProps {
  panel: Panel;
  width: number;
  hoverS: number | null;
  onHover(tS: number | null): void;
}

export function ImuChartView({ panel, events, durationS, ...rest }: ImuChartViewProps) {
  const imuTicks = useMemo(
    () => [...new Set(events.filter((e) => e.event.kind === 'imu').map((e) => e.tick))],
    [events],
  );
  const { series, describe, format } = PANELS[panel];
  return (
    <TimeChartView
      {...rest}
      durationS={durationS}
      series={series}
      markers={imuTicks.map((tick) => ({ tick, className: 'imu-change-marker' }))}
      height={HEIGHT}
      label={`${describe(durationS)}, with ${imuTicks.length} IMU ${imuTicks.length === 1 ? 'change' : 'changes'} marked. Arrow keys move the readout.`}
      format={format}
    />
  );
}

function Legend({ series }: { series: readonly TimeSeries[] }) {
  return (
    <ul className="legend pid-legend">
      {series.map((line) => (
        <li key={line.key}>
          <span className={`key series-${line.key}`} />
          {line.label}
        </li>
      ))}
      <li>
        <span className="key imu-change" />
        IMU change
      </li>
    </ul>
  );
}

export function ImuTable({ samples, controlDtS }: { samples: readonly AxisSampleBase[]; controlDtS: number }) {
  return (
    <details>
      <summary>IMU table (every {TABLE_EVERY_S} s)</summary>
      <table>
        <thead>
          <tr>
            <th>t (s)</th>
            {GYRO.map((line) => (
              <th key={line.key}>{line.label} (°/s)</th>
            ))}
            {ACCEL.map((line) => (
              <th key={line.key}>{line.label} (g)</th>
            ))}
          </tr>
        </thead>
        <tbody>
          {everyNth(samples, Math.round(TABLE_EVERY_S / controlDtS)).map((row) => (
            <tr key={row.tS}>
              <td>{row.tS.toFixed(1)}</td>
              {GYRO.map((line) => (
                <td key={line.key}>{formatSigned(line.value(row), 2)}</td>
              ))}
              {ACCEL.map((line) => (
                <td key={line.key}>{formatSigned(line.value(row), 3)}</td>
              ))}
            </tr>
          ))}
        </tbody>
      </table>
    </details>
  );
}
