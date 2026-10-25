import type { PidOutput } from '@dronelab/flight-wasm';
import type { AxisEventAt, AxisSampleBase, LegacyAxisEventAt } from '@dronelab/scenarios';
import { useMemo, useState } from 'react';

import { everyNth, formatSigned } from './chart';
import { TimeChartView, useWidth, type TimeSeries } from './TimeChart';
import './pid.css';

const HEIGHT = 200;
const TABLE_EVERY_S = 0.1;

const TERMS: readonly { key: keyof Omit<PidOutput, 'out'>; label: string }[] = [
  { key: 'p', label: 'P' },
  { key: 'i', label: 'I' },
  { key: 'd', label: 'D' },
];
const SERIES: readonly TimeSeries[] = TERMS.map((t) => ({ ...t, value: (s: AxisSampleBase) => s.output.rollPid[t.key] }));

export interface PidChartProps {
  samples: readonly AxisSampleBase[];
  events: readonly (AxisEventAt | LegacyAxisEventAt)[];
  durationS: number;
  controlDtS: number;
}

export function PidChart(props: PidChartProps) {
  const { width, measure } = useWidth();
  const [hoverS, setHoverS] = useState<number | null>(null);

  return (
    <>
      <p className="pid-caption">
        Roll PID terms in controller output units: the throttle fraction added to the left motor and taken from the
        right
      </p>
      <ul className="legend pid-legend">
        {TERMS.map((t) => (
          <li key={t.key}>
            <span className={`key series-${t.key}`} />
            {t.label}
          </li>
        ))}
        <li>
          <span className="key gain-change" />
          Gain change
        </li>
      </ul>
      <div ref={measure} className="plot pid-plot">
        {width > 0 && <PidChartView {...props} width={width} hoverS={hoverS} onHover={setHoverS} />}
      </div>
    </>
  );
}

export interface PidChartViewProps extends PidChartProps {
  width: number;
  hoverS: number | null;
  onHover(tS: number | null): void;
}

export function PidChartView({ events, durationS, ...rest }: PidChartViewProps) {
  const gainTicks = useMemo(
    () => [...new Set(events.filter((e) => e.event.kind === 'params').map((e) => e.tick))],
    [events],
  );
  return (
    <TimeChartView
      {...rest}
      durationS={durationS}
      series={SERIES}
      markers={gainTicks.map((tick) => ({ tick, className: 'gain-change-marker' }))}
      height={HEIGHT}
      label={`P, I and D terms of the roll controller over ${durationS} s, in controller output units, with ${gainTicks.length} gain ${gainTicks.length === 1 ? 'change' : 'changes'} marked. Arrow keys move the readout.`}
      format={(v) => formatSigned(v, 3)}
    />
  );
}

export function PidTable({ samples, controlDtS }: { samples: readonly AxisSampleBase[]; controlDtS: number }) {
  return (
    <details>
      <summary>P, I, D table (every {TABLE_EVERY_S} s)</summary>
      <table>
        <thead>
          <tr>
            <th>t (s)</th>
            {TERMS.map((t) => (
              <th key={t.key}>{t.label}</th>
            ))}
          </tr>
        </thead>
        <tbody>
          {everyNth(samples, Math.round(TABLE_EVERY_S / controlDtS)).map((row) => (
            <tr key={row.tS}>
              <td>{row.tS.toFixed(1)}</td>
              {TERMS.map((t) => (
                <td key={t.key}>{formatSigned(row.output.rollPid[t.key], 3)}</td>
              ))}
            </tr>
          ))}
        </tbody>
      </table>
    </details>
  );
}
