import { FLIGHT_FLAG_UNALIGNED } from '@dronelab/flight-wasm';
import { tiltErrorRad, tiltRad, type QuadCriteria, type QuadEventAt, type QuadSample } from '@dronelab/scenarios';
import { useMemo, useState } from 'react';

import { everyNth, formatDeg, formatSigned } from './chart';
import { TimeChartView, useWidth, type Band, type Marker, type TimeSeries } from './TimeChart';
import './pid.css';
import './quad.css';

const DEG = 180 / Math.PI;
const HEIGHT = 200;
const TABLE_EVERY_S = 0.1;

const isAligned = (s: QuadSample) => (s.output.flags & FLIGHT_FLAG_UNALIGNED) === 0;
// Roll and pitch as the core reads them, each on its own heading: the estimate's heading is arbitrary.
const trueTilt = (s: QuadSample) => tiltRad(s.attitude);
// The core has no estimate before it aligns, whatever its output holds.
const estimatedTilt = (s: QuadSample) => (isAligned(s) ? tiltRad(s.output.attitude) : { rollRad: NaN, pitchRad: NaN });

// The target is drawn first and the estimate last, so the estimate shows where it leaves the truth.
const tiltSeries = (axis: 'roll' | 'pitch', name: string): TimeSeries<QuadSample>[] => [
  { key: 'quad-target', label: 'Target', value: (s) => s.target[`${axis}Rad`] * DEG },
  { key: 'quad-true', label: `True ${name}`, value: (s) => trueTilt(s)[`${axis}Rad`] * DEG },
  { key: 'quad-estimate', label: 'Estimate', value: (s) => estimatedTilt(s)[`${axis}Rad`] * DEG },
];

const MOTORS = [
  ['motorFrontLeft', 'front-left', 'Front left'],
  ['motorFrontRight', 'front-right', 'Front right'],
  ['motorRearRight', 'rear-right', 'Rear right'],
  ['motorRearLeft', 'rear-left', 'Rear left'],
] as const;

const degrees = (digits: number) => (v: number) => `${formatSigned(v, digits)}°`;

export const QUAD_PANELS = {
  roll: {
    title: 'Roll',
    caption: 'Roll in degrees: the target, the truth, and what the core estimates from the IMU',
    series: tiltSeries('roll', 'roll'),
    unit: '°',
    describe: (durationS: number) => `True roll, its target and its estimate over ${durationS} s, in degrees`,
    format: degrees(2),
    cell: (v: number) => formatSigned(v, 2),
  },
  pitch: {
    title: 'Pitch',
    caption: 'Pitch in degrees, nose up positive',
    series: tiltSeries('pitch', 'pitch'),
    unit: '°',
    describe: (durationS: number) => `True pitch, its target and its estimate over ${durationS} s, in degrees`,
    format: degrees(2),
    cell: (v: number) => formatSigned(v, 2),
  },
  yaw: {
    title: 'Yaw rate',
    caption: 'Yaw rate about body z in °/s, nose right positive: the target and the truth',
    series: [
      { key: 'quad-target', label: 'Target', value: (s) => s.target.yawRateRadS * DEG },
      { key: 'quad-true', label: 'True yaw rate', value: (s) => s.bodyRateRadS.z * DEG },
    ],
    unit: '°/s',
    describe: (durationS: number) => `True yaw rate and its target over ${durationS} s, in degrees per second`,
    format: (v: number) => `${formatSigned(v, 2)}°/s`,
    cell: (v: number) => formatSigned(v, 2),
  },
  tiltError: {
    title: 'Tilt error',
    caption: 'Tilt error in degrees: the angle between the true tilt and the target, on the true heading',
    series: [{ key: 'quad-error', label: 'Tilt error', value: (s) => tiltErrorRad(s.attitude, s.target) * DEG }],
    unit: '°',
    describe: (durationS: number) => `Tilt error over ${durationS} s, in degrees`,
    format: (v: number) => formatDeg(v, 3),
    cell: (v: number) => v.toFixed(3),
  },
  motors: {
    title: 'Motor',
    caption: 'Motor commands, 0 to 1 of full thrust',
    series: MOTORS.map(([field, key, label]) => ({ key: `motor-${key}`, label, value: (s: QuadSample) => s.output[field] })),
    unit: '',
    describe: (durationS: number) => `Commands of the four motors over ${durationS} s, from 0 to 1`,
    format: (v: number) => v.toFixed(3),
    cell: (v: number) => v.toFixed(3),
  },
} satisfies Record<string, QuadPanel>;
export type QuadPanelName = keyof typeof QUAD_PANELS;

interface QuadPanel {
  title: string;
  caption: string;
  series: readonly TimeSeries<QuadSample>[];
  unit: string;
  describe(durationS: number): string;
  format(value: number): string;
  cell(value: number): string;
}

export interface QuadMarks {
  // Null while still held.
  releaseTick: number | null;
  setpointTicks: number[];
  // Only the kicks that pushed: one while held has nothing to push.
  kickTicks: number[];
}

export function quadMarks(samples: readonly QuadSample[], events: readonly QuadEventAt[]): QuadMarks {
  const release = samples.findIndex((s) => !s.held);
  const releaseTick = release === -1 ? null : release;
  const ticks = (kind: QuadEventAt['event']['kind']) => [...new Set(events.filter((e) => e.event.kind === kind).map((e) => e.tick))];
  return {
    releaseTick,
    setpointTicks: ticks('setpoint'),
    kickTicks: releaseTick === null ? [] : ticks('kick').filter((tick) => tick >= releaseTick),
  };
}

const markers = ({ releaseTick, setpointTicks, kickTicks }: QuadMarks): Marker[] => [
  ...(releaseTick === null ? [] : [{ tick: releaseTick, className: 'release-marker' }]),
  ...setpointTicks.map((tick) => ({ tick, className: 'setpoint-marker' })),
  ...kickTicks.map((tick) => ({ tick, className: 'kick-marker' })),
];

const count = (n: number, one: string, many: string) => `${n} ${n === 1 ? one : many}`;

function marked({ releaseTick, setpointTicks, kickTicks }: QuadMarks, controlDtS: number) {
  const release = releaseTick === null ? 'not released yet' : `released at t = ${(releaseTick * controlDtS).toFixed(3)} s`;
  return `${release}, with ${count(setpointTicks.length, 'setpoint change', 'setpoint changes')} and ${count(kickTicks.length, 'kick', 'kicks')} marked`;
}

export interface QuadChartsProps {
  samples: readonly QuadSample[];
  events: readonly QuadEventAt[];
  durationS: number;
  controlDtS: number;
  criteria: QuadCriteria;
}

// Small multiples rather than one plot: roll and pitch each have their own target, and the yaw rate
// and the motors have units of their own.
export function QuadCharts({ samples, events, ...rest }: QuadChartsProps) {
  const { width, measure } = useWidth();
  // Shared by every plot, so one crosshair reads them all at the same t.
  const [hoverS, setHoverS] = useState<number | null>(null);
  const marks = useMemo(() => quadMarks(samples, events), [samples, events]);
  const view = (panel: QuadPanelName) =>
    width > 0 && <QuadChartView {...rest} samples={samples} marks={marks} panel={panel} width={width} hoverS={hoverS} onHover={setHoverS} />;
  const panels = Object.keys(QUAD_PANELS) as QuadPanelName[];

  return (
    <>
      <ul className="legend pid-legend quad-marks">
        <li>
          <span className="key release" />
          Released
        </li>
        <li>
          <span className="key setpoint-change" />
          Setpoint change
        </li>
        <li>
          <span className="key kick" />
          Kick
        </li>
      </ul>
      {panels.map((panel, i) => (
        <div key={panel}>
          <p className="pid-caption">{QUAD_PANELS[panel].caption}</p>
          {QUAD_PANELS[panel].series.length > 1 && <Legend series={QUAD_PANELS[panel].series} />}
          <div ref={i === 0 ? measure : undefined} className="plot quad-plot">
            {view(panel)}
          </div>
          <QuadTable panel={panel} samples={samples} controlDtS={rest.controlDtS} />
        </div>
      ))}
    </>
  );
}

export interface QuadChartViewProps extends Omit<QuadChartsProps, 'events'> {
  marks: QuadMarks;
  panel: QuadPanelName;
  width: number;
  hoverS: number | null;
  onHover(tS: number | null): void;
}

export function QuadChartView({ panel, marks, criteria, durationS, ...rest }: QuadChartViewProps) {
  const { series, describe, format } = QUAD_PANELS[panel];
  const band = useMemo<Band | undefined>(
    () =>
      panel === 'tiltError'
        ? {
            fromS: criteria.settledFromS,
            min: 0,
            max: criteria.maxTiltErrorRad * DEG,
            label: `pass band < ${formatDeg(criteria.maxTiltErrorRad * DEG, 1)} from ${criteria.settledFromS} s`,
          }
        : undefined,
    [panel, criteria.settledFromS, criteria.maxTiltErrorRad],
  );
  return (
    <TimeChartView
      {...rest}
      durationS={durationS}
      series={series}
      markers={markers(marks)}
      band={band}
      height={HEIGHT}
      label={`${describe(durationS)}, ${marked(marks, rest.controlDtS)}. Arrow keys move the readout.`}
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
    </ul>
  );
}

export function QuadTable({ panel, samples, controlDtS }: { panel: QuadPanelName; samples: readonly QuadSample[]; controlDtS: number }) {
  const { title, series, unit, cell } = QUAD_PANELS[panel];
  return (
    <details>
      <summary>
        {title} table (every {TABLE_EVERY_S} s)
      </summary>
      <table>
        <thead>
          <tr>
            <th>t (s)</th>
            {series.map((line) => (
              <th key={line.key}>{unit ? `${line.label} (${unit})` : line.label}</th>
            ))}
          </tr>
        </thead>
        <tbody>
          {everyNth(samples, Math.round(TABLE_EVERY_S / controlDtS)).map((row) => (
            <tr key={row.tS}>
              <td>{row.tS.toFixed(1)}</td>
              {series.map((line) => {
                const v = line.value(row);
                return <td key={line.key}>{Number.isFinite(v) ? cell(v) : '–'}</td>;
              })}
            </tr>
          ))}
        </tbody>
      </table>
    </details>
  );
}
