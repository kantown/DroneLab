import { FLIGHT_FLAG_UNALIGNED, type PidOutput } from '@dronelab/flight-wasm';
import type { Vec3 } from '@dronelab/physics';
import { tiltErrorRad, tiltRad, type QuadCriteria, type QuadEventAt, type QuadSample } from '@dronelab/scenarios';
import type { ImuParams } from '@dronelab/sim-sensors';
import { memo, useMemo, type ReactNode } from 'react';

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
const estimatedBias = (s: QuadSample, axis: 'x' | 'y' | 'z') => (isAligned(s) ? s.output.gyroBiasRadS[axis] : NaN);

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

const AXES = [
  ['x', 'x (forward)'],
  ['y', 'y (right)'],
  ['z', 'z (down)'],
] as const;

const vectorSeries = (vector: (s: QuadSample) => Vec3, scale: number): TimeSeries<QuadSample>[] =>
  AXES.map(([axis, label]) => ({ key: `quad-${axis}`, label, value: (s) => vector(s)[axis] * scale }));

const LOOPS = { roll: ['x', 'rollRatePid'], pitch: ['y', 'pitchRatePid'], yaw: ['z', 'yawRatePid'] } as const;

// What the loop closes on: the gyro less the core's own bias estimate, as the core computes it.
const loopSeries = (loop: keyof typeof LOOPS): TimeSeries<QuadSample>[] => {
  const axis = LOOPS[loop][0];
  return [
    { key: 'quad-target', label: 'Setpoint', value: (s) => s.output.rateSetpointRadS[axis] * DEG },
    { key: 'quad-measured', label: 'Measured', value: (s) => (s.imu.gyroRadS[axis] - s.output.gyroBiasRadS[axis]) * DEG },
  ];
};

const TERMS: readonly (keyof Omit<PidOutput, 'out'>)[] = ['p', 'i', 'd'];
const pidSeries = (loop: keyof typeof LOOPS): TimeSeries<QuadSample>[] =>
  TERMS.map((term) => ({ key: term, label: term.toUpperCase(), value: (s) => s.output[LOOPS[loop][1]][term] }));

const degrees = (digits: number) => (v: number) => `${formatSigned(v, digits)}°`;
const degreesPerS = (v: number) => `${formatSigned(v, 2)}°/s`;
const signed = (digits: number) => (v: number) => formatSigned(v, digits);

// What a sample alone does not hold: the true gyro bias comes from the IMU params in force at its tick.
export interface PanelContext {
  trueGyroBiasRadS(tS: number): Vec3;
}

export function panelContext(imu: ImuParams, events: readonly QuadEventAt[], controlDtS: number): PanelContext {
  const changes = events.flatMap((e) => (e.event.kind === 'imu' ? [{ tick: e.tick, bias: e.event.params.gyroBiasRadS }] : []));
  return {
    trueGyroBiasRadS(tS) {
      const tick = Math.round(tS / controlDtS);
      let bias = imu.gyroBiasRadS;
      for (const change of changes) if (change.tick <= tick) bias = change.bias;
      return bias;
    },
  };
}

const constant = (series: readonly TimeSeries<QuadSample>[]) => () => series;

// Estimate and truth share an axis's colour, the truth dashed.
const biasSeries = ({ trueGyroBiasRadS }: PanelContext): TimeSeries<QuadSample>[] =>
  AXES.flatMap(([axis]) => [
    { key: `quad-${axis}`, label: `Estimate ${axis}`, value: (s: QuadSample) => estimatedBias(s, axis) * DEG },
    { key: `quad-true-${axis}`, label: `True ${axis}`, value: (s: QuadSample) => trueGyroBiasRadS(s.tS)[axis] * DEG },
  ]);

const ratePanel = (loop: keyof typeof LOOPS, name: string) => ({
  title: `${name} rate loop`,
  caption: `${name} rate loop in °/s on body ${LOOPS[loop][0]}: the setpoint against the gyro less the bias estimate`,
  series: constant(loopSeries(loop)),
  unit: '°/s',
  describe: (durationS: number) => `${name} rate setpoint and measured ${loop} rate over ${durationS} s, in degrees per second`,
  format: degreesPerS,
  cell: signed(2),
});

const pidPanel = (loop: keyof typeof LOOPS, name: string, effect: string) => ({
  title: `${name} rate PID`,
  caption: `${name} rate PID terms in motor command units: the fraction ${effect}`,
  series: constant(pidSeries(loop)),
  unit: '',
  describe: (durationS: number) => `P, I and D terms of the ${loop} rate loop over ${durationS} s, in motor command units`,
  format: signed(3),
  cell: signed(3),
});

export const QUAD_PANELS = {
  roll: {
    title: 'Roll',
    caption: 'Roll in degrees: the target, the truth, and what the core estimates from the IMU',
    series: constant(tiltSeries('roll', 'roll')),
    unit: '°',
    describe: (durationS: number) => `True roll, its target and its estimate over ${durationS} s, in degrees`,
    format: degrees(2),
    cell: (v: number) => formatSigned(v, 2),
  },
  pitch: {
    title: 'Pitch',
    caption: 'Pitch in degrees, nose up positive',
    series: constant(tiltSeries('pitch', 'pitch')),
    unit: '°',
    describe: (durationS: number) => `True pitch, its target and its estimate over ${durationS} s, in degrees`,
    format: degrees(2),
    cell: (v: number) => formatSigned(v, 2),
  },
  yaw: {
    title: 'Yaw rate',
    caption: 'Yaw rate about body z in °/s, nose right positive: the target and the truth',
    series: constant([
      { key: 'quad-target', label: 'Target', value: (s) => s.target.yawRateRadS * DEG },
      { key: 'quad-true', label: 'True yaw rate', value: (s) => s.bodyRateRadS.z * DEG },
    ]),
    unit: '°/s',
    describe: (durationS: number) => `True yaw rate and its target over ${durationS} s, in degrees per second`,
    format: degreesPerS,
    cell: signed(2),
  },
  tiltError: {
    title: 'Tilt error',
    caption: 'Tilt error in degrees: the angle between the true tilt and the target, on the true heading',
    series: constant([{ key: 'quad-error', label: 'Tilt error', value: (s) => tiltErrorRad(s.attitude, s.target) * DEG }]),
    unit: '°',
    describe: (durationS: number) => `Tilt error over ${durationS} s, in degrees`,
    format: (v: number) => formatDeg(v, 3),
    cell: (v: number) => v.toFixed(3),
  },
  motors: {
    title: 'Motor',
    caption: 'Motor commands, 0 to 1 of full thrust',
    series: constant(MOTORS.map(([field, key, label]) => ({ key: `motor-${key}`, label, value: (s: QuadSample) => s.output[field] }))),
    unit: '',
    describe: (durationS: number) => `Commands of the four motors over ${durationS} s, from 0 to 1`,
    format: (v: number) => v.toFixed(3),
    cell: (v: number) => v.toFixed(3),
  },
  altitude: {
    title: 'Altitude',
    // Nothing measures it before the barometer, so nothing holds it.
    caption: 'Altitude in metres above the origin, up positive: simulated and shown, not held',
    series: constant([{ key: 'quad-true', label: 'Altitude', value: (s) => -s.positionM.z }]),
    unit: 'm',
    describe: (durationS: number) => `Altitude over ${durationS} s, in metres`,
    format: (v: number) => `${formatSigned(v, 2)} m`,
    cell: signed(2),
  },
  rollLoop: ratePanel('roll', 'Roll'),
  rollPid: pidPanel('roll', 'Roll', 'added to the left motors and taken from the right'),
  pitchLoop: ratePanel('pitch', 'Pitch'),
  pitchPid: pidPanel('pitch', 'Pitch', 'added to the front motors and taken from the rear'),
  yawLoop: ratePanel('yaw', 'Yaw'),
  yawPid: pidPanel('yaw', 'Yaw', 'added to the counter-clockwise pair, whose reaction turns the nose right, and taken from the clockwise'),
  gyro: {
    title: 'Gyro',
    caption: 'Gyro reading in °/s on body x, y and z, with its noise and bias',
    series: constant(vectorSeries((s) => s.imu.gyroRadS, DEG)),
    unit: '°/s',
    describe: (durationS: number) => `Gyro reading on three axes over ${durationS} s, in degrees per second`,
    format: degreesPerS,
    cell: signed(2),
  },
  accel: {
    title: 'Accelerometer',
    caption: 'Accelerometer reading in m/s² on body x, y and z: thrust and drag over the mass, about −9.81 on z in a hover',
    series: constant(vectorSeries((s) => s.imu.accelMS2, 1)),
    unit: 'm/s²',
    describe: (durationS: number) => `Accelerometer reading on three axes over ${durationS} s, in metres per second squared`,
    format: (v: number) => `${formatSigned(v, 2)} m/s²`,
    cell: signed(2),
  },
  gyroBias: {
    title: 'Gyro bias',
    caption: 'Gyro bias in °/s on body x, y and z: what the core estimates against the true bias, dashed',
    series: biasSeries,
    unit: '°/s',
    describe: (durationS: number) => `Gyro bias estimate against the true bias on three axes over ${durationS} s, in degrees per second`,
    format: (v: number) => `${formatSigned(v, 3)}°/s`,
    cell: signed(3),
  },
} satisfies Record<string, QuadPanel>;
export type QuadPanelName = keyof typeof QUAD_PANELS;

interface QuadPanel {
  title: string;
  caption: string;
  series(context: PanelContext): readonly TimeSeries<QuadSample>[];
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
  // In force from tick 0, until an imu event changes them.
  imu: ImuParams;
  durationS: number;
  controlDtS: number;
  criteria: QuadCriteria;
  // Shared by every plot and the 3D view, so one crosshair reads them all at the same t.
  hoverS: number | null;
  onHover(tS: number | null): void;
}

const SECTIONS: readonly { title: string; panels: readonly QuadPanelName[] }[] = [
  { title: 'Attitude', panels: ['roll', 'pitch', 'yaw', 'tiltError'] },
  { title: 'Rate loops', panels: ['rollLoop', 'rollPid', 'pitchLoop', 'pitchPid', 'yawLoop', 'yawPid'] },
  { title: 'Motors and altitude', panels: ['motors', 'altitude'] },
  { title: 'IMU and estimator', panels: ['gyro', 'accel', 'gyroBias'] },
];

// Small multiples rather than one plot: roll and pitch each have their own target, and the rates, the
// motors, the altitude and the accelerometer have units of their own.
export function QuadCharts({ samples, events, imu, ...rest }: QuadChartsProps) {
  const { width, measure } = useWidth();
  const marks = useMemo(() => quadMarks(samples, events), [samples, events]);
  const context = useMemo(() => panelContext(imu, events, rest.controlDtS), [imu, events, rest.controlDtS]);
  const view = (panel: QuadPanelName) =>
    width > 0 && <QuadChartView {...rest} samples={samples} marks={marks} context={context} panel={panel} width={width} />;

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
      {SECTIONS.map((section, s) => (
        <section key={section.title} className="quad-section">
          <h3>{section.title}</h3>
          {section.panels.map((panel, i) => (
            <QuadPanelBlock key={panel} panel={panel} context={context}>
              <div ref={s === 0 && i === 0 ? measure : undefined} className="plot quad-plot">
                {view(panel)}
              </div>
              <QuadTable panel={panel} samples={samples} context={context} controlDtS={rest.controlDtS} />
            </QuadPanelBlock>
          ))}
        </section>
      ))}
    </>
  );
}

function QuadPanelBlock({ panel, context, children }: { panel: QuadPanelName; context: PanelContext; children: ReactNode }) {
  const series = usePanelSeries(panel, context);
  return (
    <div>
      <p className="pid-caption">{QUAD_PANELS[panel].caption}</p>
      {series.length > 1 && <Legend series={series} />}
      {children}
    </div>
  );
}

// Stable while the context is, so a plot does not rebuild its paths on a hover.
const usePanelSeries = (panel: QuadPanelName, context: PanelContext) =>
  useMemo(() => QUAD_PANELS[panel].series(context), [panel, context]);

export interface QuadChartViewProps extends Omit<QuadChartsProps, 'events' | 'imu'> {
  marks: QuadMarks;
  context: PanelContext;
  panel: QuadPanelName;
  width: number;
}

export function QuadChartView({ panel, marks, context, criteria, durationS, ...rest }: QuadChartViewProps) {
  const { describe, format } = QUAD_PANELS[panel];
  const series = usePanelSeries(panel, context);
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

export interface QuadTableProps {
  panel: QuadPanelName;
  samples: readonly QuadSample[];
  context: PanelContext;
  controlDtS: number;
}

export function QuadTable({ panel, context, ...rest }: QuadTableProps) {
  const { title, unit, cell } = QUAD_PANELS[panel];
  return <SeriesTable {...rest} title={title} series={usePanelSeries(panel, context)} unit={unit} cell={cell} />;
}

export interface SeriesTableProps {
  title: string;
  series: readonly Pick<TimeSeries<QuadSample>, 'key' | 'label' | 'value'>[];
  unit: string;
  cell(value: number): string;
  samples: readonly QuadSample[];
  controlDtS: number;
}

export function SeriesTable({ title, series, unit, cell, samples, controlDtS }: SeriesTableProps) {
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
            <SeriesRow key={row.tS} row={row} series={series} cell={cell} />
          ))}
        </tbody>
      </table>
    </details>
  );
}

// A sample never changes, so a row drawn once is not drawn again as the run grows.
const SeriesRow = memo(function SeriesRow({ row, series, cell }: Pick<SeriesTableProps, 'series' | 'cell'> & { row: QuadSample }) {
  return (
    <tr>
      <td>{row.tS.toFixed(1)}</td>
      {series.map((line) => {
        const v = line.value(row);
        return <td key={line.key}>{Number.isFinite(v) ? cell(v) : '–'}</td>;
      })}
    </tr>
  );
});
