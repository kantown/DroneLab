import {
  FLIGHT_FLAG_NO_ALTITUDE,
  FLIGHT_FLAG_NO_HEADING,
  FLIGHT_FLAG_NO_POSITION,
  FLIGHT_FLAG_UNALIGNED,
  FLIGHT_MODE_ANGLE,
  FLIGHT_MODE_MISSION,
  FLIGHT_MODE_POSITION,
  type FlightMode,
  type PidOutput,
} from '@dronelab/flight-wasm';
import { geodeticFromNed, nedFromGeodetic, rotate, type Geodetic, type Quat, type Vec3 } from '@dronelab/physics';
import { tiltErrorRad, tiltRad, type QuadCriteria, type QuadEventAt, type QuadSample, type QuadWaypoint } from '@dronelab/scenarios';
import { isaAltitudeM, type ImuParams } from '@dronelab/sim-sensors';
import type { At, RunComparison } from '@dronelab/telemetry';
import { memo, useMemo, useState, type ReactNode } from 'react';

import { everyNth, formatDeg, formatSigned } from './chart';
import type { ChartB } from './compareRun';
import { ComparePanel } from './ComparePanel';
import { homeOf } from './map';
import { Tabs } from './Tabs';
import { periodClock, type TickClock } from './tickClock';
import { TimeChartView, useWidth, type Band, type Marker, type TimeChartB, type TimeSeries } from './TimeChart';
import './pid.css';
import './quad.css';

const DEG = 180 / Math.PI;
const HEIGHT = 180;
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

// What a sample alone does not hold: the true gyro bias comes from the IMU params in force at its tick,
// and the navigation charts need the run's place.
export interface PanelContext {
  trueGyroBiasRadS(tS: number): Vec3;
  navigation?: NavigationContext;
  lacks?: Lacks;
}

// What a run's source does not hold, which the charts then leave out: a log holds no IMU params, so no
// true bias, and one from hardware no truth at all.
export interface Lacks {
  truth: boolean;
  imuParams: boolean;
}

export interface NavigationContext {
  origin: Geodetic;
  // Above the origin, at the start: where the core's barometer reference, and so home, is.
  startAltitudeM: number;
  // Of the mission in force at tS.
  missionLength(tS: number): number;
}

// The run's place, for a run that has one.
export interface ChartPlace {
  origin: Geodetic;
  startAltitudeM: number;
  // The scenario's, until a mission event replaces it.
  mission: readonly QuadWaypoint[];
}

// The value of the last change at or before tS, `initial` before the first.
function inForceAt<T>(changes: readonly { tick: number; value: T }[], initial: T, clock: TickClock) {
  return (tS: number) => {
    const tick = clock.tickAt(tS);
    let value = initial;
    for (const change of changes) if (change.tick <= tick) value = change.value;
    return value;
  };
}

export function panelContext(
  imu: ImuParams,
  events: readonly QuadEventAt[],
  controlDtS: number,
  place?: ChartPlace,
  lacks?: Lacks,
  clock: TickClock = periodClock(controlDtS),
): PanelContext {
  const biases = events.flatMap((e) => (e.event.kind === 'imu' ? [{ tick: e.tick, value: e.event.params.gyroBiasRadS }] : []));
  const context: PanelContext = { trueGyroBiasRadS: inForceAt(biases, imu.gyroBiasRadS, clock), ...(lacks && { lacks }) };
  if (place) {
    const lengths = events.flatMap((e) => (e.event.kind === 'mission' ? [{ tick: e.tick, value: e.event.waypoints.length }] : []));
    const { origin, startAltitudeM, mission } = place;
    context.navigation = { origin, startAltitudeM, missionLength: inForceAt(lengths, mission.length, clock) };
  }
  return context;
}

const constant = (series: readonly TimeSeries<QuadSample>[]) => () => series;

// Estimate and truth share an axis's colour, the truth dashed.
const biasSeries = ({ trueGyroBiasRadS }: PanelContext): TimeSeries<QuadSample>[] =>
  AXES.flatMap(([axis]) => [
    { key: `quad-${axis}`, label: `Estimate ${axis}`, value: (s: QuadSample) => estimatedBias(s, axis) * DEG },
    { key: `quad-true-${axis}`, label: `True ${axis}`, value: (s: QuadSample) => trueGyroBiasRadS(s.tS)[axis] * DEG },
  ]);

const flagged = (s: QuadSample, flags: number) => (s.output.flags & flags) !== 0;

// From true north, clockwise, within ±180°.
const headingDeg = (attitude: Quat) => {
  const nose = rotate(attitude, { x: 1, y: 0, z: 0 });
  return Math.atan2(nose.y, nose.x) * DEG;
};

// North and east of the origin. The estimate is from home, which the core gives as zero until it has
// one; the GPS holds its last fix, zero before the first.
const NAV_AXES = { north: 'x', east: 'y' } as const;
const positionSeries = (axis: keyof typeof NAV_AXES, { origin }: NavigationContext): TimeSeries<QuadSample>[] => {
  const k = NAV_AXES[axis];
  const fromOrigin = (latitudeRad: number, longitudeRad: number) => nedFromGeodetic(origin, { latitudeRad, longitudeRad, altitudeM: origin.altitudeM })[k];
  return [
    { key: 'quad-true', label: `True ${axis}`, value: (s) => s.positionM[k] },
    {
      key: 'quad-sensor',
      label: 'GPS',
      value: ({ sensors: { gps } }) => (gps.latitudeRad === 0 && gps.longitudeRad === 0 ? NaN : fromOrigin(gps.latitudeRad, gps.longitudeRad)),
    },
    {
      key: 'quad-estimate',
      label: 'Estimate',
      value: (s) => {
        const home = homeOf(s.output);
        if (!home || flagged(s, FLIGHT_FLAG_NO_POSITION)) return NaN;
        const { latitudeRad, longitudeRad } = geodeticFromNed(home, s.output.positionM);
        return fromOrigin(latitudeRad, longitudeRad);
      },
    },
  ];
};

// Above the origin. The barometer reads as an altimeter set to standard would, less the origin's
// altitude above sea level, so its offset shows; the core takes the start as its reference.
const altitudeSeries = ({ origin, startAltitudeM }: NavigationContext): TimeSeries<QuadSample>[] => [
  { key: 'quad-true', label: 'True altitude', value: (s) => -s.positionM.z },
  {
    key: 'quad-sensor',
    label: 'Barometer',
    value: ({ sensors: { pressurePa } }) => (pressurePa === 0 ? NaN : isaAltitudeM(pressurePa) - origin.altitudeM),
  },
  {
    key: 'quad-estimate',
    label: 'Estimate',
    value: (s) => (flagged(s, FLIGHT_FLAG_NO_ALTITUDE) ? NaN : startAltitudeM - s.output.positionM.z),
  },
];

// World NED, up for the vertical. A setpoint only where a navigation loop sets it: horizontally in
// POSITION and MISSION, vertically in ALTITUDE too.
const horizontalLoop = (mode: FlightMode) => mode === FLIGHT_MODE_POSITION || mode === FLIGHT_MODE_MISSION;
const VELOCITY = {
  north: { k: 'x', sign: 1, lost: FLIGHT_FLAG_NO_POSITION, flown: horizontalLoop },
  east: { k: 'y', sign: 1, lost: FLIGHT_FLAG_NO_POSITION, flown: horizontalLoop },
  up: { k: 'z', sign: -1, lost: FLIGHT_FLAG_NO_ALTITUDE, flown: (mode: FlightMode) => mode !== FLIGHT_MODE_ANGLE },
} as const;
const velocitySeries = (axis: keyof typeof VELOCITY): TimeSeries<QuadSample>[] => {
  const { k, sign, lost, flown } = VELOCITY[axis];
  return [
    { key: 'quad-target', label: 'Setpoint', value: (s) => (flown(s.target.mode) ? sign * s.output.velocitySetpointMS[k] : NaN) },
    { key: 'quad-true', label: `True ${axis}`, value: (s) => sign * s.velocityMS[k] },
    { key: 'quad-estimate', label: 'Estimate', value: (s) => (flagged(s, FLIGHT_FLAG_UNALIGNED | lost) ? NaN : sign * s.output.velocityMS[k]) },
  ];
};

const HEADING_SERIES: readonly TimeSeries<QuadSample>[] = [
  { key: 'quad-true', label: 'True heading', value: (s) => headingDeg(s.attitude), period: 360 },
  {
    key: 'quad-estimate',
    label: 'Estimate',
    value: (s) => (flagged(s, FLIGHT_FLAG_UNALIGNED | FLIGHT_FLAG_NO_HEADING) ? NaN : headingDeg(s.output.attitude)),
    period: 360,
  },
];

const metres = (v: number) => `${formatSigned(v, 2)} m`;
const metresPerS = (v: number) => `${formatSigned(v, 2)} m/s`;

const positionPanel = (axis: keyof typeof NAV_AXES) => ({
  title: `Position ${axis}`,
  caption: `Position ${axis} of the origin in metres: the truth, the GPS fix the core last got, and its estimate`,
  series: (context: PanelContext) => positionSeries(axis, context.navigation!),
  unit: 'm',
  describe: (durationS: number) => `True ${axis} position, the GPS fix and the estimate over ${durationS} s, in metres`,
  format: metres,
  cell: signed(2),
});

const velocityPanel = (axis: keyof typeof VELOCITY) => ({
  title: `Velocity ${axis}`,
  caption: `Velocity ${axis} in m/s: the setpoint the navigation loops fly, the truth and the estimate`,
  series: constant(velocitySeries(axis)),
  unit: 'm/s',
  describe: (durationS: number) => `Velocity ${axis} setpoint, truth and estimate over ${durationS} s, in metres per second`,
  format: metresPerS,
  cell: signed(2),
});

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
  positionNorth: positionPanel('north'),
  positionEast: positionPanel('east'),
  navAltitude: {
    title: 'Altitude',
    caption: 'Altitude above the origin in metres, up positive: the truth, the barometer as an altimeter reads it, and the estimate',
    series: (context: PanelContext) => altitudeSeries(context.navigation!),
    unit: 'm',
    describe: (durationS: number) => `True altitude, the barometer's and the estimate over ${durationS} s, in metres`,
    format: metres,
    cell: signed(2),
  },
  velocityNorth: velocityPanel('north'),
  velocityEast: velocityPanel('east'),
  velocityUp: velocityPanel('up'),
  heading: {
    title: 'Heading',
    caption: 'Heading in degrees from true north, clockwise: the truth and the estimate',
    series: constant(HEADING_SERIES),
    unit: '°',
    describe: (durationS: number) => `True heading and its estimate over ${durationS} s, in degrees`,
    format: degrees(1),
    cell: signed(1),
  },
  mission: {
    title: 'Mission',
    caption: 'The waypoint the core flies next, counted from 1 as on the map; none while the mission is empty',
    series: (context: PanelContext) => {
      const { missionLength } = context.navigation!;
      return [{ key: 'quad-true', label: 'Waypoint', value: (s: QuadSample) => (missionLength(s.tS) === 0 ? NaN : s.output.missionIndex + 1) }];
    },
    unit: '',
    describe: (durationS: number) => `The waypoint flown next over ${durationS} s`,
    format: (v: number) => `waypoint ${v}`,
    cell: (v: number) => String(v),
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

// A log's: where its ticks are, and its release marker's, which its samples cannot tell, as they skip
// the ticks it lost and need not start at tick 0.
export interface ChartLog {
  clock: TickClock;
  releaseTick?: number;
}

export function quadMarks(samples: readonly QuadSample[], events: readonly QuadEventAt[], log?: ChartLog): QuadMarks {
  const released = samples.findIndex((s) => !s.held);
  const releasedTick = released === -1 ? null : log ? log.clock.tickAt(samples[released]!.tS) : released;
  const releaseTick = log?.releaseTick ?? releasedTick;
  const ticks = (kind: QuadEventAt['event']['kind']) => [...new Set(events.filter((e) => e.event.kind === kind).map((e) => e.tick))];
  return {
    releaseTick,
    setpointTicks: ticks('setpoint'),
    kickTicks: releaseTick === null ? [] : ticks('kick').filter((tick) => tick >= releaseTick),
  };
}

const markers = ({ releaseTick, setpointTicks, kickTicks }: QuadMarks, clock: TickClock): Marker[] =>
  [
    ...(releaseTick === null ? [] : [{ tick: releaseTick, className: 'release-marker' }]),
    ...setpointTicks.map((tick) => ({ tick, className: 'setpoint-marker' })),
    ...kickTicks.map((tick) => ({ tick, className: 'kick-marker' })),
  ].map((marker) => ({ ...marker, timeS: clock.timeS(marker.tick) }));

const count = (n: number, one: string, many: string) => `${n} ${n === 1 ? one : many}`;

function marked({ releaseTick, setpointTicks, kickTicks }: QuadMarks, clock: TickClock) {
  const release = releaseTick === null ? 'not released yet' : `released at t = ${clock.timeS(releaseTick).toFixed(3)} s`;
  return `${release}, with ${count(setpointTicks.length, 'setpoint change', 'setpoint changes')} and ${count(kickTicks.length, 'kick', 'kicks')} marked`;
}

// A second run, B, drawn dashed over the one shown and compared with it.
export interface ChartCompare extends ChartB {
  name: string;
  // Null while the run shown cannot be compared yet.
  comparison: RunComparison | null;
  onSeek(at: At): void;
}

export interface QuadChartsProps {
  samples: readonly QuadSample[];
  events: readonly QuadEventAt[];
  // In force from tick 0, until an imu event changes them.
  imu: ImuParams;
  // Without one, the run has no navigation charts.
  place?: ChartPlace;
  durationS: number;
  controlDtS: number;
  // Without them, the tilt error has no pass band.
  criteria?: QuadCriteria;
  lacks?: Lacks;
  log?: ChartLog;
  compare?: ChartCompare;
  // Shared by every plot shown and the views, so one crosshair reads them all at the same t.
  hoverS: number | null;
  onHover(tS: number | null): void;
}

type Groups = readonly { title: string; panels: readonly QuadPanelName[] }[];

const ATTITUDE: Groups = [
  { title: 'Attitude', panels: ['roll', 'pitch', 'yaw', 'tiltError'] },
  { title: 'Rate loops', panels: ['rollLoop', 'rollPid', 'pitchLoop', 'pitchPid', 'yawLoop', 'yawPid'] },
];
const IMU: Groups = [{ title: 'IMU and estimator', panels: ['gyro', 'accel', 'gyroBias'] }];
const GROUPS: Groups = [...ATTITUDE, { title: 'Motors and altitude', panels: ['motors', 'altitude'] }, ...IMU];
// First, as what a run with a place is about; its altitude chart has the barometer and the estimate.
const NAVIGATION_GROUPS: Groups = [
  {
    title: 'Navigation',
    panels: ['positionNorth', 'positionEast', 'navAltitude', 'velocityNorth', 'velocityEast', 'velocityUp', 'heading', 'mission'],
  },
  ...ATTITUDE,
  { title: 'Motors', panels: ['motors'] },
  ...IMU,
];

const Marks = ({ compared }: { compared?: string }) => (
  <ul className="legend pid-legend quad-marks">
    {compared && (
      <>
        <li>
          <span className="key run-a" />A
        </li>
        <li>
          <span className="key run-b" />B: {compared}
        </li>
      </>
    )}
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
);

const COMPARE = 'Compare';

// Small multiples rather than one plot: roll and pitch each have their own target, and the rates, the
// motors, the altitude and the accelerometer have units of their own. One group of them at a time,
// the first until another is picked, and the one picked kept for a run that has it too.
export function QuadCharts({ samples, events, imu, place, lacks, compare, ...rest }: QuadChartsProps) {
  const { width, measure } = useWidth();
  const [picked, setPicked] = useState<string | null>(null);
  const { log, durationS } = rest;
  const marks = useMemo(() => quadMarks(samples, events, log), [samples, events, log]);
  const context = useMemo(() => panelContext(imu, events, rest.controlDtS, place, lacks, log?.clock), [imu, events, rest.controlDtS, place, lacks, log]);
  const clock = useMemo(() => log?.clock ?? periodClock(rest.controlDtS), [log, rest.controlDtS]);
  // Within A's time axis, B's lines read with B's own events and place.
  const b = useMemo(
    () =>
      compare && {
        samples: compare.samples.filter((s) => s.tS >= 0 && s.tS <= durationS),
        context: panelContext(imu, compare.events, rest.controlDtS, compare.place, compare.lacks, compare.clock),
      },
    [compare?.samples, compare?.events, compare?.place, compare?.lacks, compare?.clock, imu, rest.controlDtS, durationS],
  );
  const groups = context.navigation ? NAVIGATION_GROUPS : GROUPS;
  const shown = groups.find((group) => group.title === picked) ?? groups[0]!;
  const comparing = compare !== undefined && picked === COMPARE;
  const view = (panel: QuadPanelName) =>
    width > 0 && <QuadChartView {...rest} samples={samples} marks={marks} context={context} panel={panel} width={width} b={b} />;

  return (
    <Tabs
      label="Charts"
      tabs={[
        ...groups.map((group) => ({
          id: group.title,
          label: group.title,
          panel: !comparing && group === shown && (
            <div className="quad-grid">
              {group.panels.map((panel, i) => (
                <QuadPanelBlock key={panel} panel={panel} context={context}>
                  <div ref={i === 0 ? measure : undefined} className="plot quad-plot">
                    {view(panel)}
                  </div>
                  <QuadTable panel={panel} samples={samples} context={context} controlDtS={rest.controlDtS} />
                </QuadPanelBlock>
              ))}
            </div>
          ),
        })),
        ...(compare
          ? [
              {
                id: COMPARE,
                label: COMPARE,
                panel: comparing && (
                  <ComparePanel
                    name={compare.name}
                    comparison={compare.comparison}
                    durationS={durationS}
                    controlDtS={rest.controlDtS}
                    clock={clock}
                    hoverS={rest.hoverS}
                    onHover={rest.onHover}
                    onSeek={compare.onSeek}
                  />
                ),
              },
            ]
          : []),
      ]}
      selected={comparing ? COMPARE : shown.title}
      onSelect={setPicked}
      aside={<Marks compared={compare?.name} />}
    />
  );
}

function QuadPanelBlock({ panel, context, children }: { panel: QuadPanelName; context: PanelContext; children: ReactNode }) {
  const series = usePanelSeries(panel, context);
  const left = useMemo(() => leftOut(panel, context), [panel, context]);
  return (
    <div className="quad-panel">
      <p className="pid-caption">{QUAD_PANELS[panel].caption}</p>
      {left && (
        <p className="tool-hint">
          {left === 'truth' ? 'The log has no truth' : 'The log holds no IMU params'}, so{' '}
          {series.length > 0 ? `the ${left === 'truth' ? 'true values are' : 'true bias is'} not drawn.` : 'this chart has nothing to draw.'}
        </p>
      )}
      {series.length > 1 && <Legend series={series} />}
      {series.length > 0 && children}
    </div>
  );
}

// The sim's state and what is worked out from it; the mission's one series is the core's own.
const fromTruth = (panel: QuadPanelName, key: string) => key === 'quad-error' || (panel !== 'mission' && key.startsWith('quad-true'));

function lacked(panel: QuadPanelName, key: string, lacks: Lacks | undefined): keyof Lacks | undefined {
  if (lacks?.truth && fromTruth(panel, key)) return 'truth';
  if (lacks?.imuParams && panel === 'gyroBias' && key.startsWith('quad-true')) return 'imuParams';
  return undefined;
}

// Why the panel leaves a series out, if it does.
const leftOut = (panel: QuadPanelName, context: PanelContext) =>
  QUAD_PANELS[panel]
    .series(context)
    .map((line) => lacked(panel, line.key, context.lacks))
    .find((why) => why !== undefined);

// Stable while the context is, so a plot does not rebuild its paths on a hover.
const usePanelSeries = (panel: QuadPanelName, context: PanelContext) =>
  useMemo(() => QUAD_PANELS[panel].series(context).filter((line) => lacked(panel, line.key, context.lacks) === undefined), [panel, context]);

export interface QuadChartViewProps extends Omit<QuadChartsProps, 'events' | 'imu' | 'place' | 'compare'> {
  marks: QuadMarks;
  context: PanelContext;
  panel: QuadPanelName;
  width: number;
  b?: { samples: readonly QuadSample[]; context: PanelContext };
}

export function QuadChartView({ panel, marks, context, criteria, durationS, log, b, ...rest }: QuadChartViewProps) {
  const { describe, format } = QUAD_PANELS[panel];
  const series = usePanelSeries(panel, context);
  // A's lines that B has too, so each of B's is in the colour of A's.
  const chartB = useMemo<TimeChartB<QuadSample> | undefined>(() => {
    if (!b) return undefined;
    const keys = new Set(series.map((line) => line.key));
    const own = QUAD_PANELS[panel].series(b.context).filter((line) => keys.has(line.key) && lacked(panel, line.key, b.context.lacks) === undefined);
    return { samples: b.samples, series: own };
  }, [b, series, panel]);
  const clock = useMemo(() => log?.clock ?? periodClock(rest.controlDtS), [log, rest.controlDtS]);
  const band = useMemo<Band | undefined>(
    () =>
      panel === 'tiltError' && criteria
        ? {
            fromS: criteria.settledFromS,
            min: 0,
            max: criteria.maxTiltErrorRad * DEG,
            label: `pass band < ${formatDeg(criteria.maxTiltErrorRad * DEG, 1)} from ${criteria.settledFromS} s`,
          }
        : undefined,
    [panel, criteria?.settledFromS, criteria?.maxTiltErrorRad],
  );
  return (
    <TimeChartView
      {...rest}
      durationS={durationS}
      series={series}
      markers={markers(marks, clock)}
      band={band}
      height={HEIGHT}
      label={`${describe(durationS)}, ${marked(marks, clock)}${b ? ', B dashed over it' : ''}. Arrow keys move the readout.`}
      format={format}
      b={chartB}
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
