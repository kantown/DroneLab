import {
  LOG_FLAG_ORIGIN,
  MARKER_KIND_BARO,
  MARKER_KIND_GPS,
  MARKER_KIND_IMU,
  MARKER_KIND_KICK,
  MARKER_KIND_MAG,
  MARKER_KIND_MOTORS,
  MARKER_KIND_RELEASE,
  MARKER_KIND_WIND,
  MESSAGE_TYPE_SIM_TRUTH,
  type Waypoint,
} from '@dronelab/flight-wasm';
import { fromBinaryAngle } from '@dronelab/physics';
import type { QuadEventAt, QuadInitial, QuadSample, QuadTarget, QuadWaypoint } from '@dronelab/scenarios';
import type { Change, Fields, LogMarker, LogModel, LogReport, TickView, TimedChunk } from '@dronelab/telemetry';

import type { ImportedLog } from './logFile';
import { posed } from './map';
import { LogClock } from './tickClock';
import { filler, MISSING_TARGET, NAN_VEC, quadTarget, tickSamples, type LogPlace } from './tickView';
import type { TimelineMarker } from './Timeline';

export interface LogRun extends LogPlace {
  fileName: string;
  model: LogModel;
  report: LogReport;
  chunks: readonly TimedChunk[];
  durationS: number;
  // The header's, an f32.
  controlDtS: number;
  clock: LogClock;
  // Where the 3D view starts: the first tick's pose, or level at the origin.
  initial: QuadInitial;
  // In force at the log's first tick, until an event replaces them, as a scenario's are. A log cut at
  // its front may hold none: a target first seen later applies from its own tick.
  target: QuadTarget;
  mission: readonly QuadWaypoint[];
  // The setpoint changes, mission loads and kicks the log holds, as the views take a run's events.
  events: readonly QuadEventAt[];
  markers: readonly TimelineMarker[];
}

const MARKERS: Record<NonNullable<LogMarker['kind']>, Omit<TimelineMarker, 'timeS'>> = {
  [MARKER_KIND_RELEASE]: { kind: 'release', label: 'Release' },
  [MARKER_KIND_KICK]: { kind: 'kick', label: 'Kick' },
  [MARKER_KIND_IMU]: { kind: 'sensor', label: 'IMU change' },
  [MARKER_KIND_GPS]: { kind: 'sensor', label: 'GPS change' },
  [MARKER_KIND_BARO]: { kind: 'sensor', label: 'Barometer change' },
  [MARKER_KIND_MAG]: { kind: 'sensor', label: 'Magnetometer change' },
  [MARKER_KIND_WIND]: { kind: 'sensor', label: 'Wind change' },
  [MARKER_KIND_MOTORS]: { kind: 'sensor', label: 'Motors change' },
  arm: { kind: 'arm', label: 'ARM' },
  disarm: { kind: 'disarm', label: 'DISARM' },
};

// Each waypoint the log places whole: the views draw no part of one.
const quadWaypoints = (waypoints: readonly Fields<Waypoint>[]): QuadWaypoint[] =>
  waypoints.flatMap(({ latitudeBam, longitudeBam, altitudeM }) =>
    latitudeBam === undefined || longitudeBam === undefined || altitudeM === undefined
      ? []
      : [{ latitudeRad: fromBinaryAngle(latitudeBam), longitudeRad: fromBinaryAngle(longitudeBam), altitudeM }],
  );

function hasTruth(model: LogModel): boolean {
  for (let i = 0; i < model.frameCount; i++) {
    const frame = model.frame(i);
    if (frame.type === MESSAGE_TYPE_SIM_TRUTH && frame.status === 'accepted') return true;
  }
  return false;
}

// The change in force at the first tick, and the later ones.
function split<T>(changes: readonly Change<T>[], firstTick: number) {
  const later = changes.findIndex((change) => change.tick > firstTick);
  const at = later === -1 ? changes.length : later;
  return { start: changes[at - 1]?.value, later: changes.slice(at) };
}

const fillVec = filler(NAN_VEC);

function logEvents(model: LogModel, firstTick: number): QuadEventAt[] {
  const events: QuadEventAt[] = [
    ...split(model.targets, firstTick).later.map(({ tick, value }): QuadEventAt => ({ tick, event: { kind: 'setpoint', target: quadTarget(value) } })),
    ...split(model.missions, firstTick).later.map(
      // A load without its current waypoint starts at the first.
      ({ tick, value }): QuadEventAt => ({ tick, event: { kind: 'mission', waypoints: quadWaypoints(value.waypoints), current: value.current ?? 0 } }),
    ),
    ...model.markers.flatMap((marker): QuadEventAt[] =>
      marker.kind === MARKER_KIND_KICK && marker.tick !== undefined && marker.deltaBodyRateRadS
        ? [{ tick: marker.tick, event: { kind: 'kick', deltaBodyRateRadS: fillVec(marker.deltaBodyRateRadS) } }]
        : [],
    ),
  ];
  return events.sort((a, b) => a.tick - b.tick);
}

const LEVEL: QuadInitial = Object.freeze({ positionM: Object.freeze({ x: 0, y: 0, z: 0 }), attitude: Object.freeze({ w: 1, x: 0, y: 0, z: 0 }) });

export function logRunOf({ fileName, model, report }: ImportedLog): LogRun {
  const { start } = model;
  const chunks = model.chunks();
  const startUs = chunks[0]?.timeUs ?? 0;
  const origin =
    start.flags & LOG_FLAG_ORIGIN
      ? { latitudeRad: fromBinaryAngle(start.originLatitudeBam), longitudeRad: fromBinaryAngle(start.originLongitudeBam), altitudeM: start.originAltitudeM }
      : undefined;
  const releaseTick = model.markers.find((marker) => marker.kind === MARKER_KIND_RELEASE)?.tick;
  const place: LogPlace = { startUs, ...(origin && { origin }), truth: hasTruth(model), ...(releaseTick !== undefined && { releaseTick }) };
  const first = model.tickCount > 0 ? tickSamples(model.tick(0), place).scene : undefined;
  const clock = new LogClock(model, startUs, start.controlDtS);
  const target = split(model.targets, clock.firstTick).start;
  return {
    ...place,
    fileName,
    model,
    report,
    chunks,
    durationS: ((chunks.at(-1)?.timeUs ?? startUs) - startUs) / 1e6,
    controlDtS: start.controlDtS,
    clock,
    initial: first && posed(first) ? { positionM: first.positionM, attitude: first.attitude } : LEVEL,
    target: target ? quadTarget(target) : MISSING_TARGET,
    mission: quadWaypoints(split(model.missions, clock.firstTick).start?.waypoints ?? []),
    events: logEvents(model, clock.firstTick),
    // One of a kind this reader does not know says nothing it could label.
    markers: model.markers.flatMap(({ timeUs, kind }) => (kind === undefined ? [] : [{ timeS: (timeUs - startUs) / 1e6, ...MARKERS[kind] }])),
  };
}

export interface LogSampleLists {
  chart: readonly QuadSample[];
  scene: readonly QuadSample[];
}

const fieldsOf = (view: TickView) => (view.sensors ? 1 : 0) | (view.target ? 2 : 0) | (view.output ? 4 : 0) | (view.truth ? 8 : 0);

// The views' samples of the TickViews a playback has so far, each converted once: the playback only
// truncates its list or adds to it, and only its last view takes frames.
export class LogSamples {
  private converted: { view: TickView; fields: number }[] = [];
  private readonly chart: QuadSample[] = [];
  private readonly scene: QuadSample[] = [];
  private lists: LogSampleLists = { chart: [], scene: [] };

  constructor(private readonly place: LogPlace) {}

  // The same lists while nothing changed, so a view does not draw them again.
  update(views: readonly TickView[]): LogSampleLists {
    const done = this.converted;
    let keep = Math.min(done.length, views.length);
    while (keep > 0 && (done[keep - 1]!.view !== views[keep - 1] || done[keep - 1]!.fields !== fieldsOf(views[keep - 1]!))) keep--;
    if (keep === done.length && keep === views.length) return this.lists;
    done.length = keep;
    this.chart.length = keep;
    this.scene.length = keep;
    for (const view of views.slice(keep)) {
      const { chart, scene } = tickSamples(view, this.place);
      done.push({ view, fields: fieldsOf(view) });
      this.chart.push(chart);
      this.scene.push(scene);
    }
    this.lists = { chart: this.chart.slice(), scene: this.scene.slice() };
    return this.lists;
  }
}
