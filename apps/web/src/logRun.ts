import {
  LOG_FLAG_ORIGIN,
  MARKER_KIND_BARO,
  MARKER_KIND_GPS,
  MARKER_KIND_IMU,
  MARKER_KIND_KICK,
  MARKER_KIND_MAG,
  MARKER_KIND_RELEASE,
  MESSAGE_TYPE_SIM_TRUTH,
  type Waypoint,
} from '@dronelab/flight-wasm';
import { fromBinaryAngle } from '@dronelab/physics';
import type { QuadEventAt, QuadInitial, QuadSample, QuadTarget, QuadWaypoint } from '@dronelab/scenarios';
import type { LogMarker, LogModel, LogReport, TickView, TimedChunk } from '@dronelab/telemetry';

import type { ImportedLog } from './logFile';
import { MISSING_TARGET, quadTarget, tickSamples, type LogPlace } from './tickView';
import type { TimelineMarker } from './Timeline';

export interface LogRun extends LogPlace {
  fileName: string;
  model: LogModel;
  report: LogReport;
  chunks: readonly TimedChunk[];
  durationS: number;
  // The header's, an f32.
  controlDtS: number;
  // Whether the log has sim truth; one from hardware has none.
  truth: boolean;
  // Where the 3D view starts: the first tick's pose, or level at the origin.
  initial: QuadInitial;
  // In force at the start, until an event replaces them, as a scenario's are.
  target: QuadTarget;
  mission: readonly QuadWaypoint[];
  // The setpoint changes, mission loads and kicks the log holds, as the views take a run's events.
  events: readonly QuadEventAt[];
  markers: readonly TimelineMarker[];
}

const MARKERS: Record<LogMarker['kind'], Omit<TimelineMarker, 'timeS'>> = {
  [MARKER_KIND_RELEASE]: { kind: 'release', label: 'Release' },
  [MARKER_KIND_KICK]: { kind: 'kick', label: 'Kick' },
  [MARKER_KIND_IMU]: { kind: 'sensor', label: 'IMU change' },
  [MARKER_KIND_GPS]: { kind: 'sensor', label: 'GPS change' },
  [MARKER_KIND_BARO]: { kind: 'sensor', label: 'Barometer change' },
  [MARKER_KIND_MAG]: { kind: 'sensor', label: 'Magnetometer change' },
  arm: { kind: 'arm', label: 'ARM' },
  disarm: { kind: 'disarm', label: 'DISARM' },
};

const quadWaypoint = ({ latitudeBam, longitudeBam, altitudeM }: Waypoint): QuadWaypoint => ({
  latitudeRad: fromBinaryAngle(latitudeBam),
  longitudeRad: fromBinaryAngle(longitudeBam),
  altitudeM,
});

function hasTruth(model: LogModel): boolean {
  for (let i = 0; i < model.frameCount; i++) {
    const frame = model.frame(i);
    if (frame.type === MESSAGE_TYPE_SIM_TRUTH && frame.status === 'accepted') return true;
  }
  return false;
}

function logEvents(model: LogModel): QuadEventAt[] {
  const events: QuadEventAt[] = [
    ...model.targets.slice(1).map(({ tick, value }): QuadEventAt => ({ tick, event: { kind: 'setpoint', target: quadTarget(value) } })),
    ...model.missions
      .slice(1)
      .map(({ tick, value }): QuadEventAt => ({ tick, event: { kind: 'mission', waypoints: value.waypoints.map(quadWaypoint), current: value.current } })),
    ...model.markers.flatMap((marker): QuadEventAt[] =>
      marker.kind === MARKER_KIND_KICK && marker.tick !== undefined && marker.deltaBodyRateRadS
        ? [{ tick: marker.tick, event: { kind: 'kick', deltaBodyRateRadS: marker.deltaBodyRateRadS } }]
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
  const place: LogPlace = { startUs, ...(origin && { origin }), ...(releaseTick !== undefined && { releaseTick }) };
  const first = model.tickCount > 0 ? tickSamples(model.tick(0), place).scene : undefined;
  const target = model.targets[0]?.value;
  return {
    ...place,
    fileName,
    model,
    report,
    chunks,
    durationS: ((chunks.at(-1)?.timeUs ?? startUs) - startUs) / 1e6,
    controlDtS: start.controlDtS,
    truth: hasTruth(model),
    initial: first && Number.isFinite(first.attitude.w) ? { positionM: first.positionM, attitude: first.attitude } : LEVEL,
    target: target ? quadTarget(target) : MISSING_TARGET,
    mission: model.missions[0]?.value.waypoints.map(quadWaypoint) ?? [],
    events: logEvents(model),
    markers: model.markers.map((marker) => ({ timeS: (marker.timeUs - startUs) / 1e6, ...MARKERS[marker.kind] })),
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
