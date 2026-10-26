import { FLIGHT_MODE_MISSION, FLIGHT_MODE_POSITION, SENSOR_FRESH_GPS } from '@dronelab/flight-wasm';
import { geodeticFromNed, nedFromGeodetic, wrapAngle, type Geodetic, type Vec3 } from '@dronelab/physics';
import type { Place, QuadEventAt, QuadInitial, QuadOutput, QuadSample, QuadTarget, QuadWaypoint } from '@dronelab/scenarios';
import type { TrackPoint, Tracks } from '@dronelab/telemetry';

import { nearestIndex } from './chart';
import { sameValues } from './fields';
import { headingDeg } from './heading';
import type { SceneNavigation } from './scene';
import type { TickClock } from './tickClock';

const DEG = 180 / Math.PI;

// Longitude then latitude, in degrees, as MapLibre and GeoJSON take them.
export type LngLat = [number, number];

export interface MapWaypoint {
  at: LngLat;
  // Above home.
  altitudeM: number;
  // The one the core flies next.
  next: boolean;
}

export interface MapOverlays {
  // The true positions, ten a second; while a run is compared, A's track of the comparison.
  track: LngLat[];
  // B's, drawn dashed: none unless a run is compared.
  trackB?: LngLat[];
  fixes: LngLat[];
  vehicle: { at: LngLat; headingDeg: number };
  // Null until the core has a home.
  estimate: LngLat | null;
  home: LngLat | null;
  waypoints: MapWaypoint[];
  route: LngLat[];
  // Where POSITION or MISSION flies; null in the other modes.
  target: LngLat | null;
  // Whether the waypoints can be dragged.
  editable: boolean;
}

export interface MapColors {
  truth: string;
  fix: string;
  route: string;
  page: string;
  surface: string;
}

export interface MapTheme {
  dark: boolean;
  colors: MapColors;
}

// What the view asks of the map, so a test can stand in for MapLibre without WebGL or a network.
export interface MapSurface {
  draw(overlays: MapOverlays): void;
  // After the container changed size.
  resize(): void;
  restyle(theme: MapTheme): void;
  dispose(): void;
}

export interface MapSurfaceOptions {
  // South-west and north-east corners to frame at first.
  bounds: [LngLat, LngLat];
  theme: MapTheme;
  // The tiles, or the style that names them, failed to load.
  onError(message: string): void;
  // On the map itself, not on a marker.
  onClick(at: LngLat): void;
  // Where a dragged waypoint was dropped. The marker goes back until a draw moves it there.
  onWaypointMoved(index: number, at: LngLat): void;
}

// Throws when the map cannot start.
export type CreateMapSurface = (container: HTMLElement, options: MapSurfaceOptions) => MapSurface;

export interface MapRun {
  samples: readonly QuadSample[];
  events: readonly QuadEventAt[];
  origin: Geodetic;
  initial: QuadInitial;
  // The scenario's, until an event replaces them.
  target: QuadTarget;
  mission: readonly QuadWaypoint[];
  // A log's, whose samples skip the ticks it lost and need not start at tick 0; without one, sample k
  // is tick k.
  clock?: TickClock;
}

const TRACK_PERIOD_S = 0.1;

// Longitudes are unwrapped around the origin's, so a run across the antimeridian draws as one piece.
function placer(origin: Geodetic) {
  const lngLat = (latitudeRad: number, longitudeRad: number): LngLat => [
    (origin.longitudeRad + wrapAngle(longitudeRad - origin.longitudeRad)) * DEG,
    latitudeRad * DEG,
  ];
  const fromNed = (reference: Geodetic, positionM: Vec3) => {
    const { latitudeRad, longitudeRad } = geodeticFromNed(reference, positionM);
    return lngLat(latitudeRad, longitudeRad);
  };
  return { lngLat, fromNed };
}

// A log's tick that lost the frames placing the vehicle has NaN there, which no view may draw.
export const posed = ({ positionM: p, attitude: q }: QuadInitial) => [p.x, p.y, p.z, q.w, q.x, q.y, q.z].every(Number.isFinite);

// Where the views draw the vehicle at a sample: at the last that places it, so a lost tick keeps it
// where it was.
export function poseAt(samples: readonly QuadSample[], index: number, initial: QuadInitial): QuadInitial {
  for (let i = index; i >= 0; i--) if (posed(samples[i]!)) return samples[i]!;
  return initial;
}

// What does not move with the hover: the whole run so far, as the 3D view draws its track.
export function runLines(samples: readonly QuadSample[], controlDtS: number, origin: Geodetic): Pick<MapOverlays, 'track' | 'fixes'> {
  const { lngLat, fromNed } = placer(origin);
  const every = Math.max(1, Math.round(TRACK_PERIOD_S / controlDtS));
  const placed = samples.filter(posed);
  const track = placed.filter((_, i) => i % every === 0 || i === placed.length - 1).map((s) => fromNed(origin, s.positionM));
  // A fix the log lacks the place of is not drawn.
  const fixes = samples
    .filter(({ sensors: { fresh, gps } }) => fresh & SENSOR_FRESH_GPS && Number.isFinite(gps.latitudeRad + gps.longitudeRad))
    .map(({ sensors: { gps } }) => lngLat(gps.latitudeRad, gps.longitudeRad));
  return { track, fixes };
}

// The two tracks a comparison returns, ten a second as a run's own.
export function comparedLines(tracks: Tracks, controlDtS: number, origin: Geodetic): Pick<MapOverlays, 'track' | 'trackB'> {
  const { lngLat } = placer(origin);
  const every = Math.max(1, Math.round(TRACK_PERIOD_S / controlDtS));
  const line = (points: readonly TrackPoint[]) =>
    points.filter((_, i) => i % every === 0 || i === points.length - 1).map((p) => lngLat(p.latitudeRad, p.longitudeRad));
  return { track: line(tracks.a), trackB: line(tracks.b) };
}

function lastBy<K extends QuadEventAt['event']['kind']>(events: readonly QuadEventAt[], kind: K, tick: number) {
  for (let i = events.length - 1; i >= 0; i--) {
    const at = events[i]!;
    if (at.tick <= tick && at.event.kind === kind) return at as { tick: number; event: Extract<QuadEventAt['event'], { kind: K }> };
  }
  return undefined;
}

export interface Shown {
  // -1 before the first sample.
  index: number;
  hovered: boolean;
}

// The hovered sample, or the latest when nothing is hovered.
export function shownSample(samples: readonly QuadSample[], hoverS: number | null): Shown {
  if (hoverS === null || samples.length === 0) return { index: samples.length - 1, hovered: false };
  return { index: nearestIndex(samples.map((s) => s.tS), hoverS), hovered: true };
}

// The core reports home as zero until it has one; a log that lacks it has NaN there.
export function homeOf(output: QuadOutput): Geodetic | undefined {
  const { homeLatitudeRad: latitudeRad, homeLongitudeRad: longitudeRad } = output;
  if ((latitudeRad === 0 && longitudeRad === 0) || !Number.isFinite(latitudeRad + longitudeRad)) return undefined;
  return { latitudeRad, longitudeRad, altitudeM: 0 };
}

export interface InForce {
  mission: readonly QuadWaypoint[];
  // The waypoint the core flies next, as its output has it; -1 for an empty mission not flown yet.
  next: number;
  target: QuadTarget;
}

// The mission and the target at the shown sample. Hovered, what had been applied by that tick; at the
// latest, everything so far, which a paused run may have added since its last sample.
export function inForce(run: Pick<MapRun, 'samples' | 'events' | 'target' | 'mission' | 'clock'>, { index, hovered }: Shown): InForce {
  const { samples, events } = run;
  const shown = samples[index];
  const at = shown && run.clock ? run.clock.tickAt(shown.tS) : index;
  const tick = hovered ? at : Infinity;
  const edit = lastBy(events, 'mission', tick);
  const mission = edit?.event.waypoints ?? run.mission;
  const target = lastBy(events, 'setpoint', tick)?.event.target ?? run.target;
  // The shown sample's index is into the mission it flew. One loaded since (at the latest, an edit
  // with no sample yet) starts where its event says, at most at its last waypoint, as the core's
  // mission_load clamps it.
  const loaded = edit === undefined || edit.tick <= at;
  const start = Math.min(edit?.event.current ?? 0, mission.length - 1);
  return { mission, next: shown && loaded ? shown.output.missionIndex : start, target };
}

// Where POSITION or MISSION flies, as `points` place the mission; null in the other modes, and for a
// target a log does not place whole.
function flownTo<P>({ target, next }: InForce, points: readonly P[], place: (target: QuadTarget) => P): P | null {
  if (target.mode === FLIGHT_MODE_POSITION) return Number.isFinite(target.latitudeRad + target.longitudeRad + target.altitudeM) ? place(target) : null;
  if (target.mode === FLIGHT_MODE_MISSION) return points[next] ?? null;
  return null;
}

export function shownOverlays(run: MapRun, shown: Shown): Omit<MapOverlays, 'track' | 'fixes' | 'editable'> {
  const { origin } = run;
  const { lngLat, fromNed } = placer(origin);
  const force = inForce(run, shown);

  const pose = poseAt(run.samples, shown.index, run.initial);
  const output = run.samples[shown.index]?.output;
  const home = output && homeOf(output);
  const waypoints = force.mission.map((w, i) => ({ at: lngLat(w.latitudeRad, w.longitudeRad), altitudeM: w.altitudeM, next: i === force.next }));
  const targetAt = flownTo(
    force,
    waypoints.map((w) => w.at),
    (t) => lngLat(t.latitudeRad, t.longitudeRad),
  );

  return {
    vehicle: { at: fromNed(origin, pose.positionM), headingDeg: headingDeg(pose) },
    estimate: home && output && posed(output) ? fromNed(home, output.positionM) : null,
    home: home ? lngLat(home.latitudeRad, home.longitudeRad) : null,
    waypoints,
    route: waypoints.map((w) => w.at),
    target: targetAt,
  };
}

// The same for the 3D view, in world NED from the origin. Altitudes are above home, which is at the
// start's: the core takes its barometer reference there.
export function sceneNavigation(run: MapRun, shown: Shown): SceneNavigation {
  const { origin, initial } = run;
  const ned = ({ latitudeRad, longitudeRad, altitudeM }: Place & { altitudeM: number }): Vec3 => {
    const { x, y } = nedFromGeodetic(origin, { latitudeRad, longitudeRad, altitudeM: origin.altitudeM });
    return { x, y, z: initial.positionM.z - altitudeM };
  };
  const force = inForce(run, shown);
  const waypoints = force.mission.map(ned);
  return { waypoints, target: flownTo(force, waypoints, ned) };
}

// A point picked on the map, its longitude wrapped back into one turn.
export const placeAt = ([lng, lat]: LngLat): Place => ({ latitudeRad: lat / DEG, longitudeRad: wrapAngle(lng / DEG) });

export interface MissionEdit {
  waypoints: QuadWaypoint[];
  // The waypoint to fly next once it loads.
  current: number;
}

// The first waypoint of a new mission; each later one starts at the altitude of the one before.
export const NEW_WAYPOINT_ALTITUDE_M = 5;

// Each edit keeps the waypoint flown next: a removal before it moves it down a place, a removal of it
// hands on to the one after, or to the new last. The sim takes an index into the list, or 0 for an
// empty one.
const edited = (waypoints: QuadWaypoint[], current: number): MissionEdit => ({
  waypoints,
  current: Math.max(0, Math.min(current, waypoints.length - 1)),
});

export function addWaypoint({ mission, next }: InForce, place: Place): MissionEdit {
  const altitudeM = mission.at(-1)?.altitudeM ?? NEW_WAYPOINT_ALTITUDE_M;
  return edited([...mission, { ...place, altitudeM }], next);
}

export function moveWaypoint({ mission, next }: InForce, index: number, place: Place): MissionEdit {
  return edited(
    mission.map((w, i) => (i === index ? { ...w, ...place } : w)),
    next,
  );
}

export function removeWaypoint({ mission, next }: InForce, index: number): MissionEdit {
  return edited(
    mission.filter((_, i) => i !== index),
    index < next ? next - 1 : next,
  );
}

// Reset keeps the mission as the run left it, flown from its first waypoint as a new run flies one.
export function keepMission(live: { mission: readonly QuadWaypoint[] }, scenario: readonly QuadWaypoint[]): QuadEventAt[] {
  return sameValues(live.mission, scenario) ? [] : [{ tick: 0, event: { kind: 'mission', waypoints: [...live.mission], current: 0 } }];
}

// The origin and the scenario's waypoints.
export function initialBounds(origin: Geodetic, mission: readonly QuadWaypoint[]): [LngLat, LngLat] {
  const { lngLat } = placer(origin);
  const points = [lngLat(origin.latitudeRad, origin.longitudeRad), ...mission.map((w) => lngLat(w.latitudeRad, w.longitudeRad))];
  const lngs = points.map((p) => p[0]);
  const lats = points.map((p) => p[1]);
  return [
    [Math.min(...lngs), Math.min(...lats)],
    [Math.max(...lngs), Math.max(...lats)],
  ];
}

const hemisphere = (value: number, positive: string, negative: string) => `${Math.abs(value).toFixed(6)}° ${value < 0 ? negative : positive}`;

// Six decimals of a degree are about 0.1 m.
export function formatLngLat([lng, lat]: LngLat): string {
  const wrapped = wrapAngle(lng / DEG) * DEG;
  return `${hemisphere(lat, 'N', 'S')}, ${hemisphere(wrapped, 'E', 'W')}`;
}
