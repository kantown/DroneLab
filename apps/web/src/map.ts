import { FLIGHT_MODE_MISSION, FLIGHT_MODE_POSITION, SENSOR_FRESH_GPS } from '@dronelab/flight-wasm';
import { geodeticFromNed, wrapAngle, type Geodetic, type Vec3 } from '@dronelab/physics';
import type { QuadEventAt, QuadInitial, QuadSample, QuadTarget, QuadWaypoint } from '@dronelab/scenarios';

import { nearestIndex } from './chart';
import { headingDeg } from './heading';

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
  // The true positions, ten a second.
  track: LngLat[];
  fixes: LngLat[];
  vehicle: { at: LngLat; headingDeg: number };
  // Null until the core has a home.
  estimate: LngLat | null;
  home: LngLat | null;
  waypoints: MapWaypoint[];
  route: LngLat[];
  // Where POSITION or MISSION flies; null in the other modes.
  target: LngLat | null;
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

// What does not move with the hover: the whole run so far, as the 3D view draws its track.
export function runLines(samples: readonly QuadSample[], controlDtS: number, origin: Geodetic): Pick<MapOverlays, 'track' | 'fixes'> {
  const { lngLat, fromNed } = placer(origin);
  const every = Math.max(1, Math.round(TRACK_PERIOD_S / controlDtS));
  const track = samples.filter((_, i) => i % every === 0 || i === samples.length - 1).map((s) => fromNed(origin, s.positionM));
  const fixes = samples.filter((s) => s.sensors.fresh & SENSOR_FRESH_GPS).map(({ sensors: { gps } }) => lngLat(gps.latitudeRad, gps.longitudeRad));
  return { track, fixes };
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

export function shownOverlays(run: MapRun, { index, hovered }: Shown): Omit<MapOverlays, 'track' | 'fixes'> {
  const { samples, events, origin } = run;
  const { lngLat, fromNed } = placer(origin);
  const shown = samples[index];
  // Hovered, what had been applied by that tick; at the latest, everything so far, which a paused run
  // may have added since its last sample.
  const tick = hovered ? index : Infinity;
  const edit = lastBy(events, 'mission', tick);
  const mission = edit?.event.waypoints ?? run.mission;
  const target = lastBy(events, 'setpoint', tick)?.event.target ?? run.target;
  // The shown sample's index is into the mission it flew. One loaded since (at the latest, an edit
  // with no sample yet) starts where its event says, at most at its last waypoint, as the core's
  // mission_load clamps it.
  const loaded = edit === undefined || edit.tick <= index;
  const start = Math.min(edit?.event.current ?? 0, mission.length - 1);
  const next = shown && loaded ? shown.output.missionIndex : start;

  const pose = shown ?? run.initial;
  const output = shown?.output;
  // The core reports home as zero until it has one.
  const home: Geodetic | undefined =
    output && (output.homeLatitudeRad !== 0 || output.homeLongitudeRad !== 0)
      ? { latitudeRad: output.homeLatitudeRad, longitudeRad: output.homeLongitudeRad, altitudeM: 0 }
      : undefined;
  const waypoints = mission.map((w, i) => ({ at: lngLat(w.latitudeRad, w.longitudeRad), altitudeM: w.altitudeM, next: i === next }));

  let targetAt: LngLat | null = null;
  if (target.mode === FLIGHT_MODE_POSITION) targetAt = lngLat(target.latitudeRad, target.longitudeRad);
  else if (target.mode === FLIGHT_MODE_MISSION) targetAt = waypoints[next]?.at ?? null;

  return {
    vehicle: { at: fromNed(origin, pose.positionM), headingDeg: headingDeg(pose) },
    estimate: home && output ? fromNed(home, output.positionM) : null,
    home: home ? lngLat(home.latitudeRad, home.longitudeRad) : null,
    waypoints,
    route: waypoints.map((w) => w.at),
    target: targetAt,
  };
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
