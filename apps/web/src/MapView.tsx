import { FLIGHT_MISSION_CAPACITY } from '@dronelab/flight-wasm';
import type { Geodetic } from '@dronelab/physics';
import type { Place, QuadEvent, QuadEventAt, QuadInitial, QuadSample, QuadTarget, QuadWaypoint } from '@dronelab/scenarios';
import type { Tracks } from '@dronelab/telemetry';
import { useEffect, useId, useMemo, useRef, useState } from 'react';
import { createPortal } from 'react-dom';

import {
  addWaypoint,
  comparedLines,
  formatLngLat,
  inForce,
  initialBounds,
  moveWaypoint,
  placeAt,
  posed,
  removeWaypoint,
  runLines,
  shownOverlays,
  shownSample,
  type CreateMapSurface,
  type LngLat,
  type MapSurface,
  type MapTheme,
} from './map';
import { maplibreSurface } from './mapSurface';
import { flyHere } from './modes';
import type { TickClock } from './tickClock';
import './map.css';
import './pid.css';
import './view.css';

const DEG = 180 / Math.PI;
const NO_WAYPOINTS: readonly QuadWaypoint[] = [];

type Tool = 'waypoint' | 'fly' | 'start';

const TOOLS: readonly { tool: Tool; label: string; hint: string }[] = [
  { tool: 'waypoint', label: 'Add a waypoint', hint: 'A click adds a waypoint at the end, at the altitude of the last; a waypoint dragged moves.' },
  {
    tool: 'fly',
    label: 'Fly here',
    hint: 'A click flies there in Position mode: from another mode at the altitude and heading the core estimates, in Position at those it was given.',
  },
  {
    tool: 'start',
    label: 'Start here',
    hint: 'A click starts a new run there, in the field and declination of that place, the scenario’s waypoints moved with it.',
  },
];

const css = (el: Element, name: string, fallback: string) => getComputedStyle(el).getPropertyValue(name).trim() || fallback;

function mapTheme(el: Element): MapTheme {
  return {
    dark: window.matchMedia?.('(prefers-color-scheme: dark)').matches ?? false,
    colors: {
      truth: css(el, '--quad-slot-1', '#2a78d6'),
      fix: css(el, '--quad-slot-4', '#eda100'),
      route: css(el, '--text-secondary', '#52514e'),
      page: css(el, '--page', '#f9f9f7'),
      surface: css(el, '--surface', '#fcfcfb'),
    },
  };
}

export interface MapViewProps {
  samples: readonly QuadSample[];
  events: readonly QuadEventAt[];
  hoverS: number | null;
  controlDtS: number;
  origin: Geodetic;
  initial: QuadInitial;
  target: QuadTarget;
  mission?: readonly QuadWaypoint[];
  // Undefined while the run takes no edits: once it is over, and in a replay.
  onApply?(event: QuadEvent): void;
  // Undefined in a replay, which starts where it was recorded.
  onStartAt?(place: Place): void;
  // Where the tools for a click on the map and the waypoint list go, if not under the map.
  toolsIn?: Element | null;
  // What the samples' positions are: a log without truth gives the estimate in their place.
  track?: 'truth' | 'estimate';
  // False for a run nothing can edit, a log: no tools at all, not even disabled ones.
  tools?: boolean;
  // A log's; see MapRun.
  clock?: TickClock;
  // While a run B is compared: the two tracks the comparison returns, in place of the run's own.
  compare?: { tracks: Tracks; name: string };
  createSurface?: CreateMapSurface;
}

export function MapView({
  samples,
  events,
  hoverS,
  controlDtS,
  origin,
  initial,
  target,
  mission = NO_WAYPOINTS,
  onApply,
  onStartAt,
  toolsIn,
  track = 'truth',
  tools: showTools = true,
  clock,
  compare,
  createSurface = maplibreSurface,
}: MapViewProps) {
  const id = useId();
  const container = useRef<HTMLDivElement>(null);
  const [surface, setSurface] = useState<MapSurface | null>(null);
  // In the commit that replaces a map, the draw effect still sees the old one in state; only the one
  // here may draw.
  const live = useRef<MapSurface | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [tileError, setTileError] = useState<string | null>(null);
  const [tool, setTool] = useState<Tool>('waypoint');
  // Why the last Start here started nothing: a place the scenario cannot be moved to.
  const [startProblem, setStartProblem] = useState<string | null>(null);
  // The map is not started again for new handlers, so it calls whatever these are now.
  const actions = useRef<{ click(at: LngLat): void; moved(index: number, at: LngLat): void }>({ click() {}, moved() {} });

  useEffect(() => {
    const el = container.current;
    if (!el) return;
    let created: MapSurface;
    try {
      created = createSurface(el, {
        bounds: initialBounds(origin, mission),
        theme: mapTheme(el),
        onError: setTileError,
        onClick: (at) => actions.current.click(at),
        onWaypointMoved: (index, at) => actions.current.moved(index, at),
      });
    } catch (e) {
      setError(e instanceof Error ? e.message : String(e));
      return;
    }
    setError(null);
    setTileError(null);
    const observer = new ResizeObserver(() => created.resize());
    observer.observe(el);
    const scheme = window.matchMedia?.('(prefers-color-scheme: dark)');
    const restyle = () => created.restyle(mapTheme(el));
    scheme?.addEventListener('change', restyle);
    live.current = created;
    setSurface(created);
    return () => {
      live.current = null;
      observer.disconnect();
      scheme?.removeEventListener('change', restyle);
      created.dispose();
    };
  }, [createSurface, origin, mission]);

  const shown = useMemo(() => shownSample(samples, hoverS), [samples, hoverS]);
  const own = useMemo(() => runLines(samples, controlDtS, origin), [samples, controlDtS, origin]);
  const lines = useMemo(() => (compare ? { ...own, ...comparedLines(compare.tracks, controlDtS, origin) } : own), [own, compare, controlDtS, origin]);
  const marks = useMemo(
    () => shownOverlays({ samples, events, origin, initial, target, mission, clock }, shown),
    [samples, events, origin, initial, target, mission, clock, shown],
  );

  // Dragging a hovered mission would edit one no longer in force.
  const editable = onApply !== undefined && !shown.hovered;
  useEffect(() => {
    if (surface && surface === live.current) surface.draw({ ...lines, ...marks, editable });
  }, [surface, lines, marks, editable]);

  // What an edit changes: the mission and target as they are now, whatever is hovered.
  const latest = useMemo(
    () => inForce({ samples, events, target, mission }, { index: samples.length - 1, hovered: false }),
    [samples, events, target, mission],
  );
  const full = latest.mission.length >= FLIGHT_MISSION_CAPACITY;

  // apply() throws once the run is over, and a click can still land after the last tick.
  const edit = (event: QuadEvent) => {
    try {
      onApply?.(event);
    } catch {
      // The run ended after the last render; the next one takes the edits away.
    }
  };

  useEffect(() => {
    actions.current = {
      click(at) {
        const place = placeAt(at);
        if (tool === 'start') {
          try {
            onStartAt?.(place);
            setStartProblem(null);
          } catch (e) {
            setStartProblem(e instanceof Error ? e.message : String(e));
          }
        } else if (tool === 'fly') edit({ kind: 'setpoint', target: flyHere(latest.target, place, samples.at(-1)?.output) });
        else if (!full) edit({ kind: 'mission', ...addWaypoint(latest, place) });
      },
      moved(index, at) {
        edit({ kind: 'mission', ...moveWaypoint(latest, index, placeAt(at)) });
      },
    };
  });

  const sample = samples[shown.index];
  const readout = sample === undefined ? 'Before the first tick' : `${shown.hovered ? 'Hovered' : 'Latest'}: t = ${sample.tS.toFixed(3)} s`;

  const tools = (
    <>
      <fieldset className="gains choices map-tools">
        <legend>A click on the map</legend>
        {TOOLS.map((t) => (
          <label key={t.tool}>
            <input
              type="radio"
              name={`${id}-tool`}
              checked={tool === t.tool}
              disabled={t.tool === 'start' ? !onStartAt : !onApply}
              onChange={() => setTool(t.tool)}
            />
            {t.label}
          </label>
        ))}
      </fieldset>
      <p className="tuning-hint">
        {onApply
          ? TOOLS.find((t) => t.tool === tool)!.hint
          : onStartAt
            ? 'The run has ended: Reset to edit it, or start a new run elsewhere.'
            : 'A replay flies what was recorded.'}
        {onApply && full && ` The mission holds at most ${FLIGHT_MISSION_CAPACITY} waypoints.`}
      </p>
      {startProblem && (
        <p className="verdict" role="alert">
          <span className="icon critical" aria-hidden="true">
            ✗
          </span>
          The run cannot start there: {startProblem}
        </p>
      )}
      {latest.mission.length === 0 ? (
        <p className="tuning-hint">No waypoints.</p>
      ) : (
        <ol className="map-waypoints" aria-label="Waypoints">
          {latest.mission.map((w, i) => (
            <li key={i} className={i === latest.next ? 'next' : undefined}>
              <span>
                {formatLngLat([w.longitudeRad * DEG, w.latitudeRad * DEG])} · {w.altitudeM.toFixed(1)} m above home
                {i === latest.next && ' · flown next'}
              </span>
              <button
                type="button"
                className="restore-gains"
                aria-label={`Remove waypoint ${i + 1}`}
                disabled={!onApply}
                onClick={() => edit({ kind: 'mission', ...removeWaypoint(latest, i) })}
              >
                Remove
              </button>
            </li>
          ))}
        </ol>
      )}
    </>
  );

  return (
    <div className="map-view">
      <p className="pid-caption">The run on the map at the latest sample, or at the time a chart is hovered</p>
      <ul className="legend pid-legend">
        {compare ? (
          <>
            <li>
              <span className="key map-key-truth" />
              A: {compare.tracks.kind === 'truth' ? 'true track' : 'estimated track'}
            </li>
            <li>
              <span className="key map-key-truth-b" />
              B: {compare.tracks.kind === 'truth' ? 'true track' : 'estimated track'}, {compare.name}
            </li>
          </>
        ) : (
          <li>
            <span className="key map-key-truth" />
            {track === 'truth' ? 'True position and track' : 'Estimated position and track: the log has no truth'}
          </li>
        )}
        <li>
          <span className="key map-key-estimate" />
          Estimate
        </li>
        <li>
          <span className="key map-key-fix" />
          GPS fix
        </li>
        <li>
          <span className="key map-key-home" />
          Home
        </li>
        <li>
          <span className="key map-key-route" />
          Waypoints and route
        </li>
        <li>
          <span className="key map-key-target" />
          Target
        </li>
      </ul>
      {compare?.tracks.kind === 'estimate' && (
        <p className="tool-hint">Both tracks are estimates, placed from home: a comparison draws the truth only when both runs have it.</p>
      )}
      {/* MapLibre fills this element, so React puts nothing else in it. */}
      <div ref={container} className="map-stage" role="region" aria-label="Map" hidden={error !== null} />
      {error && <p className="subtitle">The map needs WebGL: {error}.</p>}
      {tileError && <p className="subtitle">The map tiles could not load: {tileError}.</p>}
      <div className="view-tools">
        <p className="view-readout">
          {readout} · {sample && !posed(sample) ? 'no data' : formatLngLat(marks.vehicle.at)}
        </p>
        {!error && (
          <p className="map-attribution">
            <a href="https://openfreemap.org" target="_blank" rel="noreferrer">
              OpenFreeMap
            </a>{' '}
            <a href="https://www.openmaptiles.org/" target="_blank" rel="noreferrer">
              © OpenMapTiles
            </a>{' '}
            Data from{' '}
            <a href="https://www.openstreetmap.org/copyright" target="_blank" rel="noreferrer">
              OpenStreetMap
            </a>
          </p>
        )}
      </div>
      {showTools && (toolsIn ? createPortal(tools, toolsIn) : tools)}
    </div>
  );
}
