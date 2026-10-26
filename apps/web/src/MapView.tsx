import type { Geodetic } from '@dronelab/physics';
import type { QuadEventAt, QuadInitial, QuadSample, QuadTarget, QuadWaypoint } from '@dronelab/scenarios';
import { useEffect, useMemo, useRef, useState } from 'react';

import { formatLngLat, initialBounds, runLines, shownOverlays, shownSample, type CreateMapSurface, type MapSurface, type MapTheme } from './map';
import { maplibreSurface } from './mapSurface';
import './map.css';
import './view.css';

const NO_WAYPOINTS: readonly QuadWaypoint[] = [];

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
  createSurface = maplibreSurface,
}: MapViewProps) {
  const container = useRef<HTMLDivElement>(null);
  const [surface, setSurface] = useState<MapSurface | null>(null);
  // In the commit that replaces a map, the draw effect still sees the old one in state; only the one
  // here may draw.
  const live = useRef<MapSurface | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [tileError, setTileError] = useState<string | null>(null);

  useEffect(() => {
    const el = container.current;
    if (!el) return;
    let created: MapSurface;
    try {
      created = createSurface(el, { bounds: initialBounds(origin, mission), theme: mapTheme(el), onError: setTileError });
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
  const lines = useMemo(() => runLines(samples, controlDtS, origin), [samples, controlDtS, origin]);
  const marks = useMemo(
    () => shownOverlays({ samples, events, origin, initial, target, mission }, shown),
    [samples, events, origin, initial, target, mission, shown],
  );

  useEffect(() => {
    if (surface && surface === live.current) surface.draw({ ...lines, ...marks });
  }, [surface, lines, marks]);

  const tS = samples[shown.index]?.tS;
  const readout = tS === undefined ? 'Before the first tick' : `${shown.hovered ? 'Hovered' : 'Latest'}: t = ${tS.toFixed(3)} s`;

  return (
    <div className="map-view">
      <p className="pid-caption">The run on the map at the latest sample, or at the time a chart is hovered</p>
      <ul className="legend pid-legend">
        <li>
          <span className="key map-key-truth" />
          True position and track
        </li>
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
      {/* MapLibre fills this element, so React puts nothing else in it. */}
      <div ref={container} className="map-stage" role="region" aria-label="Map" hidden={error !== null} />
      {error && <p className="subtitle">The map needs WebGL: {error}.</p>}
      {tileError && <p className="subtitle">The map tiles could not load: {tileError}.</p>}
      <div className="view-tools">
        <p className="view-readout">
          {readout} · {formatLngLat(marks.vehicle.at)}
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
    </div>
  );
}
