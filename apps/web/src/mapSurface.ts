import { Map, Marker, setWorkerUrl, type GeoJSONSource, type StyleSpecification } from 'maplibre-gl';
import workerUrl from 'maplibre-gl/dist/maplibre-gl-worker.mjs?url';
import 'maplibre-gl/dist/maplibre-gl.css';

import type { CreateMapSurface, LngLat, MapColors, MapOverlays, MapTheme } from './map';

// Its own guess resolves next to the bundle, where Vite does not put it.
setWorkerUrl(workerUrl);

// A lone origin would otherwise zoom in as far as the map goes.
const FIT = { padding: 48, maxZoom: 18 };

const styleUrl = ({ dark }: MapTheme) => `https://tiles.openfreemap.org/styles/${dark ? 'dark' : 'liberty'}`;

type GeoJson = Parameters<GeoJSONSource['setData']>[0];

const EMPTY: GeoJson = { type: 'FeatureCollection', features: [] };

// A line needs two points.
const line = (coordinates: LngLat[]): GeoJson =>
  coordinates.length < 2 ? EMPTY : { type: 'Feature', properties: {}, geometry: { type: 'LineString', coordinates } };
const points = (coordinates: LngLat[]): GeoJson => ({ type: 'Feature', properties: {}, geometry: { type: 'MultiPoint', coordinates } });

// Without tiles the overlays still draw, on the page's colour.
const blankStyle = (colors: MapColors): StyleSpecification => ({
  version: 8,
  sources: {},
  layers: [{ id: 'background', type: 'background', paint: { 'background-color': colors.page } }],
});

function marker(className: string, title: string, rotates = false) {
  const element = document.createElement('div');
  element.className = className;
  element.title = title;
  return new Marker({ element, rotationAlignment: rotates ? 'map' : 'auto' });
}

export const maplibreSurface: CreateMapSurface = (container, { bounds, theme, onError, onClick, onWaypointMoved }) => {
  let map: Map;
  try {
    map = new Map({
      container,
      style: styleUrl(theme),
      bounds,
      fitBoundsOptions: FIT,
      // The view shows the attribution itself, and follows its own container's size.
      attributionControl: false,
      trackResize: false,
    });
  } catch (e) {
    // MapLibre's own message is a paragraph addressed to a visitor.
    if (e instanceof Error && e.name === 'GPUInitializationError') throw new Error('WebGL 2 is not available', { cause: e });
    throw e;
  }

  let colors = theme.colors;
  let styled = false;
  // Started hidden, as behind another tab, the map had no size to fit the bounds to; it fits them at
  // the first resize that gives it one.
  let unfitted = container.clientWidth > 0 ? null : bounds;
  let latest: MapOverlays | null = null;
  const vehicle = marker('map-vehicle', 'True position', true);
  const estimate = marker('map-estimate', 'Estimate');
  const home = marker('map-home', 'Home');
  const target = marker('map-target', 'Target');
  const waypoints: Marker[] = [];

  const setLines = ({ track, trackB = [], route, fixes }: MapOverlays) => {
    map.getSource<GeoJSONSource>('track')?.setData(line(track));
    map.getSource<GeoJSONSource>('track-b')?.setData(line(trackB));
    map.getSource<GeoJSONSource>('route')?.setData(line(route));
    map.getSource<GeoJSONSource>('fixes')?.setData(points(fixes));
  };

  map.on('style.load', () => {
    styled = true;
    // Bottom to top: the fixes scatter about the track and would hide it.
    for (const id of ['route', 'fixes', 'track-b', 'track']) map.addSource(id, { type: 'geojson', data: EMPTY });
    map.addLayer({ id: 'route', type: 'line', source: 'route', paint: { 'line-color': colors.route, 'line-width': 2, 'line-dasharray': [2, 2] } });
    map.addLayer({
      id: 'fixes',
      type: 'circle',
      source: 'fixes',
      paint: { 'circle-radius': 2.5, 'circle-color': colors.fix, 'circle-stroke-color': colors.surface, 'circle-stroke-width': 1 },
    });
    map.addLayer({
      id: 'track-b',
      type: 'line',
      source: 'track-b',
      paint: { 'line-color': colors.truth, 'line-width': 2, 'line-dasharray': [1, 2] },
    });
    map.addLayer({
      id: 'track',
      type: 'line',
      source: 'track',
      layout: { 'line-join': 'round', 'line-cap': 'round' },
      paint: { 'line-color': colors.truth, 'line-width': 2 },
    });
    if (latest) setLines(latest);
  });
  map.on('click', ({ lngLat, originalEvent }) => {
    // A click on a marker reaches the map too.
    if (originalEvent.target instanceof Element && originalEvent.target.closest('.maplibregl-marker')) return;
    onClick([lngLat.lng, lngLat.lat]);
  });
  map.on('error', ({ error }) => {
    onError(error.message);
    // A style that never loaded draws nothing, overlays included.
    if (!styled) map.setStyle(blankStyle(colors), { diff: false });
  });

  // A draw while the run plays would put a dragged marker back, and MapLibre's drop reads the place the
  // marker has: one being dragged stays where the pointer puts it.
  const dragged = new Set<Marker>();
  const waypointMarker = (index: number) => {
    const m = marker('map-waypoint', '');
    m.on('dragstart', () => dragged.add(m));
    m.on('dragend', () => {
      dragged.delete(m);
      const { lng, lat } = m.getLngLat();
      const drawn = latest?.waypoints[index]?.at;
      if (drawn) m.setLngLat(drawn);
      onWaypointMoved(index, [lng, lat]);
    });
    return m;
  };

  // Added once, not every draw: adding again takes the element out and back in, which ends a drag.
  const onMap = new Set<Marker>();
  const place = (m: Marker, at: LngLat | null) => {
    if (!at) {
      m.remove();
      onMap.delete(m);
      return;
    }
    if (!dragged.has(m)) m.setLngLat(at);
    if (!onMap.has(m)) {
      m.addTo(map);
      onMap.add(m);
    }
  };

  return {
    draw(overlays) {
      latest = overlays;
      // Until the style loads there are no sources, and the load sets them from the latest.
      setLines(overlays);
      place(vehicle.setRotation(overlays.vehicle.headingDeg), overlays.vehicle.at);
      place(estimate, overlays.estimate);
      place(home, overlays.home);
      place(target, overlays.target);
      overlays.waypoints.forEach((w, i) => {
        const m = (waypoints[i] ??= waypointMarker(i));
        m.setDraggable(overlays.editable);
        const element = m.getElement();
        element.textContent = String(i + 1);
        element.title = `Waypoint ${i + 1}, ${w.altitudeM.toFixed(1)} m above home${w.next ? ', flown next' : ''}`;
        element.classList.toggle('next', w.next);
        place(m, w.at);
      });
      for (const m of waypoints.splice(overlays.waypoints.length)) place(m, null);
    },
    resize() {
      map.resize();
      if (unfitted && container.clientWidth > 0) {
        map.fitBounds(unfitted, { ...FIT, animate: false });
        unfitted = null;
      }
    },
    restyle(next: MapTheme) {
      colors = next.colors;
      styled = false;
      map.setStyle(styleUrl(next), { diff: false });
    },
    dispose() {
      for (const m of [vehicle, estimate, home, target, ...waypoints]) m.remove();
      map.remove();
    },
  };
};
