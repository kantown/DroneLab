// @vitest-environment happy-dom
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import type { LngLat, MapColors, MapOverlays, MapSurfaceOptions } from '../src/map';

// MapLibre as far as the surface uses it: a map that records what it is given and fires the events a
// test asks for, and markers that record where they are.
const fakes = vi.hoisted(() => {
  type Handler = (event: unknown) => void;
  const maps: FakeMap[] = [];
  const markers: FakeMarker[] = [];
  let fail: Error | null = null;

  class FakeMap {
    handlers = new Map<string, Handler[]>();
    sources = new Map<string, { spec: unknown; setData: ReturnType<typeof vi.fn> }>();
    layers: { id: string; paint: Record<string, unknown> }[] = [];
    // A new style takes the sources and layers added to the old one with it.
    setStyle = vi.fn(() => {
      this.sources.clear();
      this.layers = [];
    });
    resize = vi.fn();
    fitBounds = vi.fn();
    remove = vi.fn();
    constructor(readonly options: Record<string, unknown>) {
      if (fail) throw fail;
      maps.push(this);
    }
    on(type: string, handler: Handler) {
      this.handlers.set(type, [...(this.handlers.get(type) ?? []), handler]);
      return this;
    }
    fire(type: string, event?: unknown) {
      for (const handler of this.handlers.get(type) ?? []) handler(event);
    }
    addSource(id: string, spec: unknown) {
      this.sources.set(id, { spec, setData: vi.fn() });
    }
    getSource(id: string) {
      return this.sources.get(id);
    }
    addLayer(layer: { id: string; paint: Record<string, unknown> }) {
      this.layers.push(layer);
    }
  }

  class FakeMarker {
    lngLat: [number, number] | undefined;
    rotation = 0;
    draggable = false;
    handlers = new Map<string, Handler>();
    addTo = vi.fn(() => this);
    remove = vi.fn(() => this);
    constructor(readonly options: { element: HTMLElement; rotationAlignment: string }) {
      markers.push(this);
    }
    on(type: string, handler: Handler) {
      this.handlers.set(type, handler);
      return this;
    }
    // As MapLibre drags it: the pointer moves the marker, and the drop reads where the marker is.
    grab() {
      this.handlers.get('dragstart')?.({});
    }
    move(at: [number, number]) {
      this.lngLat = at;
    }
    release() {
      this.handlers.get('dragend')?.({});
    }
    drop(at: [number, number]) {
      this.grab();
      this.move(at);
      this.release();
    }
    getLngLat() {
      const [lng, lat] = this.lngLat!;
      return { lng, lat };
    }
    setDraggable(on: boolean) {
      this.draggable = on;
      return this;
    }
    setLngLat(at: [number, number]) {
      this.lngLat = at;
      return this;
    }
    setRotation(deg: number) {
      this.rotation = deg;
      return this;
    }
    getElement() {
      return this.options.element;
    }
  }

  return {
    maps,
    markers,
    failWith(error: Error | null) {
      fail = error;
    },
    module: { Map: FakeMap, Marker: FakeMarker, setWorkerUrl: vi.fn<(url: string) => void>() },
  };
});

vi.mock('maplibre-gl', () => fakes.module);

const { maplibreSurface } = await import('../src/mapSurface');
// Taken now: each test starts with the mocks' calls cleared.
const workerUrls = fakes.module.setWorkerUrl.mock.calls.map(([url]) => url);

const colors: MapColors = { truth: '#000001', fix: '#000002', route: '#000003', page: '#000004', surface: '#000005' };
const onError = vi.fn();
const onClick = vi.fn();
const onWaypointMoved = vi.fn();
const options = (dark = false): MapSurfaceOptions => ({
  bounds: [
    [1, 2],
    [3, 4],
  ],
  theme: { dark, colors },
  onError,
  onClick,
  onWaypointMoved,
});

const overlays = (change: Partial<MapOverlays> = {}): MapOverlays => ({
  track: [
    [1, 2],
    [1.1, 2.1],
  ],
  fixes: [[1.2, 2.2]],
  vehicle: { at: [1.3, 2.3], headingDeg: 45 },
  estimate: [1.4, 2.4],
  home: [1.5, 2.5],
  waypoints: [
    { at: [1.6, 2.6], altitudeM: 5, next: false },
    { at: [1.7, 2.7], altitudeM: 12.25, next: true },
  ],
  route: [
    [1.6, 2.6],
    [1.7, 2.7],
  ],
  target: [1.7, 2.7],
  editable: true,
  ...change,
});

let container: HTMLElement;
const map = () => fakes.maps.at(-1)!;
const marker = (className: string) => fakes.markers.filter((m) => m.getElement().className.split(' ').includes(className));
const data = (source: string) => map().sources.get(source)?.setData.mock.lastCall?.[0];

beforeEach(() => {
  container = document.createElement('div');
  fakes.maps.length = 0;
  fakes.markers.length = 0;
  fakes.failWith(null);
});

afterEach(() => {
  vi.restoreAllMocks();
  onClick.mockClear();
  onWaypointMoved.mockClear();
});

it('points MapLibre at its worker as Vite serves it', () => {
  expect(workerUrls).toEqual([expect.stringMatching(/\/maplibre-gl\/dist\/maplibre-gl-worker\.mjs$/)]);
});

it('starts a map in the container on OpenFreeMap’s liberty style, framed, without its own attribution or resize tracking', () => {
  maplibreSurface(container, options());
  expect(map().options).toEqual({
    container,
    style: 'https://tiles.openfreemap.org/styles/liberty',
    bounds: [
      [1, 2],
      [3, 4],
    ],
    fitBoundsOptions: { padding: 48, maxZoom: 18 },
    attributionControl: false,
    trackResize: false,
  });
});

it('starts on OpenFreeMap’s dark style in dark mode', () => {
  maplibreSurface(container, options(true));
  expect(map().options.style).toBe('https://tiles.openfreemap.org/styles/dark');
});

it('says WebGL 2 is not available when MapLibre cannot get it, and passes any other failure on', () => {
  const gpu = Object.assign(new Error('WebGL2 is required to display this map. We are sorry, …'), { name: 'GPUInitializationError' });
  fakes.failWith(gpu);
  expect(() => maplibreSurface(container, options())).toThrow(new Error('WebGL 2 is not available'));
  const other = new Error('container not found');
  fakes.failWith(other);
  expect(() => maplibreSurface(container, options())).toThrow(other);
});

describe('once the style loads', () => {
  it('adds the route, the track, a compared run’s track and the fixes in the theme’s colours, and fills them from the last draw', () => {
    const surface = maplibreSurface(container, options());
    const trackB: LngLat[] = [
      [1.1, 2.0],
      [1.2, 2.1],
    ];
    surface.draw(overlays({ trackB }));
    map().fire('style.load');
    expect([...map().sources.keys()]).toEqual(['route', 'fixes', 'track-b', 'track']);
    expect(map().layers.map((l) => [l.id, l.paint])).toEqual([
      ['route', { 'line-color': '#000003', 'line-width': 2, 'line-dasharray': [2, 2] }],
      ['fixes', { 'circle-radius': 2.5, 'circle-color': '#000002', 'circle-stroke-color': '#000005', 'circle-stroke-width': 1 }],
      ['track-b', { 'line-color': '#000001', 'line-width': 2, 'line-dasharray': [1, 2] }],
      ['track', { 'line-color': '#000001', 'line-width': 2 }],
    ]);
    expect(data('track')).toEqual({ type: 'Feature', properties: {}, geometry: { type: 'LineString', coordinates: overlays().track } });
    expect(data('track-b')).toEqual({ type: 'Feature', properties: {}, geometry: { type: 'LineString', coordinates: trackB } });
    expect(data('route')).toEqual({ type: 'Feature', properties: {}, geometry: { type: 'LineString', coordinates: overlays().route } });
    expect(data('fixes')).toEqual({ type: 'Feature', properties: {}, geometry: { type: 'MultiPoint', coordinates: [[1.2, 2.2]] } });
  });

  it('draws the lines at each draw, a line of fewer than two points as nothing', () => {
    const surface = maplibreSurface(container, options());
    map().fire('style.load');
    expect(data('track')).toBeUndefined();
    surface.draw(overlays({ track: [[1, 2]], route: [] }));
    expect(data('track')).toEqual({ type: 'FeatureCollection', features: [] });
    expect(data('route')).toEqual({ type: 'FeatureCollection', features: [] });
  });
});

describe('the markers', () => {
  it('stand at the true position turned to the heading, the estimate, home, the target and each numbered waypoint', () => {
    const surface = maplibreSurface(container, options());
    surface.draw(overlays());
    const [vehicle] = marker('map-vehicle');
    expect(vehicle).toMatchObject({ lngLat: [1.3, 2.3], rotation: 45, options: { rotationAlignment: 'map' } });
    expect(marker('map-estimate')[0]).toMatchObject({ lngLat: [1.4, 2.4], options: { rotationAlignment: 'auto' } });
    expect(marker('map-home')[0]?.lngLat).toEqual([1.5, 2.5]);
    expect(marker('map-target')[0]?.lngLat).toEqual([1.7, 2.7]);
    const waypoints = marker('map-waypoint');
    expect(waypoints.map((m) => [m.lngLat, m.getElement().textContent, m.getElement().title, m.getElement().classList.contains('next')])).toEqual([
      [[1.6, 2.6], '1', 'Waypoint 1, 5.0 m above home', false],
      [[1.7, 2.7], '2', 'Waypoint 2, 12.3 m above home, flown next', true],
    ]);
    expect(fakes.markers.map((m) => m.addTo.mock.calls)).toEqual(fakes.markers.map(() => [[map()]]));
  });

  it('join the map once, however often they move, and leave it when there is nothing to mark', () => {
    const surface = maplibreSurface(container, options());
    surface.draw(overlays());
    surface.draw(overlays({ vehicle: { at: [1.31, 2.31], headingDeg: 50 } }));
    const [vehicle] = marker('map-vehicle');
    expect(vehicle).toMatchObject({ lngLat: [1.31, 2.31], rotation: 50 });
    expect(vehicle?.addTo).toHaveBeenCalledOnce();

    surface.draw(overlays({ estimate: null, home: null, target: null }));
    for (const name of ['map-estimate', 'map-home', 'map-target']) expect(marker(name)[0]?.remove).toHaveBeenCalledOnce();
    surface.draw(overlays());
    for (const name of ['map-estimate', 'map-home', 'map-target']) expect(marker(name)[0]?.addTo).toHaveBeenCalledTimes(2);
  });

  it('hand the next mark on from one waypoint to another', () => {
    const surface = maplibreSurface(container, options());
    surface.draw(overlays());
    surface.draw(
      overlays({
        waypoints: [
          { at: [1.6, 2.6], altitudeM: 5, next: true },
          { at: [1.7, 2.7], altitudeM: 12.25, next: false },
        ],
      }),
    );
    expect(marker('map-waypoint').map((m) => [m.getElement().classList.contains('next'), m.getElement().title])).toEqual([
      [true, 'Waypoint 1, 5.0 m above home, flown next'],
      [false, 'Waypoint 2, 12.3 m above home'],
    ]);
  });

  it('follow the mission as it grows and shrinks', () => {
    const surface = maplibreSurface(container, options());
    surface.draw(overlays());
    const [first, second] = marker('map-waypoint');
    surface.draw(overlays({ waypoints: [{ at: [1.8, 2.8], altitudeM: 7, next: false }] }));
    expect(first).toMatchObject({ lngLat: [1.8, 2.8] });
    expect(first?.getElement().title).toBe('Waypoint 1, 7.0 m above home');
    expect(second?.remove).toHaveBeenCalledOnce();

    surface.draw(overlays());
    const now = marker('map-waypoint');
    expect(now).toHaveLength(3);
    expect(now[2]).toMatchObject({ lngLat: [1.7, 2.7] });
    expect(now[2]?.getElement().classList.contains('next')).toBe(true);
    expect(first?.getElement().classList.contains('next')).toBe(false);
  });
});

describe('editing', () => {
  it('lets the waypoints be dragged only while the run takes edits', () => {
    const surface = maplibreSurface(container, options());
    surface.draw(overlays());
    expect(marker('map-waypoint').map((m) => m.draggable)).toEqual([true, true]);
    surface.draw(overlays({ editable: false }));
    expect(marker('map-waypoint').map((m) => m.draggable)).toEqual([false, false]);
    expect(marker('map-vehicle')[0]?.draggable).toBe(false);
  });

  it('reports where a waypoint was dropped, and puts it back until a draw moves it there', () => {
    const surface = maplibreSurface(container, options());
    surface.draw(overlays());
    const second = marker('map-waypoint')[1]!;
    second.drop([1.75, 2.75]);
    expect(onWaypointMoved).toHaveBeenCalledExactlyOnceWith(1, [1.75, 2.75]);
    expect(second.lngLat).toEqual([1.7, 2.7]);

    surface.draw(overlays({ waypoints: [{ at: [1.8, 2.8], altitudeM: 7, next: false }] }));
    marker('map-waypoint')[0]!.drop([1.9, 2.9]);
    expect(onWaypointMoved).toHaveBeenLastCalledWith(0, [1.9, 2.9]);
    expect(marker('map-waypoint')[0]?.lngLat).toEqual([1.8, 2.8]);
  });

  it('leaves a waypoint being dragged where the pointer has it through a draw, so the drop’s place wins', () => {
    const surface = maplibreSurface(container, options());
    surface.draw(overlays());
    const second = marker('map-waypoint')[1]!;
    second.grab();
    second.move([1.75, 2.75]);
    // The run plays on.
    surface.draw(overlays());
    expect(second.lngLat).toEqual([1.75, 2.75]);
    second.release();
    expect(onWaypointMoved).toHaveBeenCalledExactlyOnceWith(1, [1.75, 2.75]);
    expect(second.lngLat).toEqual([1.7, 2.7]);

    // Dropped, it is drawn where the run has it again.
    surface.draw(overlays({ waypoints: [{ at: [1.6, 2.6], altitudeM: 5, next: false }, { at: [1.8, 2.8], altitudeM: 5, next: true }] }));
    expect(second.lngLat).toEqual([1.8, 2.8]);
  });

  it('reports a click on the map, but not one on a marker', () => {
    const surface = maplibreSurface(container, options());
    surface.draw(overlays());
    const canvas = document.createElement('canvas');
    map().fire('click', { lngLat: { lng: 1.25, lat: 2.5 }, originalEvent: { target: canvas } });
    expect(onClick).toHaveBeenCalledExactlyOnceWith([1.25, 2.5]);

    const holder = document.createElement('div');
    holder.className = 'maplibregl-marker';
    const label = document.createElement('span');
    holder.append(label);
    map().fire('click', { lngLat: { lng: 1, lat: 2 }, originalEvent: { target: label } });
    map().fire('click', { lngLat: { lng: 1, lat: 2 }, originalEvent: { target: holder } });
    map().fire('click', { lngLat: { lng: 3, lat: 4 }, originalEvent: { target: null } });
    expect(onClick.mock.calls).toEqual([[[1.25, 2.5]], [[3, 4]]]);
  });
});

describe('when something fails to load', () => {
  it('reports it, and without a style draws the overlays on a blank one in the page’s colour', () => {
    const surface = maplibreSurface(container, options());
    surface.draw(overlays());
    map().fire('error', { error: { message: 'Failed to fetch' } });
    expect(onError).toHaveBeenCalledWith('Failed to fetch');
    expect(map().setStyle).toHaveBeenCalledWith(
      { version: 8, sources: {}, layers: [{ id: 'background', type: 'background', paint: { 'background-color': '#000004' } }] },
      { diff: false },
    );
    map().fire('style.load');
    expect(data('track')).toBeDefined();
  });

  it('keeps the style it has when a tile fails after it loaded', () => {
    maplibreSurface(container, options());
    map().fire('style.load');
    map().fire('error', { error: { message: 'tile 404' } });
    expect(onError).toHaveBeenCalledWith('tile 404');
    expect(map().setStyle).not.toHaveBeenCalled();
  });
});

describe('a new colour scheme', () => {
  it('loads the style for it, and adds the overlays to it in the new colours', () => {
    const surface = maplibreSurface(container, options());
    map().fire('style.load');
    surface.draw(overlays());
    const darkColors = { ...colors, truth: '#00000a', route: '#00000b' };
    surface.restyle({ dark: true, colors: darkColors });
    expect(map().setStyle).toHaveBeenCalledWith('https://tiles.openfreemap.org/styles/dark', { diff: false });
    // Until it loads there are no lines to draw on, and a failure falls back to the blank style.
    surface.draw(overlays());
    map().fire('error', { error: { message: 'offline' } });
    expect(map().setStyle).toHaveBeenLastCalledWith(expect.objectContaining({ version: 8 }), { diff: false });

    map().fire('style.load');
    expect(map().layers.find((l) => l.id === 'track')?.paint['line-color']).toBe('#00000a');
    expect(map().layers.find((l) => l.id === 'route')?.paint['line-color']).toBe('#00000b');
    expect(data('track')).toBeDefined();
  });

  it('goes back to liberty in light mode', () => {
    const surface = maplibreSurface(container, options(true));
    surface.restyle({ dark: false, colors });
    expect(map().setStyle).toHaveBeenCalledWith('https://tiles.openfreemap.org/styles/liberty', { diff: false });
  });
});

const sized = (width: number) => Object.defineProperty(container, 'clientWidth', { configurable: true, value: width });

it('fits a map started hidden to its bounds at the first resize that gives it a size, and only then', () => {
  sized(0);
  const surface = maplibreSurface(container, options());
  surface.resize();
  expect(map().fitBounds).not.toHaveBeenCalled();
  sized(600);
  surface.resize();
  surface.resize();
  expect(map().fitBounds.mock.calls).toEqual([[options().bounds, { padding: 48, maxZoom: 18, animate: false }]]);
});

it('leaves a map started with a size where the user moves it when it resizes', () => {
  sized(600);
  const surface = maplibreSurface(container, options());
  surface.resize();
  expect(map().fitBounds).not.toHaveBeenCalled();
});

it('resizes the map, and on dispose takes the markers off and removes it', () => {
  const surface = maplibreSurface(container, options());
  surface.draw(overlays());
  surface.resize();
  expect(map().resize).toHaveBeenCalledOnce();
  surface.dispose();
  expect(fakes.markers.every((m) => m.remove.mock.calls.length > 0)).toBe(true);
  expect(map().remove).toHaveBeenCalledOnce();
});
