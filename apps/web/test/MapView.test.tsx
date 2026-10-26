// @vitest-environment happy-dom
import { FLIGHT_MISSION_CAPACITY, FLIGHT_MODE_MISSION, FLIGHT_MODE_POSITION, SENSOR_FRESH_BARO, SENSOR_FRESH_GPS } from '@dronelab/flight-wasm';
import { geodeticFromNed, type Geodetic, type Vec3 } from '@dronelab/physics';
import { angleTarget, type Place, type QuadEventAt, type QuadInitial, type QuadSample, type QuadTarget, type QuadWaypoint } from '@dronelab/scenarios';
import { act, cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import { formatLngLat, type CreateMapSurface, type LngLat, type MapOverlays, type MapSurface, type MapSurfaceOptions } from '../src/map';
import { MapView, type MapViewProps } from '../src/MapView';
import { flyHere } from '../src/modes';
import { about, quadSample } from './quad-samples';

const DEG = 180 / Math.PI;
const CONTROL_DT_S = 0.05;
const origin: Geodetic = { latitudeRad: 0.9, longitudeRad: 0.3, altitudeM: 250 };
const HOME = { latitudeRad: 0.9 + 1e-6, longitudeRad: 0.3 - 2e-6 };
const initial: QuadInitial = { positionM: { x: 1, y: 2, z: -1 }, attitude: about('z', 10) };
const angle = angleTarget({ rollRad: 0, pitchRad: 0, yawRateRadS: 0, throttle: 0.5 });
const mission: QuadWaypoint[] = [
  { latitudeRad: 0.9 + 2e-6, longitudeRad: 0.3, altitudeM: 10 },
  { latitudeRad: 0.9 + 2e-6, longitudeRad: 0.3 + 3e-6, altitudeM: 15 },
];
const edited: QuadWaypoint[] = [
  { latitudeRad: 0.9 - 1e-6, longitudeRad: 0.3, altitudeM: 5 },
  { latitudeRad: 0.9 - 1e-6, longitudeRad: 0.3 - 1e-6, altitudeM: 6 },
  { latitudeRad: 0.9, longitudeRad: 0.3 - 1e-6, altitudeM: 7 },
];
const flyTo: QuadTarget = { ...angle, mode: FLIGHT_MODE_POSITION, latitudeRad: 0.9 + 5e-6, longitudeRad: 0.3 + 5e-6 };
const events: QuadEventAt[] = [
  { tick: 5, event: { kind: 'setpoint', target: flyTo } },
  // Its index differs from the one the core reports, which the samples carry.
  { tick: 7, event: { kind: 'mission', waypoints: edited, current: 0 } },
  { tick: 7, event: { kind: 'setpoint', target: { ...angle, mode: FLIGHT_MODE_MISSION } } },
];

const base = quadSample(0);
// Drifting 0.5 m north and 2 m east a tick, yawed 3 degrees more each tick. A GPS fix every fourth
// tick, the barometer's in between; home from tick 3; the second waypoint next from tick 6.
const run: QuadSample[] = Array.from({ length: 11 }, (_, k) =>
  quadSample(k * CONTROL_DT_S, {
    positionM: { x: 0.5 * k, y: 2 * k, z: -1 },
    attitude: about('z', 10 + 3 * k),
    sensors: {
      ...base.sensors,
      fresh: k % 4 === 0 ? SENSOR_FRESH_GPS : SENSOR_FRESH_BARO,
      gps: { latitudeRad: 0.9 + k * 1e-7, longitudeRad: 0.3 + k * 2e-7, velocityMS: { x: 0, y: 0, z: 0 } },
    },
    output: {
      ...base.output,
      positionM: { x: -k, y: k, z: -2 },
      homeLatitudeRad: k >= 3 ? HOME.latitudeRad : 0,
      homeLongitudeRad: k >= 3 ? HOME.longitudeRad : 0,
      missionIndex: k >= 6 ? 1 : 0,
    },
  }),
);

const lngLat = ({ latitudeRad, longitudeRad }: { latitudeRad: number; longitudeRad: number }): LngLat => [longitudeRad * DEG, latitudeRad * DEG];
const ned = (reference: Geodetic, positionM: Vec3) => lngLat(geodeticFromNed(reference, positionM));
const fromHome = (positionM: Vec3) => ned({ ...HOME, altitudeM: 0 }, positionM);
const waypoints = (list: QuadWaypoint[], next: number) => list.map((w, i) => ({ at: lngLat(w), altitudeM: w.altitudeM, next: i === next }));

let resized: (() => void) | undefined;
let observed: Element | undefined;
const disconnect = vi.fn();
let dark = false;
let schemeListeners: (() => void)[] = [];

interface Fake extends MapSurface {
  draw: ReturnType<typeof vi.fn<(overlays: MapOverlays) => void>>;
  resize: ReturnType<typeof vi.fn<() => void>>;
  restyle: ReturnType<typeof vi.fn<MapSurface['restyle']>>;
  dispose: ReturnType<typeof vi.fn<() => void>>;
}

// What every map was asked, in order: `draw 0`, `dispose 0`, `draw 1`...
let log: string[] = [];
function newFake(n: number): Fake {
  return {
    draw: vi.fn(() => void log.push(`draw ${n}`)),
    resize: vi.fn(),
    restyle: vi.fn(),
    dispose: vi.fn(() => void log.push(`dispose ${n}`)),
  };
}

// The latest map started.
let fake: Fake;
let fakes: Fake[] = [];
let started: { container: HTMLElement; options: MapSurfaceOptions }[] = [];
const createSurface: CreateMapSurface = (container, options) => {
  started.push({ container, options });
  fake = newFake(fakes.length);
  fakes.push(fake);
  return fake;
};

beforeEach(() => {
  log = [];
  fakes = [];
  fake = newFake(-1);
  started = [];
  vi.stubGlobal(
    'ResizeObserver',
    class {
      constructor(callback: () => void) {
        resized = callback;
      }
      observe(el: Element) {
        observed = el;
      }
      disconnect = disconnect;
    },
  );
  dark = false;
  schemeListeners = [];
  vi.stubGlobal('matchMedia', () => ({
    get matches() {
      return dark;
    },
    addEventListener: (_: string, listener: () => void) => schemeListeners.push(listener),
    removeEventListener: (_: string, listener: () => void) => (schemeListeners = schemeListeners.filter((l) => l !== listener)),
  }));
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  vi.restoreAllMocks();
  disconnect.mockClear();
  resized = undefined;
  observed = undefined;
});

const props = (change: Partial<MapViewProps> = {}): MapViewProps => ({
  samples: run,
  events,
  hoverS: null,
  controlDtS: CONTROL_DT_S,
  origin,
  initial,
  target: angle,
  mission,
  createSurface,
  ...change,
});

const drawn = () => fake.draw.mock.lastCall?.[0];
const readout = () => document.querySelector('.view-readout')?.textContent;
const stage = () => document.querySelector<HTMLElement>('.map-stage')!;

it('starts the map in an element of its own, framing the origin and the waypoints, in the page’s colours', () => {
  render(<MapView {...props()} />);
  expect(started).toHaveLength(1);
  const [{ container, options }] = started as [(typeof started)[number]];
  expect(container).toBe(screen.getByRole('region', { name: 'Map' }));
  expect(container.childNodes).toHaveLength(0);
  expect(options.bounds).toEqual([
    [0.3 * DEG, 0.9 * DEG],
    [(0.3 + 3e-6) * DEG, (0.9 + 2e-6) * DEG],
  ]);
  expect(options.theme).toEqual({
    dark: false,
    colors: { truth: '#2a78d6', fix: '#eda100', route: '#52514e', page: '#f9f9f7', surface: '#fcfcfb' },
  });
});

it('draws every overlay of the latest sample through the geodesy, with the events applied so far', () => {
  render(<MapView {...props()} />);
  expect(drawn()).toEqual({
    // Ten points a second: every other 0.05 s sample.
    track: [0, 2, 4, 6, 8, 10].map((k) => ned(origin, run[k]!.positionM)),
    fixes: [0, 4, 8].map((k) => lngLat(run[k]!.sensors.gps)),
    vehicle: { at: ned(origin, { x: 5, y: 20, z: -1 }), headingDeg: 40 },
    estimate: fromHome({ x: -10, y: 10, z: -2 }),
    home: lngLat(HOME),
    waypoints: waypoints(edited, 1),
    route: edited.map(lngLat),
    target: lngLat(edited[1]!),
    editable: false,
  });
  expect(readout()).toBe(`Latest: t = 0.500 s · ${formatLngLat(ned(origin, { x: 5, y: 20, z: -1 }))}`);
});

it('draws again on a new sample, the track ending at it', () => {
  const { rerender } = render(<MapView {...props({ samples: run.slice(0, 10) })} />);
  expect(drawn()?.track).toEqual([0, 2, 4, 6, 8, 9].map((k) => ned(origin, run[k]!.positionM)));
  const calls = fake.draw.mock.calls.length;

  rerender(<MapView {...props()} />);
  expect(fake.draw.mock.calls.length).toBe(calls + 1);
  expect(drawn()?.vehicle.at).toEqual(ned(origin, run[10]!.positionM));
});

it('draws the run at the hovered time, keeping its whole track, and the latest again when the hover ends', () => {
  const { rerender } = render(<MapView {...props()} />);
  const latest = drawn();

  rerender(<MapView {...props({ hoverS: 0.31 })} />);
  expect(drawn()).toEqual({
    ...latest,
    vehicle: { at: ned(origin, run[6]!.positionM), headingDeg: 28 },
    estimate: fromHome(run[6]!.output.positionM),
    // The mission edit at tick 7 is still to come; the POSITION setpoint at tick 5 has been applied.
    waypoints: waypoints(mission, 1),
    route: mission.map(lngLat),
    target: lngLat(flyTo),
  });
  expect(readout()).toBe(`Hovered: t = 0.300 s · ${formatLngLat(ned(origin, run[6]!.positionM))}`);

  // Applied at the start of tick 7, so its sample has it.
  rerender(<MapView {...props({ hoverS: 0.35 })} />);
  expect(drawn()).toMatchObject({ waypoints: waypoints(edited, 1), target: lngLat(edited[1]!) });

  // Before home, and in angle mode.
  rerender(<MapView {...props({ hoverS: 0.1 })} />);
  expect(drawn()).toMatchObject({ estimate: null, home: null, target: null, waypoints: waypoints(mission, 0) });

  rerender(<MapView {...props({ hoverS: null })} />);
  expect(drawn()).toEqual(latest);
});

it('shows the start before the first tick', () => {
  render(<MapView {...props({ samples: [], events: [] })} />);
  expect(drawn()).toEqual({
    track: [],
    fixes: [],
    vehicle: { at: ned(origin, initial.positionM), headingDeg: 10 },
    estimate: null,
    home: null,
    waypoints: waypoints(mission, 0),
    route: mission.map(lngLat),
    target: null,
    editable: false,
  });
  expect(readout()).toBe(`Before the first tick · ${formatLngLat(ned(origin, initial.positionM))}`);
});

describe('a mission loaded since the latest sample, as a paused run takes it', () => {
  const pending = (waypoints: QuadWaypoint[], current: number): QuadEventAt => ({ tick: 11, event: { kind: 'mission', waypoints, current } });

  it('is flown from where its event starts it, not from the index the sample had in the old one', () => {
    render(<MapView {...props({ events: [...events, pending(mission, 0)] })} />);
    expect(drawn()).toMatchObject({ waypoints: waypoints(mission, 0), target: lngLat(mission[0]!) });
  });

  it('starts at most at its last waypoint, as the core clamps it, and with none has no target', () => {
    const { rerender } = render(<MapView {...props({ events: [...events, pending([edited[2]!], 3)] })} />);
    expect(drawn()).toMatchObject({ waypoints: waypoints([edited[2]!], 0), target: lngLat(edited[2]!) });
    rerender(<MapView {...props({ events: [...events, pending([], 3)] })} />);
    expect(drawn()).toMatchObject({ waypoints: [], route: [], target: null });
  });

  it('before the first sample, starts where its event says', () => {
    const atStart: QuadEventAt[] = [
      { tick: 0, event: { kind: 'mission', waypoints: edited, current: 2 } },
      { tick: 0, event: { kind: 'setpoint', target: { ...angle, mode: FLIGHT_MODE_MISSION } } },
    ];
    render(<MapView {...props({ samples: [], events: atStart })} />);
    expect(drawn()).toMatchObject({ waypoints: waypoints(edited, 2), target: lngLat(edited[2]!) });
  });
});

it('flies the scenario’s target until a setpoint replaces it', () => {
  render(<MapView {...props({ events: [], target: flyTo })} />);
  expect(drawn()?.target).toEqual(lngLat(flyTo));
});

it('follows a resize of its element', () => {
  render(<MapView {...props()} />);
  expect(observed).toBe(stage());
  act(() => resized?.());
  expect(fake.resize).toHaveBeenCalledOnce();
});

it('restyles the map when the colour scheme changes', () => {
  render(<MapView {...props()} />);
  dark = true;
  vi.spyOn(window, 'getComputedStyle').mockReturnValue({
    getPropertyValue: (name: string) => (name === '--page' ? '#0d0d0d' : ''),
  } as CSSStyleDeclaration);
  act(() => schemeListeners.forEach((listener) => listener()));
  expect(fake.restyle).toHaveBeenCalledWith({
    dark: true,
    colors: { truth: '#2a78d6', fix: '#eda100', route: '#52514e', page: '#0d0d0d', surface: '#fcfcfb' },
  });
});

it('keeps one map for as long as the origin and the waypoints stay', () => {
  const { rerender } = render(<MapView {...props({ mission: undefined })} />);
  rerender(<MapView {...props({ mission: undefined, hoverS: 0.2 })} />);
  rerender(<MapView {...props({ mission: undefined })} />);
  expect(started).toHaveLength(1);
  expect(started[0]?.options.bounds).toEqual([lngLat(origin), lngLat(origin)]);
  expect(drawn()?.waypoints).toEqual(waypoints(edited, 1));
});

it('starts a new map, framed anew, for a scenario with other waypoints', () => {
  const { rerender } = render(<MapView {...props()} />);
  rerender(<MapView {...props({ mission: edited })} />);
  expect(started).toHaveLength(2);
  expect(started[1]?.options.bounds).toEqual([
    [(0.3 - 1e-6) * DEG, (0.9 - 1e-6) * DEG],
    [0.3 * DEG, 0.9 * DEG],
  ]);
});

it('starts in light colours where the colour scheme cannot be asked', () => {
  vi.stubGlobal('matchMedia', undefined);
  const { unmount } = render(<MapView {...props()} />);
  expect(started[0]?.options.theme.dark).toBe(false);
  unmount();
  expect(fake.dispose).toHaveBeenCalledOnce();
});

it('disposes the map and lets go of the observers on unmount', () => {
  const { unmount } = render(<MapView {...props()} />);
  unmount();
  expect(fake.dispose).toHaveBeenCalledOnce();
  expect(disconnect).toHaveBeenCalledOnce();
  expect(schemeListeners).toEqual([]);
});

it('says the map needs WebGL when it cannot start, and keeps the readout', () => {
  render(
    <MapView
      {...props({
        createSurface: () => {
          throw new Error('WebGL 2 is not available');
        },
      })}
    />,
  );
  expect(screen.getByText('The map needs WebGL: WebGL 2 is not available.')).toBeTruthy();
  expect(stage().hidden).toBe(true);
  expect(readout()).toMatch(/^Latest: t = 0\.500 s · /);
  expect(screen.queryByRole('link', { name: 'OpenFreeMap' })).toBeNull();
});

it('drops the WebGL message once a map starts', () => {
  const { rerender } = render(
    <MapView
      {...props({
        createSurface: () => {
          throw new Error('WebGL 2 is not available');
        },
      })}
    />,
  );
  rerender(<MapView {...props()} />);
  expect(screen.queryByText(/^The map needs WebGL/)).toBeNull();
  expect(stage().hidden).toBe(false);
});

it('says when the tiles fail, keeps drawing, and forgets it when a new map starts', () => {
  const { rerender } = render(<MapView {...props()} />);
  act(() => started[0]?.options.onError('Failed to fetch'));
  expect(screen.getByText('The map tiles could not load: Failed to fetch.')).toBeTruthy();
  expect(stage().hidden).toBe(false);
  rerender(<MapView {...props({ hoverS: 0.2 })} />);
  expect(drawn()?.vehicle.at).toEqual(ned(origin, run[4]!.positionM));

  rerender(<MapView {...props({ origin: { ...origin, longitudeRad: 0.31 } })} />);
  expect(started).toHaveLength(2);
  expect(fakes[0]?.dispose).toHaveBeenCalledOnce();
  expect(screen.queryByText(/^The map tiles could not load/)).toBeNull();
});

it('draws nothing more on a map once it is disposed, whether another one starts or none can', () => {
  const { rerender } = render(<MapView {...props()} />);
  rerender(<MapView {...props({ origin: { ...origin, longitudeRad: 0.31 } })} />);
  expect(log).toEqual(['draw 0', 'dispose 0', 'draw 1']);

  const lost: CreateMapSurface = () => {
    throw new Error('WebGL 2 is not available');
  };
  rerender(<MapView {...props({ origin: { ...origin, longitudeRad: 0.31 }, createSurface: lost })} />);
  rerender(<MapView {...props({ origin: { ...origin, longitudeRad: 0.31 }, createSurface: lost, hoverS: 0.2 })} />);
  expect(log).toEqual(['draw 0', 'dispose 0', 'draw 1', 'dispose 1']);
});

it('names what was thrown when the map cannot start and it is not an Error', () => {
  render(
    <MapView
      {...props({
        createSurface: () => {
          throw 'no context';
        },
      })}
    />,
  );
  expect(screen.getByText('The map needs WebGL: no context.')).toBeTruthy();
});

it('credits OpenFreeMap, OpenMapTiles and OpenStreetMap', () => {
  render(<MapView {...props()} />);
  expect(document.querySelector('.map-attribution')?.textContent).toBe('OpenFreeMap © OpenMapTiles Data from OpenStreetMap');
  const href = (name: string) => screen.getByRole('link', { name }).getAttribute('href');
  expect([href('OpenFreeMap'), href('© OpenMapTiles'), href('OpenStreetMap')]).toEqual([
    'https://openfreemap.org',
    'https://www.openmaptiles.org/',
    'https://www.openstreetmap.org/copyright',
  ]);
});

describe('editing', () => {
  const onApply = vi.fn<NonNullable<MapViewProps['onApply']>>();
  const onStartAt = vi.fn<NonNullable<MapViewProps['onStartAt']>>();
  afterEach(() => {
    onApply.mockReset();
    onStartAt.mockReset();
  });

  const editing = (change: Partial<MapViewProps> = {}) => props({ onApply, onStartAt, ...change });
  const click = (at: LngLat) => act(() => started.at(-1)?.options.onClick(at));
  const tool = (name: string) => within(screen.getByRole('group', { name: 'A click on the map' })).getByRole<HTMLInputElement>('radio', { name });
  const hint = () => document.querySelector('.map-tools + .tuning-hint')?.textContent;
  const remove = (n: number) => screen.getByRole<HTMLButtonElement>('button', { name: `Remove waypoint ${n}` });
  // North-west of the origin, given east of the antimeridian's far side, as an unwrapped map can.
  const at: LngLat = [0.3 * DEG - 0.001 + 360, 0.9 * DEG + 0.002];
  const place = { latitudeRad: (0.9 * DEG + 0.002) / DEG, longitudeRad: expect.closeTo(0.3 - 0.001 / DEG, 12) };

  it('puts its tools and the waypoint list where it is told, and they work from there', () => {
    const elsewhere = document.body.appendChild(document.createElement('div'));
    const { container } = render(<MapView {...editing({ toolsIn: elsewhere })} />);
    expect(container.querySelector('.map-tools')).toBeNull();
    expect(container.querySelector('.map-waypoints')).toBeNull();
    expect(within(elsewhere).getByRole('group', { name: 'A click on the map' })).toBeTruthy();
    fireEvent.click(tool('Fly here'));
    click(at);
    expect(onApply.mock.calls[0]?.[0].kind).toBe('setpoint');
    fireEvent.click(within(elsewhere).getByRole('button', { name: 'Remove waypoint 1' }));
    expect(onApply.mock.calls[1]?.[0]).toEqual({ kind: 'mission', waypoints: [edited[1], edited[2]], current: 0 });
    elsewhere.remove();
  });

  it('lets the waypoints be dragged while the run takes edits and nothing is hovered', () => {
    const { rerender } = render(<MapView {...editing()} />);
    expect(drawn()?.editable).toBe(true);
    rerender(<MapView {...editing({ hoverS: 0.2 })} />);
    expect(drawn()?.editable).toBe(false);
    rerender(<MapView {...props({ onStartAt })} />);
    expect(drawn()?.editable).toBe(false);
  });

  it('adds a waypoint at the end on a click, at the last one’s altitude, flying on to the one flown next', () => {
    render(<MapView {...editing()} />);
    expect(tool('Add a waypoint').checked).toBe(true);
    click(at);
    expect(onApply.mock.calls).toEqual([[{ kind: 'mission', waypoints: [...edited, { ...place, altitudeM: 7 }], current: 1 }]]);
  });

  it('edits a mission loaded since the latest sample, as a paused run has it', () => {
    const pending: QuadEventAt = { tick: 11, event: { kind: 'mission', waypoints: [edited[2]!], current: 0 } };
    render(<MapView {...editing({ events: [...events, pending] })} />);
    click(at);
    expect(onApply.mock.calls).toEqual([[{ kind: 'mission', waypoints: [edited[2], { ...place, altitudeM: 7 }], current: 0 }]]);
  });

  it('moves a dragged waypoint to where it was dropped', () => {
    render(<MapView {...editing()} />);
    act(() => started[0]?.options.onWaypointMoved(2, at));
    expect(onApply.mock.calls).toEqual([[{ kind: 'mission', waypoints: [edited[0], edited[1], { ...place, altitudeM: 7 }], current: 1 }]]);
  });

  it('removes a waypoint by its button; one before the waypoint flown next keeps it flown next', () => {
    render(<MapView {...editing()} />);
    fireEvent.click(remove(1));
    fireEvent.click(remove(2));
    fireEvent.click(remove(3));
    expect(onApply.mock.calls).toEqual([
      [{ kind: 'mission', waypoints: [edited[1], edited[2]], current: 0 }],
      [{ kind: 'mission', waypoints: [edited[0], edited[2]], current: 1 }],
      [{ kind: 'mission', waypoints: [edited[0], edited[1]], current: 1 }],
    ]);
  });

  it('lists the waypoints in force with their place and altitude, marking the one flown next', () => {
    render(<MapView {...editing({ hoverS: 0.1 })} />);
    const items = within(screen.getByRole('list', { name: 'Waypoints' })).getAllByRole('listitem');
    expect(items.map((item) => item.firstChild?.textContent)).toEqual(
      edited.map((w, i) => `${formatLngLat(lngLat(w))} · ${w.altitudeM.toFixed(1)} m above home${i === 1 ? ' · flown next' : ''}`),
    );
    expect(items.map((item) => item.className)).toEqual(['', 'next', '']);
  });

  it('says when there are no waypoints', () => {
    render(<MapView {...editing({ mission: [], events: [] })} />);
    expect(screen.queryByRole('list', { name: 'Waypoints' })).toBeNull();
    expect(screen.getByText('No waypoints.')).toBeTruthy();
  });

  it('flies to a clicked point in Position mode with Fly here', () => {
    render(<MapView {...editing()} />);
    fireEvent.click(tool('Fly here'));
    expect(hint()).toBe(
      'A click flies there in Position mode: from another mode at the altitude and heading the core estimates, in Position at those it was given.',
    );
    click(at);
    const target = flyHere({ ...angle, mode: FLIGHT_MODE_MISSION }, { latitudeRad: place.latitudeRad, longitudeRad: 0.3 - 0.001 / DEG }, run[10]!.output);
    expect(onApply).toHaveBeenCalledOnce();
    const [event] = onApply.mock.lastCall!;
    expect(event).toEqual({ kind: 'setpoint', target: { ...target, longitudeRad: expect.closeTo(target.longitudeRad, 12) } });
    expect(event).toMatchObject({ target: { mode: FLIGHT_MODE_POSITION } });
  });

  it('says why Start here started nothing, until a start goes through', () => {
    const refuse = vi.fn<(place: Place) => void>(() => {
      throw new Error('place.latitudeRad must be within ±1.4835298641951802 (85°), got 1.5');
    });
    const { rerender } = render(<MapView {...editing({ onStartAt: refuse })} />);
    fireEvent.click(tool('Start here'));
    expect(() => click(at)).not.toThrow();
    expect(refuse).toHaveBeenCalledOnce();
    expect(screen.getByRole('alert').textContent).toBe('✗The run cannot start there: place.latitudeRad must be within ±1.4835298641951802 (85°), got 1.5');
    rerender(<MapView {...editing()} />);
    click(at);
    expect(onStartAt.mock.calls).toEqual([[place]]);
    expect(screen.queryByRole('alert')).toBeNull();
  });

  it('starts a new run at a clicked point with Start here, editing nothing', () => {
    render(<MapView {...editing()} />);
    fireEvent.click(tool('Start here'));
    click(at);
    expect(onStartAt.mock.calls).toEqual([[place]]);
    expect(onApply).not.toHaveBeenCalled();
  });

  it('calls the handlers of the latest render without starting another map', () => {
    const { rerender } = render(<MapView {...editing()} />);
    const later = vi.fn();
    rerender(<MapView {...editing({ onApply: later })} />);
    click(at);
    expect(started).toHaveLength(1);
    expect([onApply.mock.calls.length, later.mock.calls.length]).toEqual([0, 1]);
  });

  it('once the run is over, edits nothing and offers only Start here', () => {
    render(<MapView {...props({ onStartAt })} />);
    expect([tool('Add a waypoint').disabled, tool('Fly here').disabled, tool('Start here').disabled]).toEqual([true, true, false]);
    expect(remove(1).disabled).toBe(true);
    expect(hint()).toBe('The run has ended: Reset to edit it, or start a new run elsewhere.');
    click(at);
    fireEvent.click(tool('Start here'));
    click(at);
    expect(onStartAt.mock.calls).toEqual([[place]]);
  });

  it('in a replay, offers nothing and says why', () => {
    render(<MapView {...props()} />);
    expect([tool('Add a waypoint').disabled, tool('Fly here').disabled, tool('Start here').disabled]).toEqual([true, true, true]);
    expect(hint()).toBe('A replay flies what was recorded.');
    click(at);
  });

  it('adds none to a full mission and says so', () => {
    const full = Array.from({ length: FLIGHT_MISSION_CAPACITY }, () => edited[0]!);
    const { rerender } = render(<MapView {...editing({ mission: full.slice(1), events: [] })} />);
    expect(hint()).toBe('A click adds a waypoint at the end, at the altitude of the last; a waypoint dragged moves.');
    click(at);
    expect(onApply).toHaveBeenCalledOnce();
    rerender(<MapView {...editing({ mission: full, events: [] })} />);
    click(at);
    expect(onApply).toHaveBeenCalledOnce();
    expect(hint()).toBe(
      `A click adds a waypoint at the end, at the altitude of the last; a waypoint dragged moves. The mission holds at most ${FLIGHT_MISSION_CAPACITY} waypoints.`,
    );
    fireEvent.click(tool('Fly here'));
    click(at);
    expect(onApply).toHaveBeenCalledTimes(2);
    // Over, nothing can be added anyway.
    rerender(<MapView {...editing({ mission: full, events: [], onApply: undefined })} />);
    expect(hint()).toBe('The run has ended: Reset to edit it, or start a new run elsewhere.');
  });

  it('drops an edit that lands after the run ended, before the render that takes the edits away', () => {
    render(<MapView {...editing({ onApply: () => { throw new Error('the run ended'); } })} />);
    expect(() => click(at)).not.toThrow();
    expect(() => fireEvent.click(remove(1))).not.toThrow();
  });
});
