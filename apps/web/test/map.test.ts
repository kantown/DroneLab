import { FLIGHT_MODE_ALTITUDE, FLIGHT_MODE_MISSION, FLIGHT_MODE_POSITION, SENSOR_FRESH_GPS, type FlightMode } from '@dronelab/flight-wasm';
import { geodeticFromNed, type Geodetic } from '@dronelab/physics';
import { angleTarget, type QuadTarget, type QuadWaypoint } from '@dronelab/scenarios';
import { describe, expect, it } from 'vitest';

import {
  addWaypoint,
  formatLngLat,
  initialBounds,
  keepMission,
  moveWaypoint,
  NEW_WAYPOINT_ALTITUDE_M,
  placeAt,
  removeWaypoint,
  runLines,
  sceneNavigation,
  shownOverlays,
  shownSample,
  type InForce,
  type MapRun,
} from '../src/map';
import { quadSample } from './quad-samples';

const DEG = 180 / Math.PI;
const RAD = Math.PI / 180;
const angle = angleTarget({ rollRad: 0, pitchRad: 0, yawRateRadS: 0, throttle: 0.5 });
const base = quadSample(0);

describe('formatLngLat', () => {
  it('names the hemispheres, to six decimals of a degree', () => {
    expect(formatLngLat([8.5412346, 47.3769])).toBe('47.376900° N, 8.541235° E');
    expect(formatLngLat([-58.3816, -34.6037])).toBe('34.603700° S, 58.381600° W');
  });

  it('wraps a longitude unwrapped past the antimeridian', () => {
    expect(formatLngLat([190, 10])).toBe('10.000000° N, 170.000000° W');
  });
});

describe('the map’s placement', () => {
  // Just west of the antimeridian.
  const origin: Geodetic = { latitudeRad: 0.2, longitudeRad: 179.9999 * RAD, altitudeM: 0 };

  it('keeps a run across the antimeridian in one piece', () => {
    const east = quadSample(0, {
      positionM: { x: 0, y: 50, z: 0 },
      sensors: { ...base.sensors, fresh: SENSOR_FRESH_GPS, gps: { latitudeRad: 0.2, longitudeRad: -179.9999 * RAD, velocityMS: { x: 0, y: 0, z: 0 } } },
    });
    const { track, fixes } = runLines([east], 0.002, origin);
    expect(track[0]?.[0]).toBeGreaterThan(180);
    expect(fixes[0]?.[0]).toBeCloseTo(180.0001, 9);
    const mission: QuadWaypoint[] = [{ latitudeRad: 0.2, longitudeRad: -179.9998 * RAD, altitudeM: 5 }];
    expect(initialBounds(origin, mission)[1][0]).toBeCloseTo(180.0002, 9);
  });
});

describe('runLines', () => {
  it('keeps every sample of a run slower than ten a second', () => {
    const origin: Geodetic = { latitudeRad: 0.9, longitudeRad: 0.3, altitudeM: 0 };
    const samples = [0, 1, 2].map((k) => quadSample(0.25 * k, { positionM: { x: k, y: 0, z: 0 } }));
    expect(runLines(samples, 0.25, origin).track).toHaveLength(3);
  });
});

describe('the overlays shown', () => {
  const origin: Geodetic = { latitudeRad: 0.9, longitudeRad: 0.3, altitudeM: 0 };
  const mission: QuadWaypoint[] = [
    { latitudeRad: 0.9, longitudeRad: 0.3001, altitudeM: 5 },
    { latitudeRad: 0.9001, longitudeRad: 0.3001, altitudeM: 5 },
  ];
  const run = (change: Partial<MapRun>): MapRun => ({ samples: [], events: [], origin, initial: base, target: angle, mission, ...change });

  it('count a home on the prime meridian, or on the equator', () => {
    for (const [lat, lon] of [
      [0, 0.3],
      [0.9, 0],
    ]) {
      const homed = quadSample(0, { output: { ...base.output, homeLatitudeRad: lat!, homeLongitudeRad: lon! } });
      expect(shownOverlays(run({ samples: [homed] }), shownSample([homed], null)).home).toEqual([lon! * DEG, lat! * DEG]);
    }
  });

  it('have no target in ALTITUDE, nor in MISSION past the last waypoint', () => {
    const past = quadSample(0, { output: { ...base.output, missionIndex: 2 } });
    const shown = (mode: FlightMode) => shownOverlays(run({ samples: [past], target: { ...angle, mode } }), shownSample([past], null));
    expect(shown(FLIGHT_MODE_ALTITUDE).target).toBeNull();
    expect(shown(FLIGHT_MODE_MISSION).target).toBeNull();
    expect(shown(FLIGHT_MODE_MISSION).waypoints.map((w) => w.next)).toEqual([false, false]);
  });

  it('take the latest of each kind of event, and ignore the other kinds', () => {
    const later: QuadWaypoint[] = [mission[1]!];
    const shown = shownOverlays(
      run({
        events: [
          { tick: 0, event: { kind: 'mission', waypoints: later, current: 0 } },
          { tick: 0, event: { kind: 'kick', deltaBodyRateRadS: { x: 1, y: 0, z: 0 } } },
        ],
      }),
      shownSample([], null),
    );
    expect(shown.route).toEqual([[0.3001 * DEG, 0.9001 * DEG]]);
  });
});

describe('shownSample', () => {
  const samples = [0, 0.1, 0.2].map((t) => quadSample(t));

  it('is the hovered sample nearest the time, or the latest', () => {
    expect(shownSample(samples, 0.12)).toEqual({ index: 1, hovered: true });
    expect(shownSample(samples, null)).toEqual({ index: 2, hovered: false });
  });

  it('is none before the first sample, hovered or not', () => {
    expect(shownSample([], 0.1)).toEqual({ index: -1, hovered: false });
  });
});

describe('sceneNavigation', () => {
  const origin: Geodetic = { latitudeRad: 0.9, longitudeRad: 0.3, altitudeM: 120 };
  const at = (x: number, y: number) => geodeticFromNed(origin, { x, y, z: 0 });
  const mission: QuadWaypoint[] = [
    { ...at(10, 0), altitudeM: 5 },
    { ...at(10, -20), altitudeM: 8 },
  ];
  // Started 3 m above the origin, home's altitude.
  const initial = { ...base, positionM: { x: 1, y: 1, z: -3 } };
  const run = (change: Partial<MapRun> = {}): MapRun => ({ samples: [], events: [], origin, initial, target: angle, mission, ...change });
  const close = ({ x, y, z }: { x: number; y: number; z: number }) => ({ x: expect.closeTo(x, 6), y: expect.closeTo(y, 6), z: expect.closeTo(z, 9) });

  it('puts the waypoints north and east of the origin, each its altitude above the start', () => {
    const { waypoints, target } = sceneNavigation(run(), shownSample([], null));
    expect(waypoints).toEqual([close({ x: 10, y: 0, z: -8 }), close({ x: 10, y: -20, z: -11 })]);
    expect(target).toBeNull();
  });

  it('flies to a POSITION target, or to the waypoint flown next in MISSION', () => {
    const position: QuadTarget = { ...angle, mode: FLIGHT_MODE_POSITION, ...at(-4, 6), altitudeM: 2 };
    expect(sceneNavigation(run({ target: position }), shownSample([], null)).target).toEqual(close({ x: -4, y: 6, z: -5 }));
    const flying = quadSample(0, { output: { ...base.output, missionIndex: 1 } });
    const mission_ = run({ samples: [flying], target: { ...angle, mode: FLIGHT_MODE_MISSION } });
    expect(sceneNavigation(mission_, shownSample([flying], null)).target).toEqual(close({ x: 10, y: -20, z: -11 }));
  });

  it('draws the mission in force at the shown sample', () => {
    const samples = [0, 1].map((k) => quadSample(k));
    const events = [{ tick: 1, event: { kind: 'mission' as const, waypoints: [mission[1]!], current: 0 } }];
    expect(sceneNavigation(run({ samples, events }), shownSample(samples, 0)).waypoints).toHaveLength(2);
    expect(sceneNavigation(run({ samples, events }), shownSample(samples, null)).waypoints).toEqual([close({ x: 10, y: -20, z: -11 })]);
  });
});

describe('placeAt', () => {
  it('takes a map point back to radians, its longitude wrapped into one turn', () => {
    expect(placeAt([190, 10])).toEqual({ latitudeRad: 10 * RAD, longitudeRad: expect.closeTo(-170 * RAD, 12) });
    expect(placeAt([-20, -45])).toEqual({ latitudeRad: -45 * RAD, longitudeRad: -20 * RAD });
  });
});

describe('the mission edits', () => {
  const w = (n: number): QuadWaypoint => ({ latitudeRad: 0.9 + n * 1e-6, longitudeRad: 0.3, altitudeM: n });
  const force = (count: number, next: number): InForce => ({ mission: Array.from({ length: count }, (_, i) => w(i + 1)), next, target: angle });
  const place = { latitudeRad: 0.8, longitudeRad: 0.2 };

  it('adds at the end at the last altitude, or at the default one to an empty mission', () => {
    expect(addWaypoint(force(2, 1), place)).toEqual({ waypoints: [w(1), w(2), { ...place, altitudeM: 2 }], current: 1 });
    expect(addWaypoint(force(0, -1), place)).toEqual({ waypoints: [{ ...place, altitudeM: NEW_WAYPOINT_ALTITUDE_M }], current: 0 });
    expect(NEW_WAYPOINT_ALTITUDE_M).toBe(5);
  });

  it('moves one in place, keeping its altitude and the one flown next', () => {
    expect(moveWaypoint(force(3, 2), 0, place)).toEqual({ waypoints: [{ ...place, altitudeM: 1 }, w(2), w(3)], current: 2 });
  });

  it('gives the sim an index into the list whatever the output had', () => {
    expect(moveWaypoint(force(2, 2), 1, place).current).toBe(1);
    expect(addWaypoint(force(2, 5), place).current).toBe(2);
  });

  it('keeps the waypoint flown next on a removal before it, after it, or of it', () => {
    expect(removeWaypoint(force(4, 2), 0)).toEqual({ waypoints: [w(2), w(3), w(4)], current: 1 });
    expect(removeWaypoint(force(4, 2), 3)).toEqual({ waypoints: [w(1), w(2), w(3)], current: 2 });
    // Of it: the one after takes its place.
    expect(removeWaypoint(force(4, 2), 2)).toEqual({ waypoints: [w(1), w(2), w(4)], current: 2 });
  });

  it('hands a removal of the last, flown next, to the new last, and empties to 0', () => {
    expect(removeWaypoint(force(3, 2), 2)).toEqual({ waypoints: [w(1), w(2)], current: 1 });
    expect(removeWaypoint(force(1, 0), 0)).toEqual({ waypoints: [], current: 0 });
  });

  it('carries an edited mission into a reset from its first waypoint, and nothing for the scenario’s own', () => {
    const scenario = [w(1), w(2)];
    expect(keepMission({ mission: [w(1), w(2)] }, scenario)).toEqual([]);
    expect(keepMission({ mission: [w(1)] }, scenario)).toEqual([{ tick: 0, event: { kind: 'mission', waypoints: [w(1)], current: 0 } }]);
    expect(keepMission({ mission: [] }, scenario)).toEqual([{ tick: 0, event: { kind: 'mission', waypoints: [], current: 0 } }]);
  });
});
