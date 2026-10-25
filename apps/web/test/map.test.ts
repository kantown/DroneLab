import { FLIGHT_MODE_ALTITUDE, FLIGHT_MODE_MISSION, SENSOR_FRESH_GPS, type FlightMode } from '@dronelab/flight-wasm';
import type { Geodetic } from '@dronelab/physics';
import { angleTarget, type QuadWaypoint } from '@dronelab/scenarios';
import { describe, expect, it } from 'vitest';

import { formatLngLat, initialBounds, runLines, shownOverlays, shownSample, type MapRun } from '../src/map';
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
