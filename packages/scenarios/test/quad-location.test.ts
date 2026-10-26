import { FLIGHT_MODE_ANGLE, FLIGHT_MODE_POSITION } from '@dronelab/flight-wasm';
import { nedFromGeodetic, type Geodetic } from '@dronelab/physics';
import { dipoleField } from '@dronelab/sim-sensors';
import { describe, expect, it } from 'vitest';

import { quadRollRecovery, quadSquareMission, relocateQuadScenario, type QuadScenario, type QuadTarget } from '../src/index';

const DEG = Math.PI / 180;
const place = { latitudeRad: -33.8568 * DEG, longitudeRad: 151.2153 * DEG };
const origin = quadSquareMission.origin!;
const offset = (from: Geodetic, point: { latitudeRad: number; longitudeRad: number }) => nedFromGeodetic(from, { ...point, altitudeM: from.altitudeM });

describe('relocateQuadScenario', () => {
  const moved = relocateQuadScenario(quadSquareMission, place);
  const at = moved.origin!;

  it('puts the origin at the place, at the same altitude above sea level', () => {
    expect(at).toEqual({ ...place, altitudeM: origin.altitudeM });
  });

  it('keeps each waypoint as far north and east of the origin, at its altitude', () => {
    expect(moved.mission).toHaveLength(4);
    moved.mission!.forEach((w, i) => {
      const before = quadSquareMission.mission![i]!;
      const [was, now] = [offset(origin, before), offset(at, w)];
      expect(now.x).toBeCloseTo(was.x, 9);
      expect(now.y).toBeCloseTo(was.y, 9);
      expect(w.altitudeM).toBe(before.altitudeM);
    });
  });

  it('tells the core the declination there, keeping the rest of its params', () => {
    const declination = dipoleField(place.latitudeRad, place.longitudeRad).declinationRad;
    expect(declination).not.toBeCloseTo(quadSquareMission.flight.attitude.declinationRad, 2);
    expect(moved.flight).toEqual({ ...quadSquareMission.flight, attitude: { ...quadSquareMission.flight.attitude, declinationRad: declination } });
  });

  it('moves a POSITION target with the origin, and leaves the target of another mode', () => {
    const target: QuadTarget = { ...quadSquareMission.target, mode: FLIGHT_MODE_POSITION, latitudeRad: origin.latitudeRad + 1e-5, longitudeRad: origin.longitudeRad - 2e-5, altitudeM: 7 };
    const flown = relocateQuadScenario({ ...quadSquareMission, target }, place).target;
    expect(offset(at, flown).x).toBeCloseTo(offset(origin, target).x, 9);
    expect(offset(at, flown).y).toBeCloseTo(offset(origin, target).y, 9);
    expect({ ...flown, latitudeRad: 0, longitudeRad: 0 }).toEqual({ ...target, latitudeRad: 0, longitudeRad: 0 });
    expect(moved.target).toBe(quadSquareMission.target);
  });

  it('keeps everything else, and a scenario without a mission has none', () => {
    const apart = { origin: undefined, mission: undefined, flight: undefined };
    expect({ ...moved, ...apart }).toEqual({ ...quadSquareMission, ...apart });
    const bare: QuadScenario = { ...quadSquareMission, mission: undefined, target: { ...quadSquareMission.target, mode: FLIGHT_MODE_ANGLE } };
    expect(relocateQuadScenario(bare, place).mission).toBeUndefined();
    const noMission = Object.fromEntries(Object.entries(quadSquareMission).filter(([key]) => key !== 'mission')) as QuadScenario;
    expect('mission' in relocateQuadScenario(noMission, place)).toBe(false);
  });

  it('refuses a scenario without an origin, and a place past ±85° latitude', () => {
    expect(() => relocateQuadScenario(quadRollRecovery, place)).toThrow(new Error('scenario.origin must be given to move the scenario, got nothing'));
    expect(() => relocateQuadScenario(quadSquareMission, { latitudeRad: 86 * DEG, longitudeRad: 0 })).toThrow(/^place\.latitudeRad must be within ±/);
  });
});
