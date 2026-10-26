import {
  FLIGHT_FLAG_FAILSAFE,
  FLIGHT_FLAG_NO_ALTITUDE,
  FLIGHT_FLAG_NO_HEADING,
  FLIGHT_FLAG_NO_POSITION,
  FLIGHT_FLAG_UNALIGNED,
  FLIGHT_MODE_ALTITUDE,
  FLIGHT_MODE_ANGLE,
  FLIGHT_MODE_MISSION,
  FLIGHT_MODE_POSITION,
} from '@dronelab/flight-wasm';
import { geodeticFromNed } from '@dronelab/physics';
import { angleTarget, type QuadOutput, type QuadTarget } from '@dronelab/scenarios';
import { describe, expect, it } from 'vitest';

import { enterMode, flyHere } from '../src/modes';
import { about, quadSample } from './quad-samples';

const RAD = Math.PI / 180;
const HOME = { latitudeRad: 0.9, longitudeRad: 0.3, altitudeM: 0 };
const angle: QuadTarget = { ...angleTarget({ rollRad: 2 * RAD, pitchRad: -3 * RAD, yawRateRadS: 0.1, throttle: 0.4 }), climbRateMS: 0.5 };
// Placed once before, so a field the core cannot fill keeps it.
const placed: QuadTarget = { ...angle, latitudeRad: 0.91, longitudeRad: 0.31, altitudeM: 7, headingRad: 1 };

// 4 m north, 3 m west and 6 m up from home, its nose 30° east of north, at a collective of 0.62.
const output = (flags = 0): QuadOutput => ({
  ...quadSample(0).output,
  flags,
  attitude: about('z', 30),
  positionM: { x: 4, y: -3, z: -6 },
  homeLatitudeRad: HOME.latitudeRad,
  homeLongitudeRad: HOME.longitudeRad,
  collective: 0.62,
});
const { latitudeRad, longitudeRad } = geodeticFromNed(HOME, { x: 4, y: -3, z: 0 });
const place = { latitudeRad, longitudeRad };
const heading = { headingRad: expect.closeTo(30 * RAD, 12) };

describe('enterMode', () => {
  it('hands ANGLE the last collective as its throttle, so the motors do not step', () => {
    expect(enterMode({ ...placed, mode: FLIGHT_MODE_MISSION }, FLIGHT_MODE_ANGLE, output())).toEqual({ ...placed, throttle: 0.62 });
    expect(enterMode({ ...placed, mode: FLIGHT_MODE_ALTITUDE }, FLIGHT_MODE_ANGLE, output(FLIGHT_FLAG_FAILSAFE))).toEqual({
      ...placed,
      throttle: 0.62,
    });
  });

  it('keeps the throttle on for a core that has not aligned, whose motors are off whatever it is', () => {
    expect(enterMode({ ...placed, mode: FLIGHT_MODE_MISSION }, FLIGHT_MODE_ANGLE, output(FLIGHT_FLAG_UNALIGNED))).toEqual(placed);
  });

  it('holds POSITION where the core estimates the quad is: its place, altitude above home and heading', () => {
    const entered = enterMode(placed, FLIGHT_MODE_POSITION, output());
    expect(entered).toEqual({ ...placed, mode: FLIGHT_MODE_POSITION, ...place, altitudeM: 6, ...heading });
  });

  it.each([
    ['no place without a position', FLIGHT_FLAG_NO_POSITION, { altitudeM: 6, ...heading }],
    ['no altitude without one', FLIGHT_FLAG_NO_ALTITUDE, { ...place, ...heading }],
    ['no heading without one', FLIGHT_FLAG_NO_HEADING, { ...place, altitudeM: 6 }],
    ['no heading before it aligns', FLIGHT_FLAG_UNALIGNED, { ...place, altitudeM: 6 }],
  ])('takes %s, keeping what the target had', (_, flags, pose) => {
    expect(enterMode(placed, FLIGHT_MODE_POSITION, output(flags))).toEqual({ ...placed, mode: FLIGHT_MODE_POSITION, ...pose });
  });

  it('takes no place before home, which the output gives as zero, but the altitude, from the barometer’s reference', () => {
    // Climbed to 10 m in ALTITUDE, the target's altitude never set.
    const climbed: QuadOutput = { ...output(), homeLatitudeRad: 0, homeLongitudeRad: 0, positionM: { x: 4, y: -3, z: -10 } };
    const entered = enterMode({ ...placed, mode: FLIGHT_MODE_ALTITUDE, altitudeM: 0 }, FLIGHT_MODE_POSITION, climbed);
    expect(entered).toEqual({ ...placed, mode: FLIGHT_MODE_POSITION, altitudeM: 10, ...heading });
  });

  it('changes nothing but the mode for ALTITUDE and MISSION, whose loops take over themselves', () => {
    expect(enterMode(placed, FLIGHT_MODE_ALTITUDE, output())).toEqual({ ...placed, mode: FLIGHT_MODE_ALTITUDE });
    expect(enterMode(placed, FLIGHT_MODE_MISSION, output())).toEqual({ ...placed, mode: FLIGHT_MODE_MISSION });
  });

  it('changes nothing in the mode it is in, nor before the first output', () => {
    const position: QuadTarget = { ...placed, mode: FLIGHT_MODE_POSITION };
    expect(enterMode(position, FLIGHT_MODE_POSITION, output())).toEqual(position);
    expect(enterMode(placed, FLIGHT_MODE_ANGLE, output())).toEqual(placed);
    expect(enterMode(placed, FLIGHT_MODE_POSITION, undefined)).toEqual(position);
    expect(enterMode({ ...placed, mode: FLIGHT_MODE_MISSION }, FLIGHT_MODE_ANGLE, undefined)).toEqual(placed);
  });

  describe('from a target placed nowhere', () => {
    // As a scenario that starts in another mode leaves it.
    const unplaced: QuadTarget = { ...placed, latitudeRad: 0, longitudeRad: 0 };
    const origin = { latitudeRad: 0.92, longitudeRad: 0.32 };
    const position: QuadTarget = { ...unplaced, mode: FLIGHT_MODE_POSITION };

    it('holds POSITION over the origin until the core has a position, rather than at 0° N, 0° E', () => {
      expect(enterMode(unplaced, FLIGHT_MODE_POSITION, output(FLIGHT_FLAG_NO_POSITION), origin)).toEqual({
        ...position,
        ...origin,
        altitudeM: 6,
        ...heading,
      });
      expect(enterMode(unplaced, FLIGHT_MODE_POSITION, undefined, origin)).toEqual({ ...position, ...origin });
      expect(enterMode(unplaced, FLIGHT_MODE_POSITION, output(), origin)).toEqual({ ...position, ...place, altitudeM: 6, ...heading });
    });

    it('keeps a place on the equator or the prime meridian, and nowhere with no origin to go by', () => {
      for (const at of [
        { latitudeRad: 0, longitudeRad: 0.31 },
        { latitudeRad: 0.91, longitudeRad: 0 },
      ]) {
        expect(enterMode({ ...placed, ...at }, FLIGHT_MODE_POSITION, undefined, origin)).toEqual({ ...placed, ...at, mode: FLIGHT_MODE_POSITION });
      }
      expect(enterMode(unplaced, FLIGHT_MODE_POSITION, undefined)).toEqual(position);
    });

    it('leaves it so in the modes that read no place, and in POSITION itself', () => {
      expect(enterMode(unplaced, FLIGHT_MODE_ALTITUDE, output(), origin)).toEqual({ ...unplaced, mode: FLIGHT_MODE_ALTITUDE });
      expect(enterMode(position, FLIGHT_MODE_POSITION, output(), origin)).toEqual(position);
    });
  });
});

describe('flyHere', () => {
  const there = { latitudeRad: 0.95, longitudeRad: -0.2 };

  it('enters POSITION at the place, at the altitude and heading the core estimates', () => {
    expect(flyHere(placed, there, output())).toEqual({ ...placed, ...there, mode: FLIGHT_MODE_POSITION, altitudeM: 6, ...heading });
  });

  it('in POSITION, moves the place alone', () => {
    const position: QuadTarget = { ...placed, mode: FLIGHT_MODE_POSITION };
    expect(flyHere(position, there, output())).toEqual({ ...position, ...there });
  });
});
