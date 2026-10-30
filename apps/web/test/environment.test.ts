import { defaultQuadParams, type WindParams } from '@dronelab/physics';
import type { QuadEventAt, QuadScenario } from '@dronelab/scenarios';
import { expect, it } from 'vitest';

import { airText, lastTouchdown, windForm, windParams } from '../src/environment';
import { keepTunedMotors } from '../src/MotorsPanel';
import { keepTunedWind } from '../src/WindPanel';
import { quadSample } from './quad-samples';

it('turns a wind from a bearing in degrees into the NED velocity the air moves at, and back', () => {
  const form = { speedMS: 5, fromDeg: 270, upMS: 0.5, turbulenceSigmaMS: 1, turbulenceTimeS: 2 };
  const params = windParams(form);
  // From the west, the air moves east, and rising, up: −z.
  expect(params.meanMS.x).toBeCloseTo(0, 12);
  expect(params.meanMS.y).toBeCloseTo(5, 12);
  expect(params.meanMS.z).toBe(-0.5);
  expect([params.turbulenceSigmaMS, params.turbulenceTimeS]).toEqual([1, 2]);
  const back = windForm(params);
  expect([back.speedMS, back.fromDeg, back.upMS]).toEqual([expect.closeTo(5, 12), expect.closeTo(270, 9), 0.5]);
  expect(airText(params.meanMS)).toBe('wind 5.0 m/s from 270°, 0.5 m/s up');

  // From the north, it moves south.
  expect(windParams({ ...form, fromDeg: 0 }).meanMS.x).toBe(-5);
  // A calm is still air's +0, and keeps the bearing last typed.
  const calm = windParams({ ...form, speedMS: 0, upMS: 0 });
  expect([calm.meanMS.x, calm.meanMS.y, calm.meanMS.z].every((v) => Object.is(v, 0))).toBe(true);
  expect(windForm(calm, 123).fromDeg).toBe(123);
  expect(airText(calm.meanMS)).toBeNull();
});

it("reads the last touchdown's downward speed from the samples up to the one shown", () => {
  const contacts = [false, false, true, true, false, false, true];
  const downMS = [0, 1.5, 0, 0, -0.5, 0.8, 0];
  const samples = contacts.map((contact, i) => quadSample(i * 0.1, { contact, velocityMS: { x: 0, y: 0, z: downMS[i]! } }));

  expect(lastTouchdown(samples, 6)).toEqual({ tS: samples[6]!.tS, speedMS: 0.8 });
  expect(lastTouchdown(samples, 5)).toEqual({ tS: samples[2]!.tS, speedMS: 1.5 });
  expect(lastTouchdown(samples, 1)).toBeNull();
});

it('hands a reset the wind and the motors set in the run, but not what its schedule had set by then', () => {
  const weak = { ...defaultQuadParams.motorThrustScale, motorRearRight: 0.7 };
  const vehicle = { ...defaultQuadParams, motorThrustScale: weak };
  const gust: WindParams = { meanMS: { x: -10, y: 0, z: 0 }, turbulenceSigmaMS: 0, turbulenceTimeS: 1 };
  const schedule: QuadEventAt[] = [
    { tick: 10, event: { kind: 'motors', thrustScale: weak } },
    { tick: 10, event: { kind: 'wind', params: gust } },
  ];
  const scenario: Pick<QuadScenario, 'vehicle' | 'wind'> = { vehicle: defaultQuadParams };

  expect(keepTunedMotors({ vehicle, tick: 10 }, scenario, schedule)).toEqual([]);
  expect(keepTunedWind({ windParams: gust, tick: 10 }, scenario, schedule)).toEqual([]);
  expect(keepTunedMotors({ vehicle, tick: 9 }, scenario, schedule)).toEqual([{ tick: 0, event: { kind: 'motors', thrustScale: weak } }]);
  expect(keepTunedWind({ windParams: gust, tick: 9 }, scenario, schedule)).toEqual([{ tick: 0, event: { kind: 'wind', params: gust } }]);
});
