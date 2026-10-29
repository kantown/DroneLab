import { expect, it } from 'vitest';

import {
  contactPointsM,
  defaultQuadParams as params,
  groundEffectFactor,
  rotate,
  specificForceMS2,
  STANDARD_GRAVITY_MS2 as g,
  stepQuad,
  type QuadEnvironment,
  type QuadGround,
  type QuadMotors,
  type QuadParams,
  type QuadState,
  type Quat,
  type Vec3,
} from '../src/index';

const dtS = 0.0005;
const zero: Vec3 = { x: 0, y: 0, z: 0 };
const level: Quat = { w: 1, x: 0, y: 0, z: 0 };
const off: QuadMotors = { motorFrontLeft: 0, motorFrontRight: 0, motorRearRight: 0, motorRearLeft: 0 };
const ground: QuadGround = { zM: 1, friction: 0.6, groundEffect: false };
const environment: QuadEnvironment = { windMS: zero, ground };
// m g / (4 k): each of the four feet carries a quarter of the weight.
const sagM = (params.massKg * g) / (4 * params.gearStiffnessNM);
// The centre of mass with the feet just touching the plane, level.
const onItsFeetZM = ground.zM - params.gearHeightM;

const about = (axis: Vec3, rad: number): Quat => ({ w: Math.cos(rad / 2), x: axis.x * Math.sin(rad / 2), y: axis.y * Math.sin(rad / 2), z: axis.z * Math.sin(rad / 2) });

function quad(fields: Partial<QuadState> = {}): QuadState {
  return { positionM: { x: 0, y: 0, z: onItsFeetZM }, velocityMS: zero, attitude: level, bodyRateRadS: zero, thrustN: off, ...fields };
}

function fly(state: QuadState, seconds: number, p: QuadParams = params, each?: (s: QuadState) => void): QuadState {
  for (let k = 0; k < Math.round(seconds / dtS); k++) {
    state = stepQuad(state, off, p, dtS, environment);
    each?.(state);
  }
  return state;
}

// World z of the hubs, positive below the plane.
const hubDepthsM = (s: QuadState) => contactPointsM(params).slice(0, 4).map((r) => s.positionM.z + rotate(s.attitude, r).z - ground.zM);

it('set down tilted with the motors off, it settles level on its feet at the static sag, reading −g, and stays put', () => {
  const settled = fly(quad({ attitude: about({ x: 0.6, y: 0.8, z: 0 }, 0.035) }), 1);
  const end = fly(settled, 10);
  expect(end.positionM.z - onItsFeetZM).toBeCloseTo(sagM, 9);
  // Body z points down, whatever yaw the touchdown left.
  const down = rotate(end.attitude, { x: 0, y: 0, z: 1 });
  expect([down.x, down.y, down.z]).toEqual([expect.closeTo(0, 9), expect.closeTo(0, 9), expect.closeTo(1, 9)]);
  const force = specificForceMS2(end, params, environment);
  expect([force.x, force.y, force.z]).toEqual([expect.closeTo(0, 9), expect.closeTo(0, 9), expect.closeTo(-g, 9)]);
  expect(Math.hypot(end.positionM.x - settled.positionM.x, end.positionM.y - settled.positionM.y)).toBeLessThan(0.001);
});

it('landing flat at 5 m/s, it stays finite, keeps its hubs above the plane and settles', () => {
  let deepestHubM = -Infinity;
  const end = fly(quad({ velocityMS: { x: 0, y: 0, z: 5 } }), 2, params, (s) => {
    deepestHubM = Math.max(deepestHubM, ...hubDepthsM(s));
  });
  // The gear gives 42 mm of its 100 mm.
  expect(deepestHubM).toBeLessThan(-0.05);
  expect(end.positionM.z - onItsFeetZM).toBeCloseTo(sagM, 9);
  expect(Math.hypot(end.velocityMS.x, end.velocityMS.y, end.velocityMS.z)).toBeLessThan(1e-9);
});

it('on its back, it rests on its hubs', () => {
  const end = fly(quad({ positionM: { x: 0, y: 0, z: ground.zM }, attitude: { w: 0, x: 1, y: 0, z: 0 } }), 5);
  expect(end.positionM.z - ground.zM).toBeCloseTo(sagM, 9);
  for (const depthM of hubDepthsM(end)) expect(depthM).toBeCloseTo(sagM, 9);
  expect(end.attitude.x).toBeCloseTo(1, 12);
});

it('sliding on its feet at 2 m/s, it stops within the distance friction allows', () => {
  // Without air drag, which would stop it sooner.
  const p = { ...params, dragKgS: 0 };
  const resting = fly(quad(), 5, p);
  const speedMS = 2;
  const end = fly({ ...resting, velocityMS: { x: speedMS, y: 0, z: 0 } }, 2, p);
  expect(Math.hypot(end.velocityMS.x, end.velocityMS.y)).toBeLessThan(1e-9);
  // Coulomb's v² / (2 μ g): 0.340 m. The rocking that braking starts loads the front feet, and the
  // dampers add a little.
  expect((end.positionM.x - resting.positionM.x) / (speedMS ** 2 / (2 * ground.friction * g))).toBeCloseTo(1, 1);
});

it('the ground effect gives 16/15 of the thrust a radius up, held at 4/3 below half a radius', () => {
  const r = params.propRadiusM;
  expect(groundEffectFactor(r, r)).toBeCloseTo(16 / 15, 12);
  expect(groundEffectFactor(r / 2, r)).toBeCloseTo(4 / 3, 12);
  expect(groundEffectFactor(r / 4, r)).toBe(groundEffectFactor(r / 2, r));
  expect(groundEffectFactor(-1, r)).toBe(groundEffectFactor(r / 2, r));
  expect(groundEffectFactor(1000, r)).toBeCloseTo(1, 6);

  // Level at the hover thrust with the rotors a radius up: the feet clear the plane by 27 mm.
  const thrust = (params.massKg * g) / 4;
  const hovering = quad({
    positionM: { x: 0, y: 0, z: ground.zM - r },
    thrustN: { motorFrontLeft: thrust, motorFrontRight: thrust, motorRearRight: thrust, motorRearLeft: thrust },
  });
  const effect: QuadEnvironment = { windMS: zero, ground: { ...ground, groundEffect: true } };
  expect(specificForceMS2(hovering, params, effect).z).toBeCloseTo((-16 / 15) * g, 9);
  expect(specificForceMS2(hovering, params, environment).z).toBeCloseTo(-g, 9);
});
