import { expect, it } from 'vitest';

import {
  defaultQuadParams,
  hoverCommand,
  multiply,
  rotate,
  rotateInverse,
  specificForceMS2,
  STANDARD_GRAVITY_MS2 as g,
  stepQuad,
  type QuadEnvironment,
  type QuadMotors,
  type QuadParams,
  type QuadState,
  type Quat,
  type Vec3,
} from '../src/index';

// Every value other than the default's, and the mass other than 1, so a param read from the wrong
// place or a lost factor shows. Equal motors and no ground: the physics before M8.
const params: QuadParams = {
  massKg: 1.6,
  inertiaKgM2: { x: 0.007, y: 0.009, z: 0.015 },
  armM: 0.25,
  maxThrustN: 6,
  motorTimeConstantS: 0.04,
  yawTorquePerThrustM: 0.02,
  dragKgS: 0.4,
  motorThrustScale: { motorFrontLeft: 1, motorFrontRight: 1, motorRearRight: 1, motorRearLeft: 1 },
  gearHeightM: 0.12,
  gearStiffnessNM: 800,
  gearDampingNSM: 30,
  propRadiusM: 0.1,
};
const dtS = 0.0005;
const zero: Vec3 = { x: 0, y: 0, z: 0 };
const level: Quat = { w: 1, x: 0, y: 0, z: 0 };
const dragLagS = params.massKg / params.dragKgS;
const terminalMS = (params.massKg * g) / params.dragKgS;

const each = (n: number): QuadMotors => ({
  motorFrontLeft: n,
  motorFrontRight: n,
  motorRearRight: n,
  motorRearLeft: n,
});
const off = each(0);
const hover = each(hoverCommand(params));
const hoverThrust = each((params.massKg * g) / 4);

function quad(fields: Partial<QuadState> = {}): QuadState {
  return { positionM: zero, velocityMS: zero, attitude: level, bodyRateRadS: zero, thrustN: off, ...fields };
}

function fly(state: QuadState, motors: QuadMotors, seconds: number, p: QuadParams = params, dt = dtS): QuadState {
  for (let i = 0; i < Math.round(seconds / dt); i++) state = stepQuad(state, motors, p, dt);
  return state;
}

function about(axis: Vec3, rad: number): Quat {
  const s = Math.sin(rad / 2);
  return { w: Math.cos(rad / 2), x: axis.x * s, y: axis.y * s, z: axis.z * s };
}

function expectClose<T extends object>(actual: T, expected: T, digits: number) {
  for (const key of Object.keys(expected) as (keyof T)[]) {
    expect(actual[key], String(key)).toBeCloseTo(expected[key] as number, digits);
  }
}

it('the default drag lag is the 3 s the estimator gains are set for', () => {
  expect(defaultQuadParams.massKg / defaultQuadParams.dragKgS).toBeCloseTo(3, 9);
});

it('settled at the hover command, a level quad stays still for 10 s', () => {
  const end = fly(quad({ thrustN: hoverThrust }), hover, 10);
  expectClose(end.positionM, zero, 9);
  expectClose(end.velocityMS, zero, 9);
  expectClose(end.attitude, level, 12);
  expectClose(end.bodyRateRadS, zero, 12);
  expectClose(end.thrustN, hoverThrust, 12);
});

it.each([
  ['motorFrontLeft', 1, 1, -1],
  ['motorFrontRight', -1, 1, 1],
  ['motorRearRight', -1, -1, -1],
  ['motorRearLeft', 1, -1, 1],
] as const)('%s alone gives roll %i, pitch %i and yaw %i torque', (motor, roll, pitch, yaw) => {
  const thrustN = 2;
  const alone = { ...off, [motor]: thrustN };
  const next = stepQuad(quad({ thrustN: alone }), { ...off, [motor]: thrustN / params.maxThrustN }, params, dtS);
  const d = params.armM / Math.SQRT2;
  const i = params.inertiaKgM2;
  expectClose(
    next.bodyRateRadS,
    {
      x: ((roll * d * thrustN) / i.x) * dtS,
      y: ((pitch * d * thrustN) / i.y) * dtS,
      z: ((yaw * params.yawTorquePerThrustM * thrustN) / i.z) * dtS,
    },
    12,
  );
});

it('forces come from the thrust the motors have, not the one commanded', () => {
  const thrustN = { motorFrontLeft: 2, motorFrontRight: 1, motorRearRight: 3, motorRearLeft: 0.5 };
  const state = quad({ attitude: about({ x: 0.6, y: 0.8, z: 0 }, 0.4), velocityMS: { x: 3, y: -1, z: 2 }, thrustN });
  const next = stepQuad(state, each(1), params, dtS);
  const d = params.armM / Math.SQRT2;
  const k = params.yawTorquePerThrustM;
  const i = params.inertiaKgM2;
  expectClose(
    next.bodyRateRadS,
    {
      x: ((d * (2 + 0.5 - 1 - 3)) / i.x) * dtS,
      y: ((d * (2 + 1 - 3 - 0.5)) / i.y) * dtS,
      z: ((k * (1 + 0.5 - 2 - 3)) / i.z) * dtS,
    },
    12,
  );
  // The accelerometer then reads exactly what accelerated the quad over the step, less gravity.
  const a = rotate(state.attitude, specificForceMS2(state, params));
  expectClose(next.velocityMS, { x: 3 + a.x * dtS, y: -1 + a.y * dtS, z: 2 + (a.z + g) * dtS }, 12);
});

it('a step command reaches 1 − 1/e of its thrust after one time constant, at any step', () => {
  const tau = params.motorTimeConstantS;
  for (const steps of [1, 4, 80, 400]) {
    const end = fly(quad(), each(1), tau, params, tau / steps);
    expectClose(end.thrustN, each(params.maxThrustN * (1 - Math.exp(-1))), 9);
  }
});

it('commands saturate at [0, 1]', () => {
  const commands = { motorFrontLeft: 1.5, motorFrontRight: -0.5, motorRearRight: 1, motorRearLeft: 0 };
  const end = fly(quad(), commands, 1);
  const max = params.maxThrustN;
  expectClose(end.thrustN, { motorFrontLeft: max, motorFrontRight: 0, motorRearRight: max, motorRearLeft: 0 }, 9);
});

it('with the motors off it falls at g towards the drag terminal velocity', () => {
  expectClose(stepQuad(quad(), off, params, dtS).velocityMS, { x: 0, y: 0, z: g * dtS }, 12);
  expect(fly(quad(), off, dragLagS).velocityMS.z / terminalMS).toBeCloseTo(1 - Math.exp(-1), 3);
  expectClose(fly(quad(), off, 20 * dragLagS).velocityMS, { x: 0, y: 0, z: terminalMS }, 6);
});

it('the position advances with the velocity of the step, as semi-implicit Euler does', () => {
  const n = 1000;
  const end = fly(quad({ velocityMS: { x: 1, y: -2, z: 0.5 } }), off, n * dtS, { ...params, dragKgS: 0 });
  const t = n * dtS;
  expectClose(end.positionM, { x: t, y: -2 * t, z: 0.5 * t + (g * dtS * dtS * n * (n + 1)) / 2 }, 12);
});

it('the attitude advances with the rate of the step, as semi-implicit Euler does', () => {
  const n = 1000;
  const thrustN = 2;
  const left = { ...off, motorFrontLeft: thrustN, motorRearLeft: thrustN };
  const commands = { ...off, motorFrontLeft: thrustN / params.maxThrustN, motorRearLeft: thrustN / params.maxThrustN };
  const end = fly(quad({ thrustN: left }), commands, n * dtS);
  const alpha = (2 * (params.armM / Math.SQRT2) * thrustN) / params.inertiaKgM2.x;
  expectClose(end.attitude, about({ x: 1, y: 0, z: 0 }, (alpha * dtS * dtS * n * (n + 1)) / 2), 9);
});

it('the attitude turns at the body rate, on the body side', () => {
  const rolled = about({ x: 1, y: 0, z: 0 }, 0.3);
  // About a principal axis, so the rate stays constant torque-free.
  const end = fly(quad({ attitude: rolled, bodyRateRadS: { x: 0, y: 0, z: 1 } }), off, 1);
  expectClose(end.attitude, multiply(rolled, about({ x: 0, y: 0, z: 1 }, 1)), 9);
});

it('torque-free, an asymmetric body keeps its world angular momentum and a unit attitude', () => {
  const i = { x: 0.006, y: 0.009, z: 0.014 };
  const momentum = (s: QuadState) =>
    rotate(s.attitude, { x: i.x * s.bodyRateRadS.x, y: i.y * s.bodyRateRadS.y, z: i.z * s.bodyRateRadS.z });
  let state = quad({ bodyRateRadS: { x: 1, y: 2, z: 3 } });
  const start = momentum(state);
  let worst = 0;
  for (let k = 0; k < 60 / dtS; k++) {
    state = stepQuad(state, off, { ...params, inertiaKgM2: i }, dtS);
    const l = momentum(state);
    worst = Math.max(worst, Math.hypot(l.x - start.x, l.y - start.y, l.z - start.z));
  }
  // Semi-implicit Euler drifts by about 1.6% here; with no ω × Iω term the momentum turns by 45%.
  expect(worst / Math.hypot(start.x, start.y, start.z)).toBeLessThan(0.03);
  const q = state.attitude;
  expect(Math.hypot(q.w, q.x, q.y, q.z)).toBeCloseTo(1, 12);
});

it('a fast torque-free spin keeps its energy and its world angular momentum', () => {
  const i = params.inertiaKgM2;
  const momentum = (s: QuadState) =>
    rotate(s.attitude, { x: i.x * s.bodyRateRadS.x, y: i.y * s.bodyRateRadS.y, z: i.z * s.bodyRateRadS.z });
  const energy = ({ bodyRateRadS: w }: QuadState) => (i.x * w.x ** 2 + i.y * w.y ** 2 + i.z * w.z ** 2) / 2;
  // 3600 deg/s of yaw, the fastest kick, with a wobble that Euler's method blows up within seconds.
  const start = quad({ bodyRateRadS: { x: 2, y: 0, z: 20 * Math.PI } });
  const end = fly(start, off, 30);
  expect(energy(end) / energy(start)).toBeCloseTo(1, 3);
  const [from, to] = [momentum(start), momentum(end)];
  expect(Math.hypot(to.x - from.x, to.y - from.y, to.z - from.z) / Math.hypot(from.x, from.y, from.z)).toBeLessThan(0.01);
});

it('a fast spin under a torque comes out as at a hundredth of the step', () => {
  const pushed = { ...off, motorFrontLeft: 3, motorRearLeft: 3 };
  const commands = { ...off, motorFrontLeft: 3 / params.maxThrustN, motorRearLeft: 3 / params.maxThrustN };
  const start = quad({ bodyRateRadS: { x: 2, y: 15, z: 4 }, thrustN: pushed });
  const fine = fly(start, commands, 0.25, params, dtS / 100);
  expectClose(fly(start, commands, 0.25).bodyRateRadS, fine.bodyRateRadS, 1);
});

it('a spin stays bounded by its angular momentum however coarse the step', () => {
  const end = fly(quad({ bodyRateRadS: { x: 300, y: 200, z: 400 } }), off, 60, params, 0.01);
  const i = params.inertiaKgM2;
  const momentum = Math.hypot(i.x * 300, i.y * 200, i.z * 400);
  const w = end.bodyRateRadS;
  expect(Math.hypot(i.x * w.x, i.y * w.y, i.z * w.z) / momentum).toBeCloseTo(1, 6);
});

it('an attitude a little off unit length comes back unit', () => {
  const q = about({ x: 0, y: 0.6, z: 0.8 }, 1);
  const scale = 1 + 1e-6;
  const stretched = { w: q.w * scale, x: q.x * scale, y: q.y * scale, z: q.z * scale };
  const next = stepQuad(quad({ attitude: stretched }), off, params, dtS).attitude;
  expect(Math.hypot(next.w, next.x, next.y, next.z)).toBeCloseTo(1, 14);
});

it.each([
  ['a roll right drifts it right', { x: 1, y: 0, z: 0 }, { x: 0, y: 1 }],
  ['a pitch up drifts it back', { x: 0, y: 1, z: 0 }, { x: -1, y: 0 }],
])('tilted by φ at the level hover command, %s at g sin φ until drag balances it', (_, axis, side) => {
  const phi = 0.3;
  const tilted = quad({ attitude: about(axis, phi), thrustN: hoverThrust });
  const across = Math.sin(phi);
  const down = 1 - Math.cos(phi);

  const first = stepQuad(tilted, hover, params, dtS);
  expectClose(first.velocityMS, { x: side.x * g * across * dtS, y: side.y * g * across * dtS, z: g * down * dtS }, 12);
  expectClose(first.bodyRateRadS, zero, 12);

  const settled = fly(tilted, hover, 20 * dragLagS);
  expectClose(settled.attitude, tilted.attitude, 12);
  expectClose(
    settled.velocityMS,
    { x: side.x * terminalMS * across, y: side.y * terminalMS * across, z: terminalMS * down },
    6,
  );
});

it('the specific force reads −g on body z level at hover', () => {
  expectClose(specificForceMS2(quad({ thrustN: hoverThrust }), params), { x: 0, y: 0, z: -g }, 12);
});

it('the specific force is zero in free fall from rest', () => {
  expectClose(specificForceMS2(quad(), params), zero, 12);
});

it('the specific force points against gravity again at constant velocity', () => {
  const falling = quad({ velocityMS: { x: 0, y: 0, z: terminalMS } });
  expectClose(specificForceMS2(falling, params), { x: 0, y: 0, z: -g }, 12);

  const phi = 0.3;
  const attitude = about({ x: 1, y: 0, z: 0 }, phi);
  const drifting = quad({
    attitude,
    thrustN: hoverThrust,
    velocityMS: { x: 0, y: terminalMS * Math.sin(phi), z: terminalMS * (1 - Math.cos(phi)) },
  });
  expectClose(specificForceMS2(drifting, params), rotateInverse(attitude, { x: 0, y: 0, z: -g }), 12);
});

it('does not mutate its inputs', () => {
  const state = Object.freeze({
    positionM: Object.freeze({ x: 1, y: 2, z: 3 }),
    velocityMS: Object.freeze({ x: 0.1, y: 0.2, z: 0.3 }),
    attitude: Object.freeze(about({ x: 0, y: 1, z: 0 }, 0.2)),
    bodyRateRadS: Object.freeze({ x: 0.5, y: -0.5, z: 1 }),
    thrustN: Object.freeze(hoverThrust),
  });
  const copy = structuredClone(state);
  stepQuad(state, Object.freeze(each(0.7)), params, dtS);
  expect(state).toEqual(copy);
});

it('in still air every step is bit for bit the step without an environment', () => {
  const still: QuadEnvironment = { windMS: { x: 0, y: 0, z: 0 } };
  let a = quad({ attitude: about({ x: 0.6, y: 0, z: 0.8 }, 0.5), velocityMS: { x: 3, y: -0, z: -1 }, bodyRateRadS: { x: 0.4, y: -0.3, z: 2 } });
  let b = a;
  const commands = { motorFrontLeft: 0.6, motorFrontRight: 0.2, motorRearRight: 0.9, motorRearLeft: 0.45 };
  const fields = (s: QuadState) => [s.positionM, s.velocityMS, s.attitude, s.bodyRateRadS, s.thrustN].flatMap((v) => Object.values(v) as number[]);
  for (let k = 0; k < 2000; k++) {
    const forceA = Object.values(specificForceMS2(a, params));
    const forceB = Object.values(specificForceMS2(b, params, still));
    expect(forceB.every((f, i) => Object.is(f, forceA[i]))).toBe(true);
    a = stepQuad(a, commands, params, dtS);
    b = stepQuad(b, commands, params, dtS, still);
    const [fa, fb] = [fields(a), fields(b)];
    expect(fb.every((f, i) => Object.is(f, fa[i])), `step ${k}`).toBe(true);
  }
});

it('level at the hover thrust in a steady wind, it drifts until it moves with the air', () => {
  const windMS = { x: 4, y: -3, z: 0 };
  let state = quad({ thrustN: hoverThrust });
  for (let k = 0; k < Math.round((20 * dragLagS) / dtS); k++) state = stepQuad(state, hover, params, dtS, { windMS });
  expectClose(state.velocityMS, windMS, 6);
  expectClose(state.attitude, level, 12);
});

it('a motor scaled to 0.7 settles at 70 % of its thrust, and the torques follow the thrusts', () => {
  const scaled = { ...params, motorThrustScale: { ...each(1), motorRearRight: 0.7 } };
  const settled = fly(quad(), each(1), 40 * params.motorTimeConstantS, scaled);
  const max = params.maxThrustN;
  expectClose(settled.thrustN, { ...each(max), motorRearRight: 0.7 * max }, 9);
  const next = stepQuad(quad({ thrustN: settled.thrustN }), each(1), scaled, dtS);
  const d = params.armM / Math.SQRT2;
  const i = params.inertiaKgM2;
  const missing = 0.3 * max;
  // With rear-right low, the quad rolls right side down, pitches nose up and yaws nose right: all positive.
  expectClose(
    next.bodyRateRadS,
    { x: ((d * missing) / i.x) * dtS, y: ((d * missing) / i.y) * dtS, z: ((params.yawTorquePerThrustM * missing) / i.z) * dtS },
    9,
  );
});
