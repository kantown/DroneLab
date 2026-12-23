// Spec §4: a quad X as a rigid body in six degrees of freedom, with linear drag through the air and
// motors that lag their commands, over an optional ground.

import { contactLoad, groundEffectThrustN, type QuadGround } from './ground';
import { multiply, normalize, rotate, rotateInverse, type Quat, type Vec3 } from './rotation';

export const STANDARD_GRAVITY_MS2 = 9.80665;

// Front-left and rear-right spin clockwise seen from above, front-right and rear-left
// counter-clockwise. Commands in [0, 1].
export interface QuadMotors {
  motorFrontLeft: number;
  motorFrontRight: number;
  motorRearRight: number;
  motorRearLeft: number;
}

// Position and velocity in world NED, body rates in body FRD, each motor's thrust in N.
export interface QuadState {
  positionM: Vec3;
  velocityMS: Vec3;
  attitude: Quat;
  bodyRateRadS: Vec3;
  thrustN: QuadMotors;
}

export interface QuadParams {
  massKg: number;
  // The diagonal of the inertia tensor in body FRD.
  inertiaKgM2: Vec3;
  // From the centre of mass to each motor.
  armM: number;
  // Per motor.
  maxThrustN: number;
  motorTimeConstantS: number;
  // Reaction torque in N m per N of thrust.
  yawTorquePerThrustM: number;
  // c in the drag force −c (v − w), w the wind, in N per m/s.
  dragKgS: number;
  // Each motor's thrust at a full command, as a share of maxThrustN: spec §4 v2's differences
  // between motors, and a weak or dead motor.
  motorThrustScale: QuadMotors;
  // The landing gear: a foot this far below each motor hub, in body z.
  gearHeightM: number;
  // Per contact point.
  gearStiffnessNM: number;
  gearDampingNSM: number;
  // For the ground effect.
  propRadiusM: number;
}

// What the quad meets besides gravity, over a physics step.
export interface QuadEnvironment {
  // World NED: the air's velocity at the quad.
  windMS: Vec3;
  ground?: QuadGround;
}

// About 1 kg on a 400 mm frame with 10-inch props.
export const defaultQuadParams: QuadParams = Object.freeze({
  massKg: 1,
  // Four 55 g motors at the arm tips give 4 m (armM / √2)² ≈ 0.0044 about x and y and twice that
  // about z; the arms, the hub and the battery add the rest.
  inertiaKgM2: Object.freeze({ x: 0.006, y: 0.006, z: 0.011 }),
  armM: 0.2,
  // A thrust-to-weight ratio of 2, so hover sits near half the command with room to correct.
  maxThrustN: 5,
  // Brushless motors on 10-inch props reach a new speed in some tens of milliseconds.
  motorTimeConstantS: 0.03,
  // The prop's torque over its thrust coefficient, typical of 10-inch props.
  yawTorquePerThrustM: 0.016,
  // m / c = 3 s, the drag lag the quad's estimator gains are set for (M3 Decisions); the free-fall
  // terminal velocity m g / c is then about 29 m/s.
  dragKgS: 1 / 3,
  motorThrustScale: Object.freeze({ motorFrontLeft: 1, motorFrontRight: 1, motorRearRight: 1, motorRearLeft: 1 }),
  gearHeightM: 0.1,
  // A 5 mm static sag on four feet: m g / (4 × 0.005).
  gearStiffnessNM: 490,
  // Critically damped bouncing on four feet: 2 √(4 k m) / 4.
  gearDampingNSM: 22,
  // 10-inch props.
  propRadiusM: 0.127,
});

// The command at which four settled motors carry the weight.
export function hoverCommand(params: QuadParams): number {
  return (params.massKg * STANDARD_GRAVITY_MS2) / (4 * params.maxThrustN);
}

// What an accelerometer at the centre of mass reads, in body FRD: thrust, drag and the ground's push
// over the mass.
export function specificForceMS2(state: QuadState, params: QuadParams, environment?: QuadEnvironment): Vec3 {
  return rotateInverse(state.attitude, loads(state, params, environment).accelMS2);
}

// Semi-implicit Euler: the rates and the velocity advance under the forces of the current state,
// then the attitude and the position with the new ones, so an oscillation does not gain energy.
export function stepQuad(state: QuadState, motors: QuadMotors, params: QuadParams, dtS: number, environment?: QuadEnvironment): QuadState {
  const { accelMS2: a, torqueNm: torque } = loads(state, params, environment);
  const bodyRateRadS = turn(state.bodyRateRadS, torque, params.inertiaKgM2, dtS);

  const v = state.velocityMS;
  const velocityMS = {
    x: v.x + a.x * dtS,
    y: v.y + a.y * dtS,
    z: v.z + (a.z + STANDARD_GRAVITY_MS2) * dtS,
  };

  const p = state.positionM;
  return {
    positionM: { x: p.x + velocityMS.x * dtS, y: p.y + velocityMS.y * dtS, z: p.z + velocityMS.z * dtS },
    velocityMS,
    attitude: advance(state.attitude, bodyRateRadS, dtS),
    bodyRateRadS,
    thrustN: settle(state.thrustN, motors, params, dtS),
  };
}

const STILL: Vec3 = Object.freeze({ x: 0, y: 0, z: 0 });

// The acceleration besides gravity in world NED, and the torque in body FRD. Still air subtracts +0
// from the velocity, and the ground adds nothing until a point touches it, so without either this is
// bit for bit the physics before them.
function loads(state: QuadState, params: QuadParams, environment?: QuadEnvironment): { accelMS2: Vec3; torqueNm: Vec3 } {
  const ground = environment?.ground;
  const lift = ground?.groundEffect ? groundEffectThrustN(state, params, ground) : state.thrustN;
  const thrust = rotate(state.attitude, {
    x: 0,
    y: 0,
    z: -(lift.motorFrontLeft + lift.motorFrontRight + lift.motorRearRight + lift.motorRearLeft),
  });
  const { massKg: m, dragKgS: c } = params;
  const v = state.velocityMS;
  const wind = environment?.windMS ?? STILL;
  const force = { x: thrust.x - c * (v.x - wind.x), y: thrust.y - c * (v.y - wind.y), z: thrust.z - c * (v.z - wind.z) };
  const torque = torqueNm(lift, state.thrustN, params);
  const contact = ground && contactLoad(state, params, ground);
  if (contact) {
    force.x += contact.forceN.x;
    force.y += contact.forceN.y;
    force.z += contact.forceN.z;
    torque.x += contact.torqueNm.x;
    torque.y += contact.torqueNm.y;
    torque.z += contact.torqueNm.z;
  }
  return { accelMS2: { x: force.x / m, y: force.y / m, z: force.z / m }, torqueNm: torque };
}

// Each motor sits armM / √2 from both body axes. Thrust on the left raises that side into a positive
// roll, at the front into a positive pitch; a clockwise prop's reaction turns the nose left. The
// reaction is the motor's own thrust's: the ground effect adds lift, not prop drag.
function torqueNm(lift: QuadMotors, t: QuadMotors, params: QuadParams): Vec3 {
  const d = params.armM / Math.SQRT2;
  const k = params.yawTorquePerThrustM;
  return {
    x: d * (lift.motorFrontLeft + lift.motorRearLeft - lift.motorFrontRight - lift.motorRearRight),
    y: d * (lift.motorFrontLeft + lift.motorFrontRight - lift.motorRearRight - lift.motorRearLeft),
    z: k * (t.motorFrontRight + t.motorRearLeft - t.motorFrontLeft - t.motorRearRight),
  };
}

// Euler's method makes a spinning body's wobble grow, by some 4 % a second here at the scenarios' step
// and with the square of the rate above. Every built-in run stays slower, a crash's 11 rad/s included,
// so those runs, and the recordings made of them, keep their bits.
const FAST_SPIN_RAD_S = 15;

// Euler's equations for a diagonal inertia: I ω̇ = τ − ω × Iω.
function turn(w: Vec3, torque: Vec3, i: Vec3, dtS: number): Vec3 {
  if (Math.hypot(w.x, w.y, w.z) > FAST_SPIN_RAD_S) return turnFast(w, torque, i, dtS);
  return {
    x: w.x + ((torque.x - (i.z - i.y) * w.y * w.z) / i.x) * dtS,
    y: w.y + ((torque.y - (i.x - i.z) * w.z * w.x) / i.y) * dtS,
    z: w.z + ((torque.z - (i.y - i.x) * w.x * w.y) / i.z) * dtS,
  };
}

// The same equations as the angular momentum's: in the body it turns by the inverse of the body's own
// rotation, here at the rate of the step's midpoint, between the two halves of the torque. A rotation
// keeps its length, so only a torque adds to it and the rates stay bounded at any speed and step.
function turnFast(w: Vec3, torque: Vec3, i: Vec3, dtS: number): Vec3 {
  const pushed = (l: Vec3): Vec3 => ({ x: l.x + (torque.x * dtS) / 2, y: l.y + (torque.y * dtS) / 2, z: l.z + (torque.z * dtS) / 2 });
  const rate = (l: Vec3): Vec3 => ({ x: l.x / i.x, y: l.y / i.y, z: l.z / i.z });
  const momentum = pushed({ x: i.x * w.x, y: i.y * w.y, z: i.z * w.z });
  const midpoint = rotateInverse(rotation(rate(momentum), dtS / 2), momentum);
  return rate(pushed(rotateInverse(rotation(rate(midpoint), dtS), momentum)));
}

// The exponential map of the body rate over the step.
function rotation(w: Vec3, dtS: number): Quat {
  const rateRadS = Math.hypot(w.x, w.y, w.z);
  const half = (rateRadS * dtS) / 2;
  const s = rateRadS > 0 ? Math.sin(half) / rateRadS : 0;
  return { w: Math.cos(half), x: w.x * s, y: w.y * s, z: w.z * s };
}

// On the body side of the attitude.
function advance(q: Quat, w: Vec3, dtS: number): Quat {
  return normalize(multiply(q, rotation(w, dtS)));
}

// Exact for a command held over the step, so the lag does not depend on the step.
function settle(thrustN: QuadMotors, motors: QuadMotors, params: QuadParams, dtS: number): QuadMotors {
  const lag = Math.exp(-dtS / params.motorTimeConstantS);
  const scale = params.motorThrustScale;
  const next = (t: number, command: number, share: number) => {
    const target = Math.min(Math.max(command, 0), 1) * params.maxThrustN * share;
    return target + (t - target) * lag;
  };
  return {
    motorFrontLeft: next(thrustN.motorFrontLeft, motors.motorFrontLeft, scale.motorFrontLeft),
    motorFrontRight: next(thrustN.motorFrontRight, motors.motorFrontRight, scale.motorFrontRight),
    motorRearRight: next(thrustN.motorRearRight, motors.motorRearRight, scale.motorRearRight),
    motorRearLeft: next(thrustN.motorRearLeft, motors.motorRearLeft, scale.motorRearLeft),
  };
}
