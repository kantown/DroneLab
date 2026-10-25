// Spec §4 v1: a quad X as a rigid body in six degrees of freedom, with linear drag and motors that
// lag their commands.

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
  // c in the drag force −c v, in N per m/s.
  dragKgS: number;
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
});

// The command at which four settled motors carry the weight.
export function hoverCommand(params: QuadParams): number {
  return (params.massKg * STANDARD_GRAVITY_MS2) / (4 * params.maxThrustN);
}

// What an accelerometer at the centre of mass reads, in body FRD: thrust and drag over the mass.
export function specificForceMS2(state: QuadState, params: QuadParams): Vec3 {
  return rotateInverse(state.attitude, nonGravityAccelMS2(state, params));
}

// Semi-implicit Euler: the rates and the velocity advance under the forces of the current state,
// then the attitude and the position with the new ones, so an oscillation does not gain energy.
export function stepQuad(state: QuadState, motors: QuadMotors, params: QuadParams, dtS: number): QuadState {
  const { inertiaKgM2: i } = params;
  const w = state.bodyRateRadS;
  const torque = torqueNm(state.thrustN, params);
  // Euler's equations for a diagonal inertia: I ω̇ = τ − ω × Iω.
  const bodyRateRadS = {
    x: w.x + ((torque.x - (i.z - i.y) * w.y * w.z) / i.x) * dtS,
    y: w.y + ((torque.y - (i.x - i.z) * w.z * w.x) / i.y) * dtS,
    z: w.z + ((torque.z - (i.y - i.x) * w.x * w.y) / i.z) * dtS,
  };

  const v = state.velocityMS;
  const a = nonGravityAccelMS2(state, params);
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

function nonGravityAccelMS2(state: QuadState, params: QuadParams): Vec3 {
  const t = state.thrustN;
  const thrust = rotate(state.attitude, {
    x: 0,
    y: 0,
    z: -(t.motorFrontLeft + t.motorFrontRight + t.motorRearRight + t.motorRearLeft),
  });
  const { massKg: m, dragKgS: c } = params;
  const v = state.velocityMS;
  return { x: (thrust.x - c * v.x) / m, y: (thrust.y - c * v.y) / m, z: (thrust.z - c * v.z) / m };
}

// Each motor sits armM / √2 from both body axes. Thrust on the left raises that side into a positive
// roll, at the front into a positive pitch; a clockwise prop's reaction turns the nose left.
function torqueNm(t: QuadMotors, params: QuadParams): Vec3 {
  const d = params.armM / Math.SQRT2;
  const k = params.yawTorquePerThrustM;
  return {
    x: d * (t.motorFrontLeft + t.motorRearLeft - t.motorFrontRight - t.motorRearRight),
    y: d * (t.motorFrontLeft + t.motorFrontRight - t.motorRearRight - t.motorRearLeft),
    z: k * (t.motorFrontRight + t.motorRearLeft - t.motorFrontLeft - t.motorRearRight),
  };
}

// The exponential map of the body rate over the step, on the body side of the attitude.
function advance(q: Quat, w: Vec3, dtS: number): Quat {
  const rateRadS = Math.hypot(w.x, w.y, w.z);
  const half = (rateRadS * dtS) / 2;
  const s = rateRadS > 0 ? Math.sin(half) / rateRadS : 0;
  return normalize(multiply(q, { w: Math.cos(half), x: w.x * s, y: w.y * s, z: w.z * s }));
}

// Exact for a command held over the step, so the lag does not depend on the step.
function settle(thrustN: QuadMotors, motors: QuadMotors, params: QuadParams, dtS: number): QuadMotors {
  const lag = Math.exp(-dtS / params.motorTimeConstantS);
  const next = (t: number, command: number) => {
    const target = Math.min(Math.max(command, 0), 1) * params.maxThrustN;
    return target + (t - target) * lag;
  };
  return {
    motorFrontLeft: next(thrustN.motorFrontLeft, motors.motorFrontLeft),
    motorFrontRight: next(thrustN.motorFrontRight, motors.motorFrontRight),
    motorRearRight: next(thrustN.motorRearRight, motors.motorRearRight),
    motorRearLeft: next(thrustN.motorRearLeft, motors.motorRearLeft),
  };
}
