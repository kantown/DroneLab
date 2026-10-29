// Spec §4 v3: a flat ground the frame rests on, slides over and bounces off, and the extra thrust
// of a rotor near it.

import type { QuadMotors, QuadParams, QuadState } from './quad';
import { rotate, rotateInverse, type Vec3 } from './rotation';

export interface QuadGround {
  // World NED: positive below the origin.
  zM: number;
  // Coulomb's coefficient.
  friction: number;
  groundEffect: boolean;
}

// Below the friction limit sliding is resisted viscously, per contact point. Yaw is the fastest slip
// mode on the feet, 4 b armM² / I_z = 727 1/s for the default quad, 0.36 per 0.5 ms step; from 275 it
// would oscillate unstably (docs/milestones/m8.md, Ground).
const SLIP_DAMPING_NSM = 50;

// The longest physics step at which every contact mode of the vehicle settles: each mode's rate
// times the step at most 0.5 (docs/milestones/m8.md, Stability). The rates are of small motions on
// the four feet, each foot armM / √2 from both body axes.
export function maxContactStepS(params: QuadParams): number {
  const { massKg: m, inertiaKgM2: inertia, armM, gearStiffnessNM: k, gearDampingNSM: d, gearHeightM: h } = params;
  const b = SLIP_DAMPING_NSM;
  // Σ y² about x, or Σ x² about y, over the feet.
  const leverM2 = 2 * armM * armM;
  const tiltKgM2 = Math.min(inertia.x, inertia.y);
  const rates = [
    // The bounce, √(4k/m), and its damping.
    Math.sqrt((4 * k) / m),
    (4 * d) / m,
    // The rocking on the feet, and its damping.
    Math.sqrt((k * leverM2) / tiltKgM2),
    (d * leverM2) / tiltKgM2,
    // Slip: the feet's velocity is the body's plus the tilt rate times the gear height, so their
    // friction slows both.
    4 * b * (1 / m + (h * h) / tiltKgM2),
    // Yaw slip, the feet armM from the z axis.
    (4 * b * armM * armM) / inertia.z,
  ];
  return 0.5 / Math.max(...rates);
}

// Body FRD, in QuadMotors' order: at the arm tips.
function hubsM(params: QuadParams): Vec3[] {
  const d = params.armM / Math.SQRT2;
  return [
    { x: d, y: -d, z: 0 },
    { x: d, y: d, z: 0 },
    { x: -d, y: d, z: 0 },
    { x: -d, y: -d, z: 0 },
  ];
}

// Body FRD: the motor hubs, then a foot below each, so the frame rests on its feet, its side or its
// back.
export function contactPointsM(params: QuadParams): Vec3[] {
  const hubs = hubsM(params);
  return [...hubs, ...hubs.map((hub) => ({ ...hub, z: params.gearHeightM }))];
}

export interface ContactLoad {
  // World NED.
  forceN: Vec3;
  // Body FRD, about the centre of mass.
  torqueNm: Vec3;
}

// Null while no point touches. Each point below the plane pushes back as a spring and a damper that
// never pull, and slides against friction up to the Coulomb limit.
export function contactLoad(state: QuadState, params: QuadParams, ground: QuadGround): ContactLoad | null {
  const { positionM: p, velocityMS: v, attitude: q, bodyRateRadS: w } = state;
  let load: ContactLoad | null = null;
  for (const r of contactPointsM(params)) {
    const offset = rotate(q, r);
    const depthM = p.z + offset.z - ground.zM;
    if (!(depthM > 0)) continue;
    // ω × r, in body FRD, then to the world.
    const spin = rotate(q, { x: w.y * r.z - w.z * r.y, y: w.z * r.x - w.x * r.z, z: w.x * r.y - w.y * r.x });
    const pointV = { x: v.x + spin.x, y: v.y + spin.y, z: v.z + spin.z };
    const normalN = Math.max(0, params.gearStiffnessNM * depthM + params.gearDampingNSM * pointV.z);
    const slideMS = Math.hypot(pointV.x, pointV.y);
    const frictionN = Math.min(SLIP_DAMPING_NSM * slideMS, ground.friction * normalN);
    const along = slideMS > 0 ? frictionN / slideMS : 0;
    const force = { x: -along * pointV.x, y: -along * pointV.y, z: -normalN };
    const f = rotateInverse(q, force);
    load ??= { forceN: { x: 0, y: 0, z: 0 }, torqueNm: { x: 0, y: 0, z: 0 } };
    load.forceN.x += force.x;
    load.forceN.y += force.y;
    load.forceN.z += force.z;
    load.torqueNm.x += r.y * f.z - r.z * f.y;
    load.torqueNm.y += r.z * f.x - r.x * f.z;
    load.torqueNm.z += r.x * f.y - r.y * f.x;
  }
  return load;
}

// Cheeseman and Bennett (1955): a rotor of radius R at height h above the ground gives
// 1 / (1 − (R / 4h)²) of its thrust out of ground effect. Held at its h = R/2 value of 4/3 below that,
// where the formula leaves its range.
export function groundEffectFactor(heightM: number, propRadiusM: number): number {
  if (!(propRadiusM > 0)) return 1;
  const ratio = propRadiusM / (4 * Math.max(heightM, propRadiusM / 2));
  return 1 / (1 - ratio * ratio);
}

// Each motor's thrust as the ground scales it, in QuadMotors' order. The height is along world z;
// tilt is ignored.
export function groundEffectThrustN(state: QuadState, params: QuadParams, ground: QuadGround): QuadMotors {
  const [frontLeft, frontRight, rearRight, rearLeft] = hubsM(params).map((hub) => {
    const heightM = ground.zM - (state.positionM.z + rotate(state.attitude, hub).z);
    return groundEffectFactor(heightM, params.propRadiusM);
  });
  const t = state.thrustN;
  return {
    motorFrontLeft: t.motorFrontLeft * frontLeft!,
    motorFrontRight: t.motorFrontRight * frontRight!,
    motorRearRight: t.motorRearRight * rearRight!,
    motorRearLeft: t.motorRearLeft * rearLeft!,
  };
}
