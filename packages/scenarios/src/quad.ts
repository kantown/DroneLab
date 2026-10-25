import {
  FLIGHT_FLAG_FAILSAFE,
  FLIGHT_FLAG_UNALIGNED,
  type ControlTarget,
  type FlightCore,
  type FlightOutput,
  type FlightParams,
  type PidParams,
} from '@dronelab/flight-wasm';
import {
  multiply,
  rotateInverse,
  specificForceMS2,
  STANDARD_GRAVITY_MS2,
  stepQuad,
  type Quat,
  type QuadParams,
  type QuadState,
  type Vec3,
} from '@dronelab/physics';
import { checkImuParams, type ImuParams, type ImuReading } from '@dronelab/sim-sensors';

import { checkEstimatorParams, frozenImuParams, seededImu, wholeRatio } from './common';

export interface QuadCriteria {
  settledFromS: number;
  // The rotation angle between the true tilt and the target's, both on the true heading.
  maxTiltErrorRad: number;
  // Body z.
  maxYawRateErrorRadS: number;
}

export interface QuadImu {
  seed: number;
  params: ImuParams;
}

// Held there at rest until the release: a held rate would read as a constant gyro, pass as still and
// seed a false bias.
export interface QuadInitial {
  positionM: Vec3;
  attitude: Quat;
}

export interface QuadScenario {
  name: string;
  durationS: number;
  physicsDtS: number;
  controlDtS: number;
  initial: QuadInitial;
  // From the first tick the core reports aligned to the one the hand lets go at, a whole number of
  // controller ticks, at least one.
  releaseS: number;
  target: ControlTarget;
  vehicle: QuadParams;
  flight: FlightParams;
  imu: QuadImu;
  criteria: QuadCriteria;
}

// The true state at tS, the target the core was given, what the IMU read there and what the core
// commanded.
export interface QuadSample extends QuadState {
  tS: number;
  // Before the release the body does not move, while the motors follow their commands.
  held: boolean;
  target: ControlTarget;
  imu: ImuReading;
  output: FlightOutput;
}

export interface QuadVerdict {
  passed: boolean;
  failures: string[];
}

// Applied at the start of controller tick `tick`, before the IMU reads the state. A kick changes the
// body rates, as a push would, and the gyro sees it; held, there is nothing to push.
export type QuadEvent =
  | { kind: 'params'; flight: FlightParams }
  | { kind: 'imu'; params: ImuParams }
  | { kind: 'setpoint'; target: ControlTarget }
  | { kind: 'kick'; deltaBodyRateRadS: Vec3 };

export interface QuadEventAt {
  tick: number;
  event: QuadEvent;
}

export interface QuadSim {
  // Index of the next controller tick, at t = tick * controlDtS.
  readonly tick: number;
  readonly done: boolean;
  // Whether the next tick reads the vehicle held.
  readonly held: boolean;
  readonly params: FlightParams;
  readonly imuParams: ImuParams;
  readonly target: ControlTarget;
  readonly samples: readonly QuadSample[];
  // Everything applied so far, scheduled or live, in the order it was applied; replaying it as a
  // schedule reproduces the samples.
  readonly events: readonly QuadEventAt[];
  step(): QuadSample;
  apply(event: QuadEvent): void;
}

const ZERO: Vec3 = Object.freeze({ x: 0, y: 0, z: 0 });

// The core's state belongs to the sim from here on: one live sim per core.
export function createQuadSim(scenario: QuadScenario, core: FlightCore, schedule: readonly QuadEventAt[] = []): QuadSim {
  const { controlDtS, physicsDtS } = scenario;
  const physicsPerControl = wholeRatio(controlDtS, physicsDtS, 'scenario.controlDtS / scenario.physicsDtS');
  const lastTick = wholeRatio(scenario.durationS, controlDtS, 'scenario.durationS / scenario.controlDtS');
  if (!(scenario.releaseS > 0)) throw new Error(`scenario.releaseS must be > 0, got ${scenario.releaseS}`);
  const releaseTicks = wholeRatio(scenario.releaseS, controlDtS, 'scenario.releaseS / scenario.controlDtS');
  checkInitial(scenario.initial, 'scenario.initial');
  checkTarget(scenario.target, 'scenario.target');
  checkVehicle(scenario.vehicle, 'scenario.vehicle');
  checkParams(scenario.flight, 'scenario.flight');
  checkImuParams(scenario.imu.params, 'scenario.imu.params');
  const imu = seededImu(scenario.imu.seed);
  // Copied (and frozen) once checked, so the caller cannot slip an unchecked event in later.
  const plan = schedule.map(({ tick, event }, i) => {
    const previous = schedule[i - 1]?.tick ?? 0;
    if (!Number.isInteger(tick) || tick < previous || tick > lastTick) {
      throw new Error(`schedule[${i}].tick must be a whole tick in [${previous}, ${lastTick}], got ${tick}`);
    }
    checkEvent(event, `schedule[${i}].event`);
    return { tick, event: frozenCopy(event) };
  });

  const vehicle = frozenVehicle(scenario.vehicle);
  let params = frozenParams(scenario.flight);
  let imuParams = frozenImuParams(scenario.imu.params);
  let target = frozenTarget(scenario.target);
  core.setParams(params);
  core.reset();

  let state: QuadState = {
    positionM: { ...scenario.initial.positionM },
    velocityMS: ZERO,
    attitude: { ...scenario.initial.attitude },
    bodyRateRadS: ZERO,
    thrustN: { motorFrontLeft: 0, motorFrontRight: 0, motorRearRight: 0, motorRearLeft: 0 },
  };
  let tick = 0;
  let next = 0;
  // Known once the core aligns.
  let releaseTick: number | undefined;
  const isHeld = () => releaseTick === undefined || tick < releaseTick;
  const samples: QuadSample[] = [];
  const events: QuadEventAt[] = [];

  const apply = (event: QuadEvent) => {
    if (event.kind === 'params') {
      params = event.flight;
      core.setParams(params);
    } else if (event.kind === 'imu') {
      imuParams = event.params;
    } else if (event.kind === 'setpoint') {
      target = event.target;
    } else if (!isHeld()) {
      const w = state.bodyRateRadS;
      const d = event.deltaBodyRateRadS;
      state = { ...state, bodyRateRadS: { x: w.x + d.x, y: w.y + d.y, z: w.z + d.z } };
    }
    events.push(Object.freeze({ tick, event }));
  };
  const applyScheduled = () => {
    for (let due = plan[next]; due?.tick === tick; due = plan[++next]) apply(due.event);
  };
  applyScheduled();

  return {
    get tick() {
      return tick;
    },
    get done() {
      return tick > lastTick;
    },
    get held() {
      return isHeld();
    },
    get params() {
      return params;
    },
    get imuParams() {
      return imuParams;
    },
    get target() {
      return target;
    },
    samples,
    events,

    step() {
      if (tick > lastTick) throw new Error(`the run ended at tick ${lastTick}`);
      const held = isHeld();
      // Held still, the vehicle's specific force is the hand's push against gravity.
      const specific = held ? rotateInverse(state.attitude, { x: 0, y: 0, z: -STANDARD_GRAVITY_MS2 }) : specificForceMS2(state, vehicle);
      const reading = imu.sense({ bodyRateRadS: state.bodyRateRadS, specificForceMS2: specific }, imuParams);
      const output = core.update(reading, target, controlDtS);
      if (releaseTick === undefined && (output.flags & FLIGHT_FLAG_UNALIGNED) === 0) releaseTick = tick + releaseTicks;
      const sample = { ...state, tS: tick * controlDtS, held, target, imu: reading, output };
      samples.push(sample);

      if (tick < lastTick) {
        // Zero-order hold: the motors keep this command until the next controller tick.
        for (let i = 0; i < physicsPerControl; i++) {
          const stepped = stepQuad(state, output, vehicle, physicsDtS);
          state = held ? { ...state, thrustN: stepped.thrustN } : stepped;
        }
      }
      tick++;
      applyScheduled();
      return sample;
    },

    apply(event) {
      if (tick > lastTick) throw new Error(`the run ended at tick ${lastTick}`);
      checkEvent(event, 'event');
      apply(frozenCopy(event));
    },
  };
}

export function runQuadScenario(scenario: QuadScenario, core: FlightCore, schedule: readonly QuadEventAt[] = []): QuadSample[] {
  const sim = createQuadSim(scenario, core, schedule);
  while (!sim.done) sim.step();
  return [...sim.samples];
}

const vec = (path: string, get: (s: QuadSample) => Vec3) =>
  (['x', 'y', 'z'] as const).map((axis) => [`${path}.${axis}`, (s: QuadSample) => get(s)[axis]] as const);
const quat = (path: string, get: (s: QuadSample) => Quat) =>
  (['w', 'x', 'y', 'z'] as const).map((part) => [`${path}.${part}`, (s: QuadSample) => get(s)[part]] as const);
const MOTORS = ['motorFrontLeft', 'motorFrontRight', 'motorRearRight', 'motorRearLeft'] as const;
const pid = (path: string, get: (s: QuadSample) => FlightOutput['rollRatePid']) =>
  (['p', 'i', 'd', 'out'] as const).map((term) => [`${path}.${term}`, (s: QuadSample) => get(s)[term]] as const);

// Every number a sample holds, by path.
export const QUAD_SAMPLE_FIELDS: readonly (readonly [string, (s: QuadSample) => number])[] = [
  ['tS', (s) => s.tS],
  ...vec('positionM', (s) => s.positionM),
  ...vec('velocityMS', (s) => s.velocityMS),
  ...quat('attitude', (s) => s.attitude),
  ...vec('bodyRateRadS', (s) => s.bodyRateRadS),
  ...MOTORS.map((m) => [`thrustN.${m}`, (s: QuadSample) => s.thrustN[m]] as const),
  ...(['rollRad', 'pitchRad', 'yawRateRadS', 'throttle'] as const).map((k) => [`target.${k}`, (s: QuadSample) => s.target[k]] as const),
  ...vec('imu.gyroRadS', (s) => s.imu.gyroRadS),
  ...vec('imu.accelMS2', (s) => s.imu.accelMS2),
  ...MOTORS.map((m) => [`output.${m}`, (s: QuadSample) => s.output[m]] as const),
  ...vec('output.rateSetpointRadS', (s) => s.output.rateSetpointRadS),
  ...pid('output.rollRatePid', (s) => s.output.rollRatePid),
  ...pid('output.pitchRatePid', (s) => s.output.pitchRatePid),
  ...pid('output.yawRatePid', (s) => s.output.yawRatePid),
  ['output.flags', (s) => s.output.flags],
  ...quat('output.attitude', (s) => s.output.attitude),
  ...vec('output.gyroBiasRadS', (s) => s.output.gyroBiasRadS),
];

export function evaluateQuadRun(samples: readonly QuadSample[], criteria: QuadCriteria): QuadVerdict {
  const inUnit = (x: number) => x >= 0 && x <= 1;
  const settled = (s: QuadSample) => s.tS >= criteria.settledFromS;
  const checks: [string, (s: QuadSample) => boolean][] = [
    ['finite values', (s) => QUAD_SAMPLE_FIELDS.every(([, get]) => Number.isFinite(get(s)))],
    ['motors in [0, 1]', (s) => MOTORS.every((m) => inUnit(s.output[m]))],
    ['no failsafe', (s) => (s.output.flags & FLIGHT_FLAG_FAILSAFE) === 0],
    ['aligned when settled', (s) => !settled(s) || (s.output.flags & FLIGHT_FLAG_UNALIGNED) === 0],
    ['settled tilt error', (s) => !settled(s) || tiltErrorRad(s.attitude, s.target) < criteria.maxTiltErrorRad],
    [
      'settled yaw rate error',
      (s) => !settled(s) || Math.abs(s.bodyRateRadS.z - s.target.yawRateRadS) < criteria.maxYawRateErrorRadS,
    ],
  ];

  const failures = checks.flatMap(([name, ok]) => {
    const bad = samples.find((s) => !ok(s));
    return bad ? [`${name} violated at t=${bad.tS.toFixed(3)} s`] : [];
  });
  if (!samples.some(settled)) failures.push(`no samples at or after t=${criteria.settledFromS} s`);

  return { passed: failures.length === 0, failures };
}

export interface Tilt {
  rollRad: number;
  pitchRad: number;
}

// Roll and pitch as the core reads them: the tilt left once the heading is taken out, as a rotation
// vector on the heading's forward and right axes, so a nose-up pitch past vertical stays a pitch.
export function tiltRad(attitude: Quat): Tilt {
  const v = rotationVector(swingOf(attitude));
  return { rollRad: v.x, pitchRad: v.y };
}

// The rotation angle from the attitude's tilt to the target's, the target on the attitude's heading
// as the core builds it.
export function tiltErrorRad(attitude: Quat, target: Tilt): number {
  const swing = swingOf(attitude);
  const error = multiply({ w: swing.w, x: -swing.x, y: -swing.y, z: -swing.z }, swingFrom(target));
  return 2 * Math.atan2(Math.hypot(error.x, error.y, error.z), Math.abs(error.w));
}

// q = twist * swing, the twist about world down. Upside down the twist vanishes, any heading is as
// good, and q is already a horizontal half turn.
function swingOf(q: Quat): Quat {
  const n = Math.hypot(q.w, q.z);
  if (!(n > 1e-6)) return q;
  return multiply({ w: q.w / n, x: 0, y: 0, z: -q.z / n }, q);
}

function swingFrom({ rollRad, pitchRad }: Tilt): Quat {
  const angle = Math.hypot(rollRad, pitchRad);
  if (!(angle > 0)) return { w: 1, x: 0, y: 0, z: 0 };
  const s = Math.sin(angle / 2) / angle;
  return { w: Math.cos(angle / 2), x: rollRad * s, y: pitchRad * s, z: 0 };
}

// Axis times angle, the short way round.
function rotationVector(q: Quat): Vec3 {
  const sign = q.w < 0 ? -1 : 1;
  const s = Math.hypot(q.x, q.y, q.z);
  if (!(s > 0)) return ZERO;
  const k = (sign * 2 * Math.atan2(s, Math.abs(q.w))) / s;
  return { x: q.x * k, y: q.y * k, z: q.z * k };
}

function frozenCopy(event: QuadEvent): QuadEvent {
  switch (event.kind) {
    case 'params':
      return Object.freeze({ kind: 'params', flight: frozenParams(event.flight) });
    case 'imu':
      return Object.freeze({ kind: 'imu', params: frozenImuParams(event.params) });
    case 'setpoint':
      return Object.freeze({ kind: 'setpoint', target: frozenTarget(event.target) });
    case 'kick':
      return Object.freeze({ kind: 'kick', deltaBodyRateRadS: Object.freeze({ ...event.deltaBodyRateRadS }) });
  }
}

function frozenTarget(target: ControlTarget): ControlTarget {
  const { rollRad, pitchRad, yawRateRadS, throttle } = target;
  return Object.freeze({ rollRad, pitchRad, yawRateRadS, throttle });
}

function frozenParams(flight: FlightParams): FlightParams {
  return Object.freeze({
    angleKp: flight.angleKp,
    tiltRateLimitRadS: flight.tiltRateLimitRadS,
    rollRate: Object.freeze({ ...flight.rollRate }),
    pitchRate: Object.freeze({ ...flight.pitchRate }),
    yawRate: Object.freeze({ ...flight.yawRate }),
    dCutoffHz: flight.dCutoffHz,
    attitude: Object.freeze({ ...flight.attitude }),
  });
}

function frozenVehicle(vehicle: QuadParams): QuadParams {
  return Object.freeze({ ...vehicle, inertiaKgM2: Object.freeze({ ...vehicle.inertiaKgM2 }) });
}

function checkEvent(event: QuadEvent, what: string) {
  switch (event.kind) {
    case 'params':
      return checkParams(event.flight, `${what}.flight`);
    case 'imu':
      return checkImuParams(event.params, `${what}.params`);
    case 'setpoint':
      return checkTarget(event.target, `${what}.target`);
    case 'kick':
      return checkVec(event.deltaBodyRateRadS, `${what}.deltaBodyRateRadS`);
    default:
      throw new Error(`${what}: unknown kind ${String((event as { kind: unknown }).kind)}`);
  }
}

function checkVec(v: Vec3, what: string) {
  for (const axis of ['x', 'y', 'z'] as const) {
    if (!Number.isFinite(v[axis])) throw new Error(`${what}.${axis} must be finite, got ${v[axis]}`);
  }
}

// The physics normalises the attitude it steps, but the held IMU rotates gravity by it as it is.
function checkInitial(initial: QuadInitial, what: string) {
  checkVec(initial.positionM, `${what}.positionM`);
  const { w, x, y, z } = initial.attitude;
  const norm = Math.hypot(w, x, y, z);
  if (!(Math.abs(norm - 1) <= 1e-9)) throw new Error(`${what}.attitude must be a unit quaternion, got a norm of ${norm}`);
}

// A target that is not finite makes the core fail safe: a scenario asking for one is a mistake.
function checkTarget(target: ControlTarget, what: string) {
  for (const key of ['rollRad', 'pitchRad', 'yawRateRadS', 'throttle'] as const) {
    if (!Number.isFinite(Math.fround(target[key]))) throw new Error(`${what}.${key} must be finite as float32, got ${target[key]}`);
  }
}

function checkVehicle(vehicle: QuadParams, what: string) {
  const positive = [
    ['massKg', vehicle.massKg],
    ['inertiaKgM2.x', vehicle.inertiaKgM2.x],
    ['inertiaKgM2.y', vehicle.inertiaKgM2.y],
    ['inertiaKgM2.z', vehicle.inertiaKgM2.z],
    ['motorTimeConstantS', vehicle.motorTimeConstantS],
  ] as const;
  for (const [key, value] of positive) {
    if (!(value > 0 && Number.isFinite(value))) throw new Error(`${what}.${key} must be > 0 and finite, got ${value}`);
  }
  for (const key of ['armM', 'maxThrustN', 'yawTorquePerThrustM', 'dragKgS'] as const) {
    if (!(vehicle[key] >= 0 && Number.isFinite(vehicle[key]))) throw new Error(`${what}.${key} must be >= 0 and finite, got ${vehicle[key]}`);
  }
}

const PID_KEYS = ['kp', 'ki', 'kd', 'iLimit', 'outLimit'] as const satisfies readonly (keyof PidParams)[];

// The core holds params as float32, where a double past ~3.4e38 is already Infinity. Stricter than
// the core on the angle loop and the filter, which read a negative limit or cutoff as 0.
function checkParams(flight: FlightParams, what: string) {
  for (const key of ['angleKp', 'tiltRateLimitRadS', 'dCutoffHz'] as const) {
    if (!(flight[key] >= 0 && Number.isFinite(Math.fround(flight[key])))) {
      throw new Error(`${what}.${key} must be >= 0 and finite as float32, got ${flight[key]}`);
    }
  }
  for (const loop of ['rollRate', 'pitchRate', 'yawRate'] as const) {
    for (const key of PID_KEYS) {
      if (!Number.isFinite(Math.fround(flight[loop][key]))) {
        throw new Error(`${what}.${loop}.${key} must be finite as float32, got ${flight[loop][key]}`);
      }
    }
  }
  checkEstimatorParams(flight.attitude, `${what}.attitude`);
}
