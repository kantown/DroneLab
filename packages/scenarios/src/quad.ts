import {
  FLIGHT_FLAG_FAILSAFE,
  FLIGHT_FLAG_UNALIGNED,
  FLIGHT_MISSION_CAPACITY,
  FLIGHT_MODE_ALTITUDE,
  FLIGHT_MODE_ANGLE,
  FLIGHT_MODE_POSITION,
  SENSOR_FRESH_BARO,
  SENSOR_FRESH_GPS,
  SENSOR_FRESH_MAG,
  type ControlTarget,
  type FlightCore,
  type FlightOutput,
  type FlightParams,
  type NavigationParams,
  type PidParams,
  type PositionParams,
  type SensorFrame,
  type Waypoint,
} from '@dronelab/flight-wasm';
import {
  checkOrigin,
  checkWindParams,
  contactLoad,
  contactPointsM,
  createWind,
  fromBinaryAngle,
  maxContactStepS,
  multiply,
  nedFromGeodetic,
  rotate,
  rotateInverse,
  specificForceMS2,
  STANDARD_GRAVITY_MS2,
  stepQuad,
  stillAir,
  toBinaryAngle,
  type Geodetic,
  type Quat,
  type QuadGround,
  type QuadMotors,
  type QuadParams,
  type QuadState,
  type Vec3,
  type WindParams,
} from '@dronelab/physics';
import {
  checkBaroParams,
  checkGpsParams,
  checkImuParams,
  checkMagParams,
  createBarometer,
  createGps,
  createMagnetometer,
  createRng,
  dipoleField,
  type BaroParams,
  type BaroReading,
  type GpsFix,
  type GpsParams,
  type ImuParams,
  type ImuReading,
  type MagParams,
  type MagReading,
} from '@dronelab/sim-sensors';

import { checkAtLeastZero, checkEstimatorParams, checkFinite32, frozenImuParams, seeded, seededImu, wholeRatio } from './common';
import { parseMode, type ImuEstimatorParams } from './parse';

// Latitudes and longitudes are radians here, as files hold them; the boundary gives the core binary
// angles.
export interface QuadTarget extends Omit<ControlTarget, 'latitudeBam' | 'longitudeBam'> {
  latitudeRad: number;
  longitudeRad: number;
}

// Above home.
export interface QuadWaypoint extends Omit<Waypoint, 'latitudeBam' | 'longitudeBam'> {
  latitudeRad: number;
  longitudeRad: number;
}

export interface QuadOutput extends Omit<FlightOutput, 'homeLatitudeBam' | 'homeLongitudeBam'> {
  homeLatitudeRad: number;
  homeLongitudeRad: number;
}

// What the M3 runs and version 1 files set: angle mode on the IMU alone.
export type AngleTarget = Pick<ControlTarget, 'rollRad' | 'pitchRad' | 'yawRateRadS' | 'throttle'>;
export interface AngleFlightParams extends Omit<FlightParams, 'attitude' | 'position' | 'navigation'> {
  attitude: ImuEstimatorParams;
}

// Angle mode reads none of the fields it leaves at 0.
export function angleTarget({ rollRad, pitchRad, yawRateRadS, throttle }: AngleTarget): QuadTarget {
  return { rollRad, pitchRad, yawRateRadS, throttle, mode: FLIGHT_MODE_ANGLE, climbRateMS: 0, latitudeRad: 0, longitudeRad: 0, altitudeM: 0, headingRad: 0 };
}

// What M3's core did not have, off: no heading from the magnetometer, no acceleration compensation,
// no position estimate and no navigation.
export function angleFlightParams(flight: AngleFlightParams): FlightParams {
  const pid = (): PidParams => ({ kp: 0, ki: 0, kd: 0, iLimit: 0, outLimit: 0 });
  return {
    ...flight,
    attitude: { ...flight.attitude, magKp: 0, magMinHorizontalUt: 0, declinationRad: 0, magOffsetUt: { x: 0, y: 0, z: 0 }, magTimeoutS: 0, compensatedKp: 0 },
    position: { horizontalTauS: 0, verticalTauS: 0, gpsTimeoutS: 0, baroTimeoutS: 0, accelerationCutoffHz: 0 },
    navigation: {
      positionKp: 0,
      velocity: pid(),
      altitudeKp: 0,
      climb: pid(),
      hoverThrottle: 0,
      minCollective: 0,
      maxSpeedMS: 0,
      maxClimbMS: 0,
      maxDescentMS: 0,
      maxDescentAccelerationMS2: 0,
      maxTiltRad: 0,
      headingKp: 0,
      maxYawRateRadS: 0,
      acceptanceRadiusM: 0,
    },
  };
}

export interface QuadCriteria {
  settledFromS: number;
  // The rotation angle between the true tilt and the target's, both on the true heading.
  maxTiltErrorRad: number;
  // Body z.
  maxYawRateErrorRadS: number;
  // The navigation checks, each judged only when set. The position ones only in POSITION: the true
  // position against the target's, horizontally from the origin, so off by the GPS's error, and the
  // altitude above the start.
  maxPositionErrorM?: number;
  maxAltitudeErrorM?: number;
  // The rotation angle between the true tilt and the core's estimate of it.
  maxEstimateErrorRad?: number;
  // True, upwards.
  maxClimbMS?: number;
  // Downward, at each touchdown: the velocity of the sample before the first in contact.
  maxTouchdownSpeedMS?: number;
  // In ALTITUDE, once a climb or descent stops: how far the quad goes on past the altitude it holds
  // when the hold ends, so a hold long enough to settle.
  maxAltitudeOvershootM?: number;
  mission?: QuadMissionCriteria;
}

// Judged on the core's estimate, from home, as the core flies the waypoints: the index steps through
// them in order and the last is reached within the acceptance radius. A leg runs from the release, or
// from reaching the waypoint before. The overshoot is how far past a waypoint, along its leg, the
// quad goes before it reaches the next, beyond where the leg it flies then takes it that way: a route
// that goes straight on or turns by less than 90 degrees leads past the waypoint. Each mission loaded
// starts the order and the leg anew, from the waypoint it names and where the estimate is.
export interface QuadMissionCriteria {
  maxLegS: number;
  maxOvershootM: number;
}

// What the navigation checks judge a run against besides its samples; a scenario has each.
export interface QuadRunContext {
  // Where a POSITION target's latitude and longitude are measured from.
  origin?: Geodetic;
  // The waypoints loaded at tick 0, and the params whose acceptance radius reached them.
  mission?: readonly QuadWaypoint[];
  flight?: FlightParams;
  // The run's events, whose missions load in their ticks: samples[i] is the one at tick i.
  events?: readonly QuadEventAt[];
  // A real-time HIL run's outputs hold only the motors and the flags, and NaN, unknown, elsewhere
  // (docs/milestones/m7.md, Real-time).
  realTime?: boolean;
}

export interface QuadSensor<P> {
  seed: number;
  params: P;
}

export type QuadImu = QuadSensor<ImuParams>;

// Seeded as a sensor is.
export type QuadWind = QuadSensor<WindParams>;

// The reference parts' rates: a u-blox M8's fixes, an MS5611's pressure and temperature pair at its
// finest oversampling, an HMC5883L in single-measurement mode. Each is a whole number of the
// built-in 2 ms controller ticks.
export const QUAD_SENSOR_RATES_HZ = Object.freeze({ gps: 10, baro: 50, mag: 100 });

// The navigation sensors as the core got them. Each holds its latest reading, zero before the
// first, and counts only in a tick that sets its fresh bit.
export interface QuadSensors {
  // Body FRD.
  magUt: Vec3;
  pressurePa: number;
  gps: QuadGpsFix;
  // SENSOR_FRESH_* bits.
  fresh: number;
}

export interface QuadGpsFix {
  latitudeRad: number;
  longitudeRad: number;
  // World NED.
  velocityMS: Vec3;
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
  target: QuadTarget;
  vehicle: QuadParams;
  flight: FlightParams;
  imu: QuadImu;
  // Where world NED starts. Each navigation sensor reads relative to it, so any of them needs it:
  // the GPS its position, the barometer its altitude above sea level and the magnetometer the field
  // there.
  origin?: Geodetic;
  gps?: QuadSensor<GpsParams>;
  baro?: QuadSensor<BaroParams>;
  mag?: QuadSensor<MagParams>;
  // Loaded after the core's reset, to be flown from the first; without one the core's is empty.
  mission?: QuadWaypoint[];
  // Every run has air: without this it is still, with seed 0, so a wind event needs nothing here.
  wind?: QuadWind;
  // A plane under the quad; without one nothing stops a fall.
  ground?: QuadGround;
  criteria: QuadCriteria;
  // Ticks a seeded whole number of physics steps apart, from minS to maxS, in place of controlDtS
  // (docs/milestones/m8.md, Control-loop jitter). A schedule still names ticks, which are then not
  // times.
  controlJitter?: QuadControlJitter;
}

export interface QuadControlJitter {
  seed: number;
  minS: number;
  maxS: number;
}

// The true state at tS, the target the core was given, what the sensors read there and what the
// core commanded.
export interface QuadSample extends QuadState {
  tS: number;
  // Before the release the body does not move, while the motors follow their commands.
  held: boolean;
  target: QuadTarget;
  imu: ImuReading;
  sensors: QuadSensors;
  output: QuadOutput;
  // World NED: the air at the quad.
  windMS: Vec3;
  // Whether any point of the frame touches the ground.
  contact: boolean;
}

export interface QuadVerdict {
  passed: boolean;
  failures: string[];
}

// Applied at the start of controller tick `tick`, before the sensors read the state. A kick changes
// the body rates, as a push would, and the gyro sees it; held, there is nothing to push. A sensor's
// params need that sensor in the scenario.
export type QuadEvent =
  | { kind: 'params'; flight: FlightParams }
  | { kind: 'imu'; params: ImuParams }
  | { kind: 'gps'; params: GpsParams }
  | { kind: 'baro'; params: BaroParams }
  | { kind: 'mag'; params: MagParams }
  | { kind: 'setpoint'; target: QuadTarget }
  | { kind: 'kick'; deltaBodyRateRadS: Vec3 }
  | { kind: 'wind'; params: WindParams }
  // A share of maxThrustN per motor, as the vehicle's motorThrustScale: a weak or dead motor.
  | { kind: 'motors'; thrustScale: QuadMotors }
  // Loaded into the core in its tick. `current` is the waypoint to fly next: only the editor knows
  // which one an edit removed or inserted.
  | { kind: 'mission'; waypoints: QuadWaypoint[]; current: number };

export interface QuadEventAt {
  tick: number;
  event: QuadEvent;
}

// What the sim calls on any core besides the update.
export type CoreControl = Pick<FlightCore, 'setParams' | 'reset' | 'loadMission'>;

// A core whose output comes back later, as a board's does over a link (docs/milestones/m7.md).
export interface AsyncFlightCore extends CoreControl {
  update(sensors: SensorFrame, target: ControlTarget, dt: number): Promise<FlightOutput>;
  readonly coreId: number;
  readonly sourceId: number;
  readonly platform: number;
}

// One tick's update, as the core is to be called with it.
export interface CoreCall {
  sensors: SensorFrame;
  target: ControlTarget;
  dtS: number;
}

export interface QuadSim {
  // Index of the next controller tick, at t = tick * controlDtS unless the loop jitters.
  readonly tick: number;
  readonly done: boolean;
  // Whether the next tick reads the vehicle held.
  readonly held: boolean;
  readonly params: FlightParams;
  readonly vehicle: QuadParams;
  readonly imuParams: ImuParams;
  readonly windParams: WindParams;
  // Undefined for a sensor the scenario leaves out.
  readonly gpsParams: GpsParams | undefined;
  readonly baroParams: BaroParams | undefined;
  readonly magParams: MagParams | undefined;
  readonly target: QuadTarget;
  // The waypoints last loaded; the one the core flies next is in each output.
  readonly mission: readonly QuadWaypoint[];
  readonly samples: readonly QuadSample[];
  // Everything applied so far, scheduled or live, in the order it was applied; replaying it as a
  // schedule reproduces the samples.
  readonly events: readonly QuadEventAt[];
  // Reads the sensors for this tick once: called again before advance(), it gives the same call.
  sense(): CoreCall;
  // Takes the core's output for the call sense() gave and moves to the next tick.
  advance(output: FlightOutput): QuadSample;
  // advance() with the output of a synchronous core.
  step(): QuadSample;
  // Between sense() and advance() it waits for the next tick, and is recorded there.
  apply(event: QuadEvent): void;
}

// The sim of a core that cannot answer at once: its ticks go through sense() and advance().
export type QuadSimHalves = Omit<QuadSim, 'step'>;

interface Sensed {
  call: CoreCall;
  held: boolean;
  target: QuadTarget;
  imu: ImuReading;
  sensors: QuadSensors;
  windMS: Vec3;
  contact: boolean;
}

const ZERO: Vec3 = Object.freeze({ x: 0, y: 0, z: 0 });

// The core's state belongs to the sim from here on: one live sim per core.
export function createQuadSim(scenario: QuadScenario, core: FlightCore, schedule?: readonly QuadEventAt[]): QuadSim;
export function createQuadSim(scenario: QuadScenario, core: CoreControl, schedule?: readonly QuadEventAt[]): QuadSimHalves;
export function createQuadSim(scenario: QuadScenario, core: CoreControl, schedule: readonly QuadEventAt[] = []): QuadSim {
  const { controlDtS, physicsDtS } = scenario;
  const physicsPerControl = wholeRatio(controlDtS, physicsDtS, 'scenario.controlDtS / scenario.physicsDtS');
  const nominalLastTick = wholeRatio(scenario.durationS, controlDtS, 'scenario.durationS / scenario.controlDtS');
  if (!(scenario.releaseS > 0)) throw new Error(`scenario.releaseS must be > 0, got ${scenario.releaseS}`);
  const releaseTicks = wholeRatio(scenario.releaseS, controlDtS, 'scenario.releaseS / scenario.controlDtS');
  const timing = controlTiming(scenario, physicsPerControl, nominalLastTick, releaseTicks);
  const { lastTick } = timing;
  checkInitial(scenario.initial, 'scenario.initial');
  checkTarget(scenario.target, 'scenario.target');
  checkVehicle(scenario.vehicle, 'scenario.vehicle');
  const ground = scenario.ground && Object.freeze({ ...scenario.ground });
  if (ground) checkGround(ground, scenario, 'scenario.ground');
  if (scenario.wind) checkWindParams(scenario.wind.params, 'scenario.wind.params');
  const wind = seeded('scenario.wind', () => createWind(scenario.wind?.seed ?? 0));
  checkParams(scenario.flight, 'scenario.flight');
  checkImuParams(scenario.imu.params, 'scenario.imu.params');
  const imu = seededImu(scenario.imu.seed);
  const sensors = navigationSensors(scenario);
  const { gps, baro, mag } = sensors;
  checkMission(scenario.mission ?? [], 'scenario.mission');
  // Copied (and frozen) once checked, so the caller cannot slip an unchecked event in later.
  const plan = schedule.map(({ tick, event }, i) => {
    const previous = schedule[i - 1]?.tick ?? 0;
    if (!Number.isInteger(tick) || tick < previous || tick > lastTick) {
      throw new Error(`schedule[${i}].tick must be a whole tick in [${previous}, ${lastTick}], got ${tick}`);
    }
    checkEvent(event, `schedule[${i}].event`, sensors);
    return { tick, event: frozenCopy(event) };
  });

  let vehicle = frozenVehicle(scenario.vehicle);
  let params = frozenParams(scenario.flight);
  let imuParams = frozenImuParams(scenario.imu.params);
  let windParams = frozenWindParams(scenario.wind?.params ?? stillAir);
  let target = frozenTarget(scenario.target);
  let mission: readonly QuadWaypoint[] = frozenWaypoints(scenario.mission ?? []);
  const load = (waypoints: readonly QuadWaypoint[], current: number) => {
    // The sim checks a mission as the core does, so a refusal means the two disagree.
    if (!core.loadMission(waypoints.map(coreWaypoint), current)) throw new Error('the core refused a mission the sim accepted');
    mission = waypoints;
  };
  core.setParams(params);
  core.reset();
  load(mission, 0);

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
  let sensed: Sensed | undefined;
  const deferred: QuadEvent[] = [];
  // The air over the next physics step, drawn once a tick's sensors or its first step need it, so
  // with the params in force at the tick.
  let air: Vec3 | undefined;
  const nextAir = () => (air ??= wind.step(windParams, physicsDtS));
  const read = <P, R>(sensor: Sensor<P, R> | undefined, fresh: number) => {
    if (!sensor || !timing.due(tick, sensor.every)) return 0;
    const reading = sensor.sense(state, sensor.params);
    if (!reading) return 0;
    sensor.latest = reading;
    return fresh;
  };

  const apply = (event: QuadEvent) => {
    switch (event.kind) {
      case 'params':
        params = event.flight;
        core.setParams(params);
        break;
      case 'imu':
        imuParams = event.params;
        break;
      // checkEvent turned away a sensor's params when the scenario has no such sensor.
      case 'gps':
        gps!.params = event.params;
        break;
      case 'baro':
        baro!.params = event.params;
        break;
      case 'mag':
        mag!.params = event.params;
        break;
      case 'wind':
        windParams = event.params;
        break;
      case 'motors':
        vehicle = frozenVehicle({ ...vehicle, motorThrustScale: event.thrustScale });
        break;
      case 'setpoint':
        target = event.target;
        break;
      case 'mission':
        load(event.waypoints, event.current);
        break;
      case 'kick':
        if (!isHeld()) {
          const w = state.bodyRateRadS;
          const d = event.deltaBodyRateRadS;
          state = { ...state, bodyRateRadS: { x: w.x + d.x, y: w.y + d.y, z: w.z + d.z } };
        }
    }
    events.push(Object.freeze({ tick, event }));
  };
  const applyScheduled = () => {
    for (let due = plan[next]; due?.tick === tick; due = plan[++next]) apply(due.event);
  };
  applyScheduled();

  const sense = (): CoreCall => {
    if (tick > lastTick) throw new Error(`the run ended at tick ${lastTick}`);
    if (sensed) return sensed.call;
    const held = isHeld();
    const windMS = nextAir();
    // Held still, the vehicle's specific force is the hand's push against gravity.
    const specific = held
      ? rotateInverse(state.attitude, { x: 0, y: 0, z: -STANDARD_GRAVITY_MS2 })
      : specificForceMS2(state, vehicle, { windMS, ground });
    const reading = imu.sense({ bodyRateRadS: state.bodyRateRadS, specificForceMS2: specific }, imuParams);
    const fresh = read(mag, SENSOR_FRESH_MAG) | read(baro, SENSOR_FRESH_BARO) | read(gps, SENSOR_FRESH_GPS);
    const magUt = mag?.latest.fieldUt ?? ZERO;
    const pressurePa = baro?.latest.pressurePa ?? 0;
    const fix = gps?.latest ?? NO_FIX;
    const frame = { gyroRadS: reading.gyroRadS, accelMS2: reading.accelMS2, magUt, pressurePa, gps: fix, fresh };
    const gpsFix = { latitudeRad: fromBinaryAngle(fix.latitudeBam), longitudeRad: fromBinaryAngle(fix.longitudeBam), velocityMS: fix.velocityMS };
    sensed = {
      call: { sensors: frame, target: coreTarget(target), dtS: timing.dtS(tick) },
      held,
      target,
      imu: reading,
      sensors: { magUt, pressurePa, gps: gpsFix, fresh },
      windMS,
      contact: ground !== undefined && contactLoad(state, vehicle, ground) !== null,
    };
    return sensed.call;
  };

  const advance = (raw: FlightOutput): QuadSample => {
    if (!sensed) throw new Error(tick > lastTick ? `the run ended at tick ${lastTick}` : `advance() before sense() at tick ${tick}`);
    const { held, target: tickTarget, imu: reading, sensors: readings, windMS, contact } = sensed;
    sensed = undefined;
    const output = quadOutput(raw);
    if (releaseTick === undefined && (output.flags & FLIGHT_FLAG_UNALIGNED) === 0) releaseTick = timing.releaseTick(tick);
    const sample = { ...state, tS: timing.timeS(tick), held, target: tickTarget, imu: reading, sensors: readings, output, windMS, contact };
    samples.push(sample);

    if (tick < lastTick) {
      // Zero-order hold: the motors keep this command until the next controller tick.
      for (let i = 0, steps = timing.stepsAfter(tick); i < steps; i++) {
        const environment = { windMS: nextAir(), ground };
        air = undefined;
        const stepped = stepQuad(state, output, vehicle, physicsDtS, environment);
        state = held ? { ...state, thrustN: stepped.thrustN } : stepped;
      }
    }
    tick++;
    applyScheduled();
    for (const event of deferred.splice(0)) apply(event);
    return sample;
  };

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
    get vehicle() {
      return vehicle;
    },
    get imuParams() {
      return imuParams;
    },
    get windParams() {
      return windParams;
    },
    get gpsParams() {
      return gps?.params;
    },
    get baroParams() {
      return baro?.params;
    },
    get magParams() {
      return mag?.params;
    },
    get target() {
      return target;
    },
    get mission() {
      return mission;
    },
    samples,
    events,

    sense,
    advance,
    step() {
      const call = sense();
      return advance((core as FlightCore).update(call.sensors, call.target, call.dtS));
    },

    apply(event) {
      if (tick > lastTick) throw new Error(`the run ended at tick ${lastTick}`);
      checkEvent(event, 'event', sensors);
      if (!sensed) apply(frozenCopy(event));
      else if (tick === lastTick) throw new Error(`the run ends with tick ${lastTick}, whose update is out`);
      // The tick's update is out with its sensors and target: the event changes the next one.
      else deferred.push(frozenCopy(event));
    },
  };
}

// When each controller tick runs and the dt its update is given.
interface ControlTiming {
  readonly lastTick: number;
  // Physics steps from the tick to the next.
  stepsAfter(tick: number): number;
  timeS(tick: number): number;
  dtS(tick: number): number;
  // Whether a sensor read every `every` built-in ticks falls due in the tick.
  due(tick: number, every: number): boolean;
  // The first tick no longer held, for a core that aligned in `aligned`.
  releaseTick(aligned: number): number;
}

function controlTiming(scenario: QuadScenario, physicsPerControl: number, lastTick: number, releaseTicks: number): ControlTiming {
  const { controlDtS, physicsDtS, controlJitter } = scenario;
  if (!controlJitter) {
    return {
      lastTick,
      stepsAfter: () => physicsPerControl,
      timeS: (tick) => tick * controlDtS,
      dtS: () => controlDtS,
      due: (tick, every) => tick % every === 0,
      releaseTick: (aligned) => aligned + releaseTicks,
    };
  }
  const [fewest, most] = jitterSteps(controlJitter, physicsDtS, 'scenario.controlJitter');
  const rng = seeded('scenario.controlJitter', () => createRng(controlJitter.seed));
  // The physics step each tick runs at, all drawn here so that the last tick is known.
  const at = [0];
  for (let step = 0, end = lastTick * physicsPerControl; ; ) {
    step += fewest + Math.floor(rng.uniform() * (most - fewest + 1));
    if (step > end) break;
    at.push(step);
  }
  const releaseSteps = releaseTicks * physicsPerControl;
  const period = (every: number, tick: number) => Math.floor(at[tick]! / (every * physicsPerControl));
  return {
    lastTick: at.length - 1,
    stepsAfter: (tick) => at[tick + 1]! - at[tick]!,
    timeS: (tick) => at[tick]! * physicsDtS,
    // The time since the last update, as a board measures it; the first has none before it.
    dtS: (tick) => (tick === 0 ? controlDtS : (at[tick]! - at[tick - 1]!) * physicsDtS),
    // At the first tick at or after each of its periods.
    due: (tick, every) => tick === 0 || period(every, tick) > period(every, tick - 1),
    releaseTick: (aligned) => {
      let tick = aligned;
      while (tick < at.length && at[tick]! < at[aligned]! + releaseSteps) tick++;
      return tick;
    },
  };
}

// The fewest and most physics steps a tick may last, with wholeRatio's tolerance: 0.0029 / 0.0001
// is 28.999999999999996.
export function jitterSteps({ minS, maxS }: QuadControlJitter, physicsDtS: number, what: string): [number, number] {
  if (!(minS > 0 && maxS >= minS && Number.isFinite(maxS))) {
    throw new Error(`${what} must have 0 < minS <= maxS, both finite, got ${minS} and ${maxS}`);
  }
  const fewest = Math.ceil((minS / physicsDtS) * (1 - 1e-9));
  const most = Math.floor((maxS / physicsDtS) * (1 + 1e-9));
  if (fewest > most) throw new Error(`${what} must span a whole number of physics steps of ${physicsDtS} s, got ${minS} to ${maxS} s`);
  return [fewest, most];
}

// One navigation sensor, read every `every` controller ticks; between readings the core is given
// the latest again, not fresh.
interface Sensor<P, R> {
  params: P;
  readonly every: number;
  latest: R;
  sense(state: QuadState, params: P): R | null;
}

const NO_FIX: GpsFix = Object.freeze({ latitudeBam: 0, longitudeBam: 0, velocityMS: ZERO });

interface NavigationSensors {
  gps?: Sensor<GpsParams, GpsFix>;
  baro?: Sensor<BaroParams, BaroReading>;
  mag?: Sensor<MagParams, MagReading>;
}

function navigationSensors(scenario: QuadScenario): NavigationSensors {
  const { gps, baro, mag } = scenario;
  if (!scenario.origin) {
    if (gps || baro || mag) throw new Error('scenario.origin must be given with a GPS, a barometer or a magnetometer, got nothing');
    return {};
  }
  checkOrigin(scenario.origin, 'scenario.origin');
  const { latitudeRad, longitudeRad, altitudeM } = scenario.origin;
  const origin = Object.freeze({ latitudeRad, longitudeRad, altitudeM });
  const every = (sensor: keyof typeof QUAD_SENSOR_RATES_HZ) =>
    wholeRatio(1 / QUAD_SENSOR_RATES_HZ[sensor], scenario.controlDtS, `scenario.${sensor} period (1 / ${QUAD_SENSOR_RATES_HZ[sensor]} Hz) / scenario.controlDtS`);
  const sensors: NavigationSensors = {};
  if (gps) {
    checkGpsParams(gps.params, 'scenario.gps.params');
    const ticks = every('gps');
    const receiver = seeded('scenario.gps', () => createGps(gps.seed, origin, ticks * scenario.controlDtS));
    const sense = (state: QuadState, params: GpsParams) => receiver.sense({ positionM: state.positionM, velocityMS: state.velocityMS }, params);
    sensors.gps = { params: frozenGpsParams(gps.params), every: ticks, latest: NO_FIX, sense };
  }
  if (baro) {
    checkBaroParams(baro.params, 'scenario.baro.params');
    const ticks = every('baro');
    const barometer = seeded('scenario.baro', () => createBarometer(baro.seed));
    const sense = (state: QuadState, params: BaroParams) => barometer.sense({ altitudeM: origin.altitudeM - state.positionM.z }, params);
    sensors.baro = { params: frozenBaroParams(baro.params), every: ticks, latest: { pressurePa: 0 }, sense };
  }
  if (mag) {
    checkMagParams(mag.params, 'scenario.mag.params');
    const ticks = every('mag');
    const magnetometer = seeded('scenario.mag', () => createMagnetometer(mag.seed));
    // Held constant over the flight area.
    const { fieldUt } = dipoleField(origin.latitudeRad, origin.longitudeRad);
    const sense = (state: QuadState, params: MagParams) => magnetometer.sense({ attitude: state.attitude, fieldUt }, params);
    sensors.mag = { params: frozenMagParams(mag.params), every: ticks, latest: { fieldUt: ZERO }, sense };
  }
  return sensors;
}

export function runQuadScenario(scenario: QuadScenario, core: FlightCore, schedule: readonly QuadEventAt[] = []): QuadSample[] {
  const sim = createQuadSim(scenario, core, schedule);
  while (!sim.done) sim.step();
  return [...sim.samples];
}

// One update in flight at a time, so the run is the one runQuadScenario makes on the same outputs.
export async function runQuadScenarioAsync(scenario: QuadScenario, core: AsyncFlightCore, schedule: readonly QuadEventAt[] = []): Promise<QuadSample[]> {
  const sim = createQuadSim(scenario, core, schedule);
  while (!sim.done) {
    const { sensors, target, dtS } = sim.sense();
    sim.advance(await core.update(sensors, target, dtS));
  }
  return [...sim.samples];
}

type Field = readonly [string, (s: QuadSample) => number];

const vec = (path: string, get: (s: QuadSample) => Vec3) => (['x', 'y', 'z'] as const).map((axis): Field => [`${path}.${axis}`, (s) => get(s)[axis]]);
const quat = (path: string, get: (s: QuadSample) => Quat) =>
  (['w', 'x', 'y', 'z'] as const).map((part): Field => [`${path}.${part}`, (s) => get(s)[part]]);
const MOTORS = ['motorFrontLeft', 'motorFrontRight', 'motorRearRight', 'motorRearLeft'] as const;
const pid = (path: string, get: (s: QuadSample) => QuadOutput['rollRatePid']) =>
  (['p', 'i', 'd', 'out'] as const).map((term): Field => [`${path}.${term}`, (s) => get(s)[term]]);

const TARGET_FIELDS = (keys: readonly (keyof QuadTarget)[]) => keys.map((k): Field => [`target.${k}`, (s) => s.target[k]]);
const outputFields = (flags: Field[1]): Field[] => [
  ...MOTORS.map((m): Field => [`output.${m}`, (s) => s.output[m]]),
  ...vec('output.rateSetpointRadS', (s) => s.output.rateSetpointRadS),
  ...pid('output.rollRatePid', (s) => s.output.rollRatePid),
  ...pid('output.pitchRatePid', (s) => s.output.pitchRatePid),
  ...pid('output.yawRatePid', (s) => s.output.yawRatePid),
  ['output.flags', flags],
  ...quat('output.attitude', (s) => s.output.attitude),
  ...vec('output.gyroBiasRadS', (s) => s.output.gyroBiasRadS),
];
const STATE_FIELDS: Field[] = [
  ['tS', (s) => s.tS],
  ...vec('positionM', (s) => s.positionM),
  ...vec('velocityMS', (s) => s.velocityMS),
  ...quat('attitude', (s) => s.attitude),
  ...vec('bodyRateRadS', (s) => s.bodyRateRadS),
  ...MOTORS.map((m): Field => [`thrustN.${m}`, (s) => s.thrustN[m]]),
];
const IMU_FIELDS = [...vec('imu.gyroRadS', (s) => s.imu.gyroRadS), ...vec('imu.accelMS2', (s) => s.imu.accelMS2)];
const ANGLE_TARGET_KEYS = ['rollRad', 'pitchRad', 'yawRateRadS', 'throttle'] as const;

// What a version 2 file recorded: everything before M8's air.
export const QUAD_V2_SAMPLE_FIELDS: readonly Field[] = [
  ...STATE_FIELDS,
  ...TARGET_FIELDS([...ANGLE_TARGET_KEYS, 'mode', 'climbRateMS', 'latitudeRad', 'longitudeRad', 'altitudeM', 'headingRad']),
  ...IMU_FIELDS,
  ...vec('sensors.magUt', (s) => s.sensors.magUt),
  ['sensors.pressurePa', (s) => s.sensors.pressurePa],
  ['sensors.gps.latitudeRad', (s) => s.sensors.gps.latitudeRad],
  ['sensors.gps.longitudeRad', (s) => s.sensors.gps.longitudeRad],
  ...vec('sensors.gps.velocityMS', (s) => s.sensors.gps.velocityMS),
  ['sensors.fresh', (s) => s.sensors.fresh],
  ...outputFields((s) => s.output.flags),
  ...vec('output.positionM', (s) => s.output.positionM),
  ...vec('output.velocityMS', (s) => s.output.velocityMS),
  ...vec('output.velocitySetpointMS', (s) => s.output.velocitySetpointMS),
  ...vec('output.accelerationSetpointMS2', (s) => s.output.accelerationSetpointMS2),
  ...(['tiltTargetRollRad', 'tiltTargetPitchRad', 'headingTargetRad', 'collective', 'missionIndex', 'homeLatitudeRad', 'homeLongitudeRad'] as const).map(
    (k): Field => [`output.${k}`, (s) => s.output[k]],
  ),
];

// Every number a sample holds, by path. Like held, contact is compared on its own.
export const QUAD_SAMPLE_FIELDS: readonly Field[] = [...QUAD_V2_SAMPLE_FIELDS, ...vec('windMS', (s) => s.windMS)];

// What a real-time HIL run knows of a sample: HIL_TICK carries the motors and the flags.
const REAL_TIME_SAMPLE_FIELDS = QUAD_SAMPLE_FIELDS.filter(([path]) => !path.startsWith('output.') || path === 'output.flags' || MOTORS.some((m) => path === `output.${m}`));

// What a version 1 file recorded, with the flags M3 knew: the core now sets flags M3 did not have,
// and a run M3 recorded tells nothing of them.
export const QUAD_V1_SAMPLE_FIELDS: readonly Field[] = [
  ...STATE_FIELDS,
  ...TARGET_FIELDS(ANGLE_TARGET_KEYS),
  ...IMU_FIELDS,
  ...outputFields((s) => s.output.flags & (FLIGHT_FLAG_FAILSAFE | FLIGHT_FLAG_UNALIGNED)),
];

export function evaluateQuadRun(samples: readonly QuadSample[], criteria: QuadCriteria, context: QuadRunContext = {}): QuadVerdict {
  const inUnit = (x: number) => x >= 0 && x <= 1;
  const settled = (s: QuadSample) => s.tS >= criteria.settledFromS;
  const known = context.realTime ? REAL_TIME_SAMPLE_FIELDS : QUAD_SAMPLE_FIELDS;
  const checks: [string, (s: QuadSample, i: number) => boolean][] = [
    ['finite values', (s) => known.every(([, get]) => Number.isFinite(get(s)))],
    ['motors in [0, 1]', (s) => MOTORS.every((m) => inUnit(s.output[m]))],
    ['no failsafe', (s) => (s.output.flags & FLIGHT_FLAG_FAILSAFE) === 0],
    ['aligned when settled', (s) => !settled(s) || (s.output.flags & FLIGHT_FLAG_UNALIGNED) === 0],
    ['settled tilt error', (s) => !settled(s) || tiltErrorRad(s.attitude, s.target) < criteria.maxTiltErrorRad],
    [
      'settled yaw rate error',
      (s) => !settled(s) || Math.abs(s.bodyRateRadS.z - s.target.yawRateRadS) < criteria.maxYawRateErrorRadS,
    ],
  ];
  const failures: string[] = [];
  const holding = (s: QuadSample) => settled(s) && s.target.mode === FLIGHT_MODE_POSITION;
  const within = (name: string, limit: number | undefined, value: (s: QuadSample, i: number) => number, judged = settled) => {
    if (limit !== undefined) checks.push([name, (s, i) => !judged(s) || value(s, i) < limit]);
  };

  const { origin } = context;
  if (criteria.maxPositionErrorM !== undefined && !origin) failures.push('no origin to place the target from');
  within('settled position error', origin && criteria.maxPositionErrorM, (s) => horizontalM(s.positionM, targetNed(origin!, s.target)), holding);
  const startDownM = samples[0]?.positionM.z ?? 0;
  within('settled altitude error', criteria.maxAltitudeErrorM, (s) => Math.abs(startDownM - s.positionM.z - s.target.altitudeM), holding);
  within('settled estimate error', criteria.maxEstimateErrorRad, (s) => tiltErrorRad(s.attitude, tiltRad(s.output.attitude)));
  within('settled climb rate', criteria.maxClimbMS, (s) => -s.velocityMS.z);
  if (criteria.maxAltitudeOvershootM !== undefined) {
    const overshootM = altitudeOvershootM(samples);
    within('altitude overshoot', criteria.maxAltitudeOvershootM, (_, i) => overshootM[i]!);
  }
  if (criteria.maxTouchdownSpeedMS !== undefined) {
    const limit = criteria.maxTouchdownSpeedMS;
    const hard = samples.findIndex((s, i) => i > 0 && s.contact && !samples[i - 1]!.contact && !(samples[i - 1]!.velocityMS.z < limit));
    if (hard > 0) failures.push(`touchdown speed violated at t=${samples[hard]!.tS.toFixed(3)} s: ${samples[hard - 1]!.velocityMS.z.toFixed(2)} m/s`);
  }

  if (criteria.mission) {
    const { mission = [], flight, events = [] } = context;
    if (mission.length === 0 || !flight) {
      failures.push('no mission to judge');
    } else {
      const loads = missionLoads(mission, events);
      const legs = missionLegs(samples, loads, flight.navigation.acceptanceRadiusM);
      checks.push([
        'mission order',
        (s, i) => {
          const loaded = loads.get(i);
          return [0, 1].includes(s.output.missionIndex - (loaded ? loaded.current : samples[i - 1]!.output.missionIndex));
        },
      ]);
      within('mission leg time', criteria.mission.maxLegS, (_, i) => legs.elapsedS[i]!, () => true);
      within('mission overshoot', criteria.mission.maxOvershootM, (_, i) => legs.overshootM[i]!, () => true);
      if (!legs.completed) failures.push('mission not completed');
    }
  }

  failures.unshift(
    ...checks.flatMap(([name, ok]) => {
      const bad = samples.findIndex((s, i) => !ok(s, i));
      return bad >= 0 ? [`${name} violated at t=${samples[bad]!.tS.toFixed(3)} s`] : [];
    }),
  );
  if (!samples.some(settled)) failures.push(`no samples at or after t=${criteria.settledFromS} s`);

  return { passed: failures.length === 0, failures };
}

const horizontalM = (a: Vec3, b: Vec3) => Math.hypot(a.x - b.x, a.y - b.y);
const targetNed = (origin: Geodetic, { latitudeRad, longitudeRad }: QuadTarget) => nedFromGeodetic(origin, { latitudeRad, longitudeRad, altitudeM: origin.altitudeM });
// Where the core flies a waypoint: NED from the home in the sample.
const fromHome = (s: QuadSample, { latitudeRad, longitudeRad, altitudeM }: QuadWaypoint): Vec3 => {
  const home = { latitudeRad: s.output.homeLatitudeRad, longitudeRad: s.output.homeLongitudeRad, altitudeM: 0 };
  return { ...nedFromGeodetic(home, { latitudeRad, longitudeRad, altitudeM: 0 }), z: -altitudeM };
};

// Per sample: 0 outside a hold that follows a climb or descent in ALTITUDE.
function altitudeOvershootM(samples: readonly QuadSample[]): number[] {
  const overshootM = samples.map(() => 0);
  const inAltitude = (s: QuadSample | undefined) => s !== undefined && s.target.mode === FLIGHT_MODE_ALTITUDE;
  const holds = (s: QuadSample | undefined) => inAltitude(s) && s!.target.climbRateMS === 0;
  for (let start = 1; start < samples.length; start++) {
    const before = samples[start - 1]!;
    if (!holds(samples[start]) || !inAltitude(before) || holds(before)) continue;
    let end = start;
    while (holds(samples[end + 1])) end++;
    const direction = Math.sign(before.target.climbRateMS);
    for (let i = start; i <= end; i++) overshootM[i] = direction * (samples[end]!.positionM.z - samples[i]!.positionM.z);
    start = end;
  }
  return overshootM;
}

interface MissionLoad {
  waypoints: readonly QuadWaypoint[];
  current: number;
}

// By tick, the mission the core flies from it: of several loaded in one tick, the last.
function missionLoads(mission: readonly QuadWaypoint[], events: readonly QuadEventAt[]): Map<number, MissionLoad> {
  const loads = new Map([[0, { waypoints: mission, current: 0 }]]);
  for (const { tick, event } of events) if (event.kind === 'mission') loads.set(tick, event);
  return loads;
}

// Per sample: the time into the leg being flown, up to the sample that reaches its waypoint and 0
// after the last, and how far along the last leg completed the estimate is past both its waypoint and
// the nearest point of the leg being flown.
function missionLegs(samples: readonly QuadSample[], loads: ReadonlyMap<number, MissionLoad>, radiusM: number) {
  const elapsedS = samples.map(() => 0);
  const overshootM = samples.map(() => Number.NEGATIVE_INFINITY);
  const release = samples.findIndex((s) => !s.held);
  if (release < 0) return { elapsedS, overshootM, completed: false };
  let load = loads.get(0)!;
  let leg = 0;
  let legStartS = 0;
  // The leg being flown, its end the waypoint; both its start once there is none left.
  let from = ZERO;
  let to = ZERO;
  let past: { waypoint: Vec3; along: Vec3 } | null = null;
  // What the estimate was already past the waypoint where a mission loaded starts the leg: the quad's
  // own overshoot, not the new leg's way on.
  let ownM = 0;
  const pastWaypointM = (p: Vec3): number => {
    if (!past) return Number.NEGATIVE_INFINITY;
    const { waypoint, along } = past;
    const alongM = ({ x, y }: Vec3) => (x - waypoint.x) * along.x + (y - waypoint.y) * along.y;
    return alongM(p) - Math.max(0, alongM(nearestOnLeg(p, from, to)) - ownM);
  };
  let completed = false;
  for (let i = 0; i < samples.length; i++) {
    load = loads.get(i) ?? load;
    if (i < release) continue;
    const s = samples[i]!;
    const mission = load.waypoints;
    if (i === release || loads.has(i)) {
      leg = load.current;
      legStartS = s.tS;
      ownM = Math.max(0, pastWaypointM(s.output.positionM));
      from = s.output.positionM;
      to = from;
      completed = false;
    }
    if (!completed && mission.length > 0) {
      elapsedS[i] = s.tS - legStartS;
      const waypoint = fromHome(s, mission[leg]!);
      to = waypoint;
      if (leg < mission.length - 1 ? s.output.missionIndex > leg : distance(s.output.positionM, waypoint) < radiusM) {
        const lengthM = horizontalM(waypoint, from);
        past = lengthM < radiusM ? null : { waypoint, along: { x: (waypoint.x - from.x) / lengthM, y: (waypoint.y - from.y) / lengthM, z: 0 } };
        ownM = 0;
        from = waypoint;
        legStartS = s.tS;
        if (leg === mission.length - 1) completed = true;
        else {
          leg = Math.min(s.output.missionIndex, mission.length - 1);
          to = fromHome(s, mission[leg]!);
        }
      }
    }
    overshootM[i] = pastWaypointM(s.output.positionM);
  }
  return { elapsedS, overshootM, completed };
}

// Horizontally, on the straight line between a leg's ends.
function nearestOnLeg(p: Vec3, from: Vec3, to: Vec3): Vec3 {
  const [x, y] = [to.x - from.x, to.y - from.y];
  const lengthSq = x * x + y * y;
  const share = lengthSq > 0 ? Math.min(Math.max(((p.x - from.x) * x + (p.y - from.y) * y) / lengthSq, 0), 1) : 0;
  return { x: from.x + share * x, y: from.y + share * y, z: 0 };
}

const distance = (a: Vec3, b: Vec3) => Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z);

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
    case 'gps':
      return Object.freeze({ kind: 'gps', params: frozenGpsParams(event.params) });
    case 'baro':
      return Object.freeze({ kind: 'baro', params: frozenBaroParams(event.params) });
    case 'mag':
      return Object.freeze({ kind: 'mag', params: frozenMagParams(event.params) });
    case 'setpoint':
      return Object.freeze({ kind: 'setpoint', target: frozenTarget(event.target) });
    case 'kick':
      return Object.freeze({ kind: 'kick', deltaBodyRateRadS: Object.freeze({ ...event.deltaBodyRateRadS }) });
    case 'wind':
      return Object.freeze({ kind: 'wind', params: frozenWindParams(event.params) });
    case 'motors':
      return Object.freeze({ kind: 'motors', thrustScale: Object.freeze({ ...event.thrustScale }) });
    case 'mission':
      return Object.freeze({ kind: 'mission', waypoints: frozenWaypoints(event.waypoints), current: event.current });
  }
}

export function coreTarget(target: QuadTarget): ControlTarget {
  const { rollRad, pitchRad, yawRateRadS, throttle, mode, climbRateMS, altitudeM, headingRad } = target;
  const [latitudeBam, longitudeBam] = [toBinaryAngle(target.latitudeRad), toBinaryAngle(target.longitudeRad)];
  return { rollRad, pitchRad, yawRateRadS, throttle, mode, climbRateMS, latitudeBam, longitudeBam, altitudeM, headingRad };
}

export function coreWaypoint({ latitudeRad, longitudeRad, altitudeM }: QuadWaypoint): Waypoint {
  return { latitudeBam: toBinaryAngle(latitudeRad), longitudeBam: toBinaryAngle(longitudeRad), altitudeM };
}

function quadOutput(output: FlightOutput): QuadOutput {
  const { homeLatitudeBam, homeLongitudeBam, ...rest } = output;
  return { ...rest, homeLatitudeRad: fromBinaryAngle(homeLatitudeBam), homeLongitudeRad: fromBinaryAngle(homeLongitudeBam) };
}

function frozenTarget(target: QuadTarget): QuadTarget {
  const { rollRad, pitchRad, yawRateRadS, throttle, mode, climbRateMS, latitudeRad, longitudeRad, altitudeM, headingRad } = target;
  return Object.freeze({ rollRad, pitchRad, yawRateRadS, throttle, mode, climbRateMS, latitudeRad, longitudeRad, altitudeM, headingRad });
}

function frozenParams(flight: FlightParams): FlightParams {
  const { attitude, navigation } = flight;
  return Object.freeze({
    angleKp: flight.angleKp,
    tiltRateLimitRadS: flight.tiltRateLimitRadS,
    rollRate: Object.freeze({ ...flight.rollRate }),
    pitchRate: Object.freeze({ ...flight.pitchRate }),
    yawRate: Object.freeze({ ...flight.yawRate }),
    dCutoffHz: flight.dCutoffHz,
    attitude: Object.freeze({ ...attitude, magOffsetUt: Object.freeze({ ...attitude.magOffsetUt }) }),
    position: Object.freeze({ ...flight.position }),
    navigation: Object.freeze({ ...navigation, velocity: Object.freeze({ ...navigation.velocity }), climb: Object.freeze({ ...navigation.climb }) }),
  });
}

function frozenGpsParams({ positionSigmaM, driftSigmaM, driftTimeS, velocitySigmaMS, outage }: GpsParams): GpsParams {
  return Object.freeze({ positionSigmaM, driftSigmaM, driftTimeS, velocitySigmaMS, outage });
}

function frozenBaroParams({ sigmaPa, offsetPa, outage }: BaroParams): BaroParams {
  return Object.freeze({ sigmaPa, offsetPa, outage });
}

function frozenMagParams({ sigmaUt, offsetUt, outage }: MagParams): MagParams {
  return Object.freeze({ sigmaUt, offsetUt: Object.freeze({ ...offsetUt }), outage });
}

function frozenWaypoints(waypoints: readonly QuadWaypoint[]): QuadWaypoint[] {
  return Object.freeze(waypoints.map(({ latitudeRad, longitudeRad, altitudeM }) => Object.freeze({ latitudeRad, longitudeRad, altitudeM }))) as QuadWaypoint[];
}

function frozenVehicle(vehicle: QuadParams): QuadParams {
  return Object.freeze({ ...vehicle, inertiaKgM2: Object.freeze({ ...vehicle.inertiaKgM2 }), motorThrustScale: Object.freeze({ ...vehicle.motorThrustScale }) });
}

// Against the sensors the sim has, which later edits to its scenario do not change.
function checkEvent(event: QuadEvent, what: string, sensors: NavigationSensors) {
  switch (event.kind) {
    case 'params':
      return checkParams(event.flight, `${what}.flight`);
    case 'imu':
      return checkImuParams(event.params, `${what}.params`);
    case 'gps':
      if (!sensors.gps) throw new Error(`${what}.kind is "gps", but the scenario has no GPS`);
      return checkGpsParams(event.params, `${what}.params`);
    case 'baro':
      if (!sensors.baro) throw new Error(`${what}.kind is "baro", but the scenario has no barometer`);
      return checkBaroParams(event.params, `${what}.params`);
    case 'mag':
      if (!sensors.mag) throw new Error(`${what}.kind is "mag", but the scenario has no magnetometer`);
      return checkMagParams(event.params, `${what}.params`);
    case 'setpoint':
      return checkTarget(event.target, `${what}.target`);
    case 'kick':
      return checkVec(event.deltaBodyRateRadS, `${what}.deltaBodyRateRadS`);
    case 'wind':
      return checkWindParams(event.params, `${what}.params`);
    case 'motors':
      return checkThrustScale(event.thrustScale, `${what}.thrustScale`);
    case 'mission': {
      checkMission(event.waypoints, `${what}.waypoints`);
      // The core clamps it into the list, but a scenario asking for a waypoint it has not is a
      // mistake.
      const last = Math.max(event.waypoints.length - 1, 0);
      if (!(Number.isInteger(event.current) && event.current >= 0 && event.current <= last)) {
        throw new Error(`${what}.current must be a whole number in [0, ${last}], got ${event.current}`);
      }
      return;
    }
    default:
      throw new Error(`${what}: unknown kind ${String((event as { kind: unknown }).kind)}`);
  }
}

function checkVec(v: Vec3, what: string) {
  for (const axis of ['x', 'y', 'z'] as const) checkFinite(v[axis], `${what}.${axis}`);
}

function checkFinite(value: number, what: string) {
  if (!Number.isFinite(value)) throw new Error(`${what} must be finite, got ${value}`);
}

// A binary angle holds any longitude, but a latitude only up to the poles.
function checkLatitude(value: number, what: string) {
  if (!(Math.abs(value) <= Math.PI / 2)) throw new Error(`${what} must be within ±π/2, got ${value}`);
}

// What the core checks of a load, so that it never refuses one.
function checkMission(waypoints: readonly QuadWaypoint[], what: string) {
  if (waypoints.length > FLIGHT_MISSION_CAPACITY) throw new Error(`${what} must hold at most ${FLIGHT_MISSION_CAPACITY} waypoints, got ${waypoints.length}`);
  for (const [i, { latitudeRad, longitudeRad, altitudeM }] of waypoints.entries()) {
    checkLatitude(latitudeRad, `${what}[${i}].latitudeRad`);
    checkFinite(longitudeRad, `${what}[${i}].longitudeRad`);
    checkFinite32(altitudeM, `${what}[${i}].altitudeM`);
  }
}

// The physics normalises the attitude it steps, but the held IMU rotates gravity by it as it is.
function checkInitial(initial: QuadInitial, what: string) {
  checkVec(initial.positionM, `${what}.positionM`);
  const { w, x, y, z } = initial.attitude;
  const norm = Math.hypot(w, x, y, z);
  if (!(Math.abs(norm - 1) <= 1e-9)) throw new Error(`${what}.attitude must be a unit quaternion, got a norm of ${norm}`);
}

// A target that is not finite, or a mode the core does not know, makes the core fail safe: a
// scenario asking for either is a mistake. The core reads only the mode's fields, but a file holds
// them all.
function checkTarget(target: QuadTarget, what: string) {
  parseMode(target.mode, `${what}.mode`);
  for (const key of ['rollRad', 'pitchRad', 'yawRateRadS', 'throttle', 'climbRateMS', 'altitudeM', 'headingRad'] as const) {
    checkFinite32(target[key], `${what}.${key}`);
  }
  checkLatitude(target.latitudeRad, `${what}.latitudeRad`);
  checkFinite(target.longitudeRad, `${what}.longitudeRad`);
}

function checkVehicle(vehicle: QuadParams, what: string) {
  const positive = [
    ['massKg', vehicle.massKg],
    ['inertiaKgM2.x', vehicle.inertiaKgM2.x],
    ['inertiaKgM2.y', vehicle.inertiaKgM2.y],
    ['inertiaKgM2.z', vehicle.inertiaKgM2.z],
    ['motorTimeConstantS', vehicle.motorTimeConstantS],
    // At 0 the feet would sit on the hubs and double their springs.
    ['gearHeightM', vehicle.gearHeightM],
  ] as const;
  for (const [key, value] of positive) {
    if (!(value > 0 && Number.isFinite(value))) throw new Error(`${what}.${key} must be > 0 and finite, got ${value}`);
  }
  const atLeastZero = [
    ...(['armM', 'maxThrustN', 'yawTorquePerThrustM', 'dragKgS', 'gearStiffnessNM', 'gearDampingNSM', 'propRadiusM'] as const).map(
      (key) => [key, vehicle[key]] as const,
    ),
  ];
  for (const [key, value] of atLeastZero) {
    if (!(value >= 0 && Number.isFinite(value))) throw new Error(`${what}.${key} must be >= 0 and finite, got ${value}`);
  }
  checkThrustScale(vehicle.motorThrustScale, `${what}.motorThrustScale`);
}

function checkThrustScale(scale: QuadMotors, what: string) {
  for (const motor of MOTORS) {
    if (!(scale[motor] >= 0 && Number.isFinite(scale[motor]))) throw new Error(`${what}.${motor} must be >= 0 and finite, got ${scale[motor]}`);
  }
}

// After checkVehicle and checkInitial: the frame must start clear of the ground, at most touching it.
function checkGround(ground: QuadGround, scenario: QuadScenario, what: string) {
  checkFinite(ground.zM, `${what}.zM`);
  if (!(ground.friction >= 0 && Number.isFinite(ground.friction))) throw new Error(`${what}.friction must be >= 0 and finite, got ${ground.friction}`);
  if (typeof ground.groundEffect !== 'boolean') throw new Error(`${what}.groundEffect must be true or false, got ${String(ground.groundEffect)}`);
  const maxStepS = maxContactStepS(scenario.vehicle);
  if (!(scenario.physicsDtS <= maxStepS)) {
    throw new Error(
      `scenario.physicsDtS must be at most ${maxStepS.toPrecision(3)} s over the ground, where this vehicle's contact settles, got ${scenario.physicsDtS}`,
    );
  }
  const { positionM, attitude } = scenario.initial;
  const depthM = Math.max(...contactPointsM(scenario.vehicle).map((r) => positionM.z + rotate(attitude, r).z - ground.zM));
  if (depthM > 0) throw new Error(`scenario.initial puts the frame ${depthM} m below ${what}`);
}

function frozenWindParams(params: WindParams): WindParams {
  return Object.freeze({ ...params, meanMS: Object.freeze({ ...params.meanMS }) });
}

const PID_KEYS = ['kp', 'ki', 'kd', 'iLimit', 'outLimit'] as const satisfies readonly (keyof PidParams)[];
const POSITION_KEYS = [
  'horizontalTauS',
  'verticalTauS',
  'gpsTimeoutS',
  'baroTimeoutS',
  'accelerationCutoffHz',
] as const satisfies readonly (keyof PositionParams)[];
const NAVIGATION_BOUNDS = [
  'positionKp',
  'altitudeKp',
  'hoverThrottle',
  'minCollective',
  'maxSpeedMS',
  'maxClimbMS',
  'maxDescentMS',
  'maxDescentAccelerationMS2',
  'maxTiltRad',
  'headingKp',
  'maxYawRateRadS',
  'acceptanceRadiusM',
] as const satisfies readonly (keyof NavigationParams)[];

// Stricter than the core on the angle loop and the filter, which read a negative limit or cutoff as
// 0, and on the navigation's gains, times and limits, where a negative one means nothing.
function checkParams(flight: FlightParams, what: string) {
  for (const key of ['angleKp', 'tiltRateLimitRadS', 'dCutoffHz'] as const) checkAtLeastZero(flight[key], `${what}.${key}`);
  for (const loop of ['rollRate', 'pitchRate', 'yawRate'] as const) checkPid(flight[loop], `${what}.${loop}`);
  const { attitude, position, navigation } = flight;
  checkEstimatorParams(attitude, `${what}.attitude`);
  for (const key of ['magKp', 'magMinHorizontalUt', 'magTimeoutS'] as const) checkAtLeastZero(attitude[key], `${what}.attitude.${key}`);
  // At or below 0, the compensated gain turns the compensation off.
  for (const key of ['declinationRad', 'compensatedKp'] as const) checkFinite32(attitude[key], `${what}.attitude.${key}`);
  for (const axis of ['x', 'y', 'z'] as const) checkFinite32(attitude.magOffsetUt[axis], `${what}.attitude.magOffsetUt.${axis}`);
  for (const key of POSITION_KEYS) checkAtLeastZero(position[key], `${what}.position.${key}`);
  for (const key of NAVIGATION_BOUNDS) checkAtLeastZero(navigation[key], `${what}.navigation.${key}`);
  checkPid(navigation.velocity, `${what}.navigation.velocity`);
  checkPid(navigation.climb, `${what}.navigation.climb`);
}

function checkPid(pid: PidParams, what: string) {
  for (const key of PID_KEYS) checkFinite32(pid[key], `${what}.${key}`);
}
