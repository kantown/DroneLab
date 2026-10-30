import { FLIGHT_MODE_ALTITUDE, FLIGHT_MODE_MISSION, FLIGHT_MODE_POSITION, type FlightParams } from '@dronelab/flight-wasm';
import { defaultQuadParams, geodeticFromNed, hoverCommand, stillAir, type Geodetic, type QuadGround } from '@dronelab/physics';
import { dipoleField, hmc5883lMagParams, idealImuParams, mpu6050ImuParams, ms5611BaroParams, neoM8GpsParams } from '@dronelab/sim-sensors';

import { angleFlightParams, angleTarget, type AngleFlightParams, type QuadEvent, type QuadEventAt, type QuadScenario, type QuadTarget, type QuadWaypoint } from './quad';

const DEG = Math.PI / 180;

// For defaultQuadParams.
const m3Flight: AngleFlightParams = Object.freeze({
  // A quarter of the rate loops' crossover, so the cascade does not fight itself.
  angleKp: 6,
  tiltRateLimitRadS: 4,
  // A unit of roll command moves each motor by maxThrustN, a torque of 4 * 5 N * 0.2 m / sqrt(2) =
  // 2.83 N m, or 471 rad/s^2 on 0.006 kg m^2. kp = 0.06 crosses over at about 23 rad/s, below the
  // motors' 33 rad/s lag pole, with a phase margin of about 50 deg. The integrator winds up while
  // held, so its limit is small.
  rollRate: Object.freeze({ kp: 0.06, ki: 0.4, kd: 0.0006, iLimit: 0.05, outLimit: 0.3 }),
  pitchRate: Object.freeze({ kp: 0.06, ki: 0.4, kd: 0.0006, iLimit: 0.05, outLimit: 0.3 }),
  // A unit of yaw command gives 4 * 5 N * 0.016 m = 0.32 N m, or 29 rad/s^2 on 0.011 kg m^2: kp =
  // 0.3 crosses over at about 8.5 rad/s. Nothing in the physics resists a yaw rate, so P alone tracks
  // it; the integrator, there for the mismatches of a real frame, only overshoots after the wind-up
  // while held, so its limit is small.
  yawRate: Object.freeze({ kp: 0.3, ki: 0.3, kd: 0, iLimit: 0.02, outLimit: 0.2 }),
  dCutoffHz: 40,
  // In free flight the tilt error follows tau_d s^3 + s^2 + kp s + ki with tau_d = m / c = 3 s (M3
  // Decisions): poles at -0.15 +- 0.087j (zeta 0.87) and -0.033 1/s. Held still for the 0.5 s window,
  // an MPU6050 spreads accelerometer readings by up to 0.46 m/s^2 and the gyro by 0.01 rad/s (100
  // seeds). The timeout ends between two windows, so float rounding in the elapsed time cannot move
  // the alignment by a whole window.
  attitude: Object.freeze({
    kp: 0.12,
    ki: 0.003,
    biasLimitRadS: 10 * DEG,
    alignSamples: 250,
    alignAccelSpreadMS2: 0.6,
    alignGyroSpreadRadS: 0.05,
    alignTimeoutS: 0.9,
  }),
});

const deepFrozen = <T extends object>(value: T): T => {
  for (const part of Object.values(value)) if (typeof part === 'object') deepFrozen(part as object);
  return Object.freeze(value);
};

// In angle mode on the IMU alone, as M3 flew.
export const quadFlight: FlightParams = deepFrozen(angleFlightParams(m3Flight));

export const quadHover: QuadScenario = Object.freeze({
  name: 'hover',
  durationS: 10,
  physicsDtS: 0.0005,
  controlDtS: 0.002,
  initial: Object.freeze({ positionM: Object.freeze({ x: 0, y: 0, z: 0 }), attitude: Object.freeze({ w: 1, x: 0, y: 0, z: 0 }) }),
  // Almost seven motor time constants, so the thrust has caught up with its command by the release.
  releaseS: 0.2,
  target: Object.freeze(angleTarget({ rollRad: 0, pitchRad: 0, yawRateRadS: 0, throttle: hoverCommand(defaultQuadParams) })),
  vehicle: defaultQuadParams,
  flight: quadFlight,
  imu: Object.freeze({ seed: 0, params: idealImuParams }),
  criteria: Object.freeze({ settledFromS: 2, maxTiltErrorRad: 0.5 * DEG, maxYawRateErrorRadS: 0.5 * DEG }),
});

export const quadRollRecovery: QuadScenario = Object.freeze({
  ...quadHover,
  name: 'roll recovery',
  initial: Object.freeze({
    ...quadHover.initial,
    attitude: Object.freeze({ w: Math.cos(10 * DEG), x: Math.sin(10 * DEG), y: 0, z: 0 }),
  }),
});

// Roll recovery with an MPU6050 and spec §7's loop jitter: each tick 1.8 to 3.5 ms after the last, on
// a 0.1 ms physics step, the core given that time as its dt. For the suite only: the page and the
// log take a tick's time as tick * controlDtS. Measured over IMU seeds 0 to 9 by jitter seeds 0 to 9:
// 3752 to 3797 ticks in 10 s, released at 0.84 to 0.88 s rather than 0.70 s as the 250-sample
// alignment takes longer; from 2 s within 0.33 deg of level and 0.04 deg/s of the yaw rate, against
// 0.28 deg and 0.03 deg/s on the 2 ms clock, the estimate within 0.43 deg against 0.32.
export const quadJitteryRollRecovery: QuadScenario = Object.freeze({
  ...quadRollRecovery,
  name: 'jittery roll recovery',
  physicsDtS: 0.0001,
  imu: Object.freeze({ seed: 0, params: mpu6050ImuParams }),
  controlJitter: Object.freeze({ seed: 0, minS: 0.0018, maxS: 0.0035 }),
});

// Pole Mokotowskie, a park in Warsaw.
const squareOrigin: Geodetic = Object.freeze({ latitudeRad: 52.2132 * DEG, longitudeRad: 20.9936 * DEG, altitudeM: 105 });

const corner = (northM: number, eastM: number): QuadWaypoint => {
  const { latitudeRad, longitudeRad } = geodeticFromNed(squareOrigin, { x: northM, y: eastM, z: 0 });
  return Object.freeze({ latitudeRad, longitudeRad, altitudeM: 5 });
};

// Measured on the scenarios below over sensor seeds 0 to 9; the M4 Decisions' starting values where
// nothing better was measured.
const navigationFlight: FlightParams = deepFrozen({
  ...m3Flight,
  attitude: {
    ...m3Flight.attitude,
    // Between 0.25 and 1 nothing measured changes by 0.01 m or 0.01 deg.
    magKp: 0.5,
    magMinHorizontalUt: 5,
    declinationRad: dipoleField(squareOrigin.latitudeRad, squareOrigin.longitudeRad).declinationRad,
    magOffsetUt: { x: 0, y: 0, z: 0 },
    magTimeoutS: 0.1,
    // The GPS acceleration, differenced from fixes 0.1 s apart, is noisy. At the starting value of 2
    // its noise tilted the estimate by up to 1.55 deg in the hold and 2.99 deg on the fast leg, and
    // the long GPS outage began 3.91 deg off. At M3's 0.12: 0.14, 0.38 and 0.35 deg; 0.06 gains at
    // most 0.12 deg more for an error that decays half as fast. M3's gain already meets M3's bound
    // with the shared ki.
    compensatedKp: 0.12,
  },
  position: {
    // Each fix's 0.5 m of white noise reaches the velocity estimate through 3 / tau^2. At 2.5 s the
    // hold tilts by up to 6.75 deg, at 5 s 2.87 deg and at 7.5 s 2.03 deg, while an accelerometer or
    // tilt error leaves an error growing as tau^2, which the sim, without vibration, does not show.
    // The 2 s GPS outage drifts 1.08, 0.91 and 0.76 m. A compass error tolerated grows with tau: the
    // uncalibrated compass circles from an 11 uT hard iron at 2.5 s, from 12 uT at 5 s.
    horizontalTauS: 5,
    // 3 s and 7.5 s each move the altitude held by 0.01 m.
    verticalTauS: 5,
    gpsTimeoutS: 0.5,
    baroTimeoutS: 0.2,
    // The fast leg's estimate stays within 0.55 deg at 1 Hz, 0.38 deg at 2 Hz and 0.33 deg at 4 Hz,
    // the last near the 5 Hz Nyquist rate of the fixes.
    accelerationCutoffHz: 2,
  },
  navigation: {
    // 0.5 flies the square in 26 s rather than 36 s, at a third of the velocity loop's bandwidth
    // rather than a quarter; 0.3 takes 47 s.
    positionKp: 0.4,
    // ki = kp * c / m puts the PI's zero on the drag pole, so a setpoint step sees no slow pole: the
    // square's legs after the first take 8.5 to 9.3 s, against 11.0 to 11.9 s at ki = 1. Entering
    // the mode primes away the P term, so the first leg follows the integral: 14.0 s, 15.5 s at
    // ki = 0.25.
    velocity: { kp: 1.5, ki: 0.5, kd: 0, iLimit: 3, outLimit: 5 },
    // At 1 the 5 m step climbs at 1.98 m/s against the 2 m/s limit; at 0.5 it reaches only 1.48 m/s
    // and settles 3 s later.
    altitudeKp: 0.75,
    // ki = kp * c / m as for the velocity: the step settles within 0.1 m by 10.7 s, 12.3 s at
    // ki = 2.5, which would take off to 4.8 m by 6.5 s rather than 9.8 s.
    climb: { kp: 3, ki: 1, kd: 0, iLimit: 5, outLimit: 6 },
    hoverThrottle: hoverCommand(defaultQuadParams),
    minCollective: 0.1,
    maxSpeedMS: 5,
    maxClimbMS: 2,
    maxDescentMS: 1,
    maxDescentAccelerationMS2: 5,
    maxTiltRad: 35 * DEG,
    // 1 and 3 change nothing measured, the square's turns being held to maxYawRateRadS.
    headingKp: 2,
    maxYawRateRadS: 1,
    acceptanceRadiusM: 1,
  },
});

const at = (tS: number, event: QuadEvent): QuadEventAt => deepFrozen({ tick: Math.round(tS / quadHover.controlDtS), event });

// From the release at the origin, with an MPU6050 and the three navigation sensors.
const navigation = (scenario: Pick<QuadScenario, 'name' | 'durationS' | 'target' | 'criteria'> & Partial<QuadScenario>): QuadScenario =>
  Object.freeze({
    ...quadHover,
    flight: navigationFlight,
    imu: Object.freeze({ seed: 0, params: mpu6050ImuParams }),
    origin: squareOrigin,
    gps: Object.freeze({ seed: 1, params: neoM8GpsParams }),
    baro: Object.freeze({ seed: 2, params: ms5611BaroParams }),
    mag: Object.freeze({ seed: 3, params: hmc5883lMagParams }),
    ...scenario,
  });

const holdTarget: QuadTarget = Object.freeze({ ...quadHover.target, mode: FLIGHT_MODE_POSITION, ...corner(0, 0), headingRad: 0 });

// Released at the origin, it climbs to 5 m and holds there, reaching 4.8 m by 9.8 s, and is judged
// from 15 s. It flies where the GPS says, so it is off by the GPS's error: a drift of 2.06 m on each
// axis, so within 3.5 of its sigmas but for 0.2 % of the time. Worst measured from 15 s: 5.40 m off,
// 0.07 m in altitude, a tilt of 2.87 deg and a yaw rate of 0.13 deg/s.
export const quadPositionHold: QuadScenario = navigation({
  name: 'position hold',
  durationS: 45,
  target: holdTarget,
  criteria: Object.freeze({
    settledFromS: 15,
    maxTiltErrorRad: 4 * DEG,
    maxYawRateErrorRadS: 0.5 * DEG,
    maxPositionErrorM: 3.5 * neoM8GpsParams.driftSigmaM,
    maxAltitudeErrorM: 0.15,
  }),
});

// In ALTITUDE, level: it holds where it is released, climbs at the 2 m/s limit from 5 s to 7.5 s,
// and holds the 5 m higher target it leaves. Worst measured: 1.81 m/s, an overshoot of 0.06 m,
// within 0.1 m of where it ends by 10.7 s, a tilt of 0.10 deg and a yaw rate of 0.03 deg/s.
export const quadAltitudeStep: QuadScenario = navigation({
  name: 'altitude step',
  durationS: 20,
  target: Object.freeze({ ...quadHover.target, mode: FLIGHT_MODE_ALTITUDE }),
  criteria: Object.freeze({
    settledFromS: 2,
    maxTiltErrorRad: 0.5 * DEG,
    maxYawRateErrorRadS: 0.5 * DEG,
    maxClimbMS: navigationFlight.navigation.maxClimbMS,
    maxAltitudeOvershootM: 0.15,
  }),
});

export const quadAltitudeStepSchedule: readonly QuadEventAt[] = Object.freeze([
  at(5, { kind: 'setpoint', target: { ...quadAltitudeStep.target, climbRateMS: navigationFlight.navigation.maxClimbMS } }),
  at(7.5, { kind: 'setpoint', target: quadAltitudeStep.target }),
]);

// Four waypoints 20 m apart, 5 m above home, flown in MISSION from the release. In MISSION the
// navigation sets the tilt and the yaw rate, so the checks bound them against level and 0. Worst
// measured: the legs 14.0 s (the climb in it), 8.5, 8.5 and 9.3 s, all four by 37.2 s, 1.78 m past
// a waypoint, a tilt of 27.5 deg and a yaw rate of 60.8 deg/s.
export const quadSquareMission: QuadScenario = navigation({
  name: 'square mission',
  durationS: 45,
  criteria: Object.freeze({
    settledFromS: 2,
    maxTiltErrorRad: navigationFlight.navigation.maxTiltRad,
    maxYawRateErrorRadS: 75 * DEG,
    mission: Object.freeze({ maxLegS: 18, maxOvershootM: 2.5 }),
  }),
  target: Object.freeze({ ...quadHover.target, mode: FLIGHT_MODE_MISSION }),
  mission: Object.freeze([corner(20, 0), corner(20, 20), corner(0, 20), corner(0, 0)]) as QuadWaypoint[],
});

const gpsOutage = (outage: boolean): QuadEvent => ({ kind: 'gps', params: { ...neoM8GpsParams, outage } });
const magOutage = (outage: boolean): QuadEvent => ({ kind: 'mag', params: { ...hmc5883lMagParams, outage } });

// The position hold without fixes from 20 s to 22 s. NO_POSITION is set from 20.4 s, the GPS
// timeout after the last fix, and the quad holds level, its altitude and heading held, until the
// first fix at 22 s resets the estimate. Worst measured: a drift of 0.91 m, then from 27 s the estimate
// within 1.38 m of the target, as the hold has it within 1.42 m; the hold's checks all pass.
export const quadGpsOutage: QuadScenario = navigation({
  name: 'GPS outage',
  durationS: 45,
  target: holdTarget,
  criteria: quadPositionHold.criteria,
});

export const quadGpsOutageSchedule: readonly QuadEventAt[] = Object.freeze([at(20, gpsOutage(true)), at(22, gpsOutage(false))]);

// The position hold without a field from 20 s to 30 s. NO_HEADING is set from 20.09 s, the
// magnetometer timeout after the last field: it levels within 0.5 s and then holds level with a yaw
// rate of 0. The first field snaps the heading, which turns the quad at up to 1.86 deg/s. Worst
// measured: within 0.31 deg of level at up to 0.09 deg/s, a drift of 1.27 m, then from 35 s the
// estimate within 1.50 m of the target.
export const quadCompassOutage: QuadScenario = navigation({
  name: 'compass outage',
  durationS: 45,
  target: holdTarget,
  criteria: Object.freeze({ ...quadPositionHold.criteria, maxYawRateErrorRadS: 3 * DEG }),
});

export const quadCompassOutageSchedule: readonly QuadEventAt[] = Object.freeze([at(20, magOutage(true)), at(30, magOutage(false))]);

// The position hold without fixes from 20 s to 80 s: the estimator falls back to M3's kp, and the
// quad holds level, drifting. Worst measured: the tilt estimate within 0.35 deg throughout, a drift
// of 1.73 m by 80 s, then a tilt of 4.18 deg flying back to where the first fix puts it.
export const quadLongGpsOutage: QuadScenario = navigation({
  name: 'long GPS outage',
  durationS: 100,
  target: holdTarget,
  criteria: Object.freeze({ ...quadPositionHold.criteria, maxTiltErrorRad: 6 * DEG, maxEstimateErrorRad: 0.75 * DEG }),
});

export const quadLongGpsOutageSchedule: readonly QuadEventAt[] = Object.freeze([at(20, gpsOutage(true)), at(80, gpsOutage(false))]);

// The position hold with a 13 uT hard iron across the frame that the params do not know: 69 % of
// the 18.9 uT horizontal field at the origin, so the heading is 39 deg off when level. The hold
// spirals out until the quad circles at the tilt limit, the toilet bowl of a bad compass. It does not
// pass; worst measured from 150 s, the estimate 16.4 to 43.2 m from the target at up to 14.3 m/s,
// 1.5 to 1.6 turns every 30 s.
export const quadUncalibratedCompass: QuadScenario = navigation({
  name: 'uncalibrated compass',
  durationS: 180,
  target: holdTarget,
  mag: Object.freeze({ seed: 3, params: Object.freeze({ ...hmc5883lMagParams, offsetUt: Object.freeze({ x: 0, y: 13, z: 0 }) }) }),
  criteria: quadPositionHold.criteria,
});

// 150 m north at up to 10 m/s, the tilt at up to 25.9 deg. With the acceleration compensated, the
// tilt estimate stays within 0.38 deg; on M3's correction alone the thrust axis pulls it 6.60 to
// 7.08 deg off.
export const quadFastLeg: QuadScenario = navigation({
  name: 'fast leg',
  durationS: 40,
  target: Object.freeze({ ...holdTarget, ...corner(150, 0) }),
  flight: deepFrozen({ ...navigationFlight, navigation: { ...navigationFlight.navigation, maxSpeedMS: 10 } }),
  criteria: Object.freeze({
    settledFromS: 2,
    maxTiltErrorRad: navigationFlight.navigation.maxTiltRad,
    maxYawRateErrorRadS: 1 * DEG,
    maxEstimateErrorRad: 0.75 * DEG,
  }),
});

// Dry grass, zM below the origin, world NED.
const grass = (zM: number): QuadGround => Object.freeze({ zM, friction: 0.6, groundEffect: true });
// A metre below where the hand lets go.
const OVER_THE_GROUND = grass(1);

// The position hold in a steady 5 m/s from the west, turbulent at 1 m/s over 2 s. The navigation
// leans into it on its integrators. Worst measured from 15 s: tilted 9.2 to 10.3 deg on average and up
// to 18.0 deg in the turbulence, 5.50 m off, 0.35 m in altitude, a yaw rate of 0.47 deg/s.
export const quadWind: QuadScenario = navigation({
  name: 'wind',
  durationS: 45,
  target: holdTarget,
  wind: Object.freeze({ seed: 4, params: deepFrozen({ meanMS: { x: 0, y: 5, z: 0 }, turbulenceSigmaMS: 1, turbulenceTimeS: 2 }) }),
  criteria: Object.freeze({ ...quadPositionHold.criteria, maxTiltErrorRad: 20 * DEG, maxYawRateErrorRadS: 0.75 * DEG, maxAltitudeErrorM: 0.5 }),
});

// The position hold, still but for 10 m/s from the north from 20 s to 22 s. It is pushed 1.5 to 2.6 m
// south and flies back; the tilt peaks as the gust stops, the integrators still leaning into it.
// Worst measured from 15 s: a tilt of 22.4 deg, 5.84 m off, 0.08 m in altitude, a yaw rate of 0.45
// deg/s.
export const quadGust: QuadScenario = navigation({
  name: 'gust',
  durationS: 45,
  target: holdTarget,
  criteria: Object.freeze({ ...quadPositionHold.criteria, maxTiltErrorRad: 25 * DEG, maxYawRateErrorRadS: 0.75 * DEG }),
});

export const quadGustSchedule: readonly QuadEventAt[] = Object.freeze([
  at(20, { kind: 'wind', params: { ...stillAir, meanMS: { x: -10, y: 0, z: 0 } } }),
  at(22, { kind: 'wind', params: stillAir }),
]);

const altitudeHold: QuadTarget = Object.freeze({ ...quadHover.target, mode: FLIGHT_MODE_ALTITUDE });

// Held with its feet on the ground at the origin, in ALTITUDE. Let go at hover thrust, the ground
// effect lifts it 8.6 to 10.3 cm before the altitude hold takes it back. It climbs at the 2 m/s limit
// from 2 s to 4.5 s, holds, and descends at the 1 m/s limit from 10 s until it is down. Worst measured:
// a climb of 1.79 m/s to 4.95 to 5.02 m, touching down at 16.29 to 16.35 s at up to 0.96 m/s, a tilt
// of 0.11 deg and a yaw rate of 0.04 deg/s.
export const quadTakeoffAndLanding: QuadScenario = navigation({
  name: 'takeoff and landing',
  durationS: 20,
  target: altitudeHold,
  ground: grass(defaultQuadParams.gearHeightM),
  criteria: Object.freeze({
    settledFromS: 2,
    maxTiltErrorRad: 0.5 * DEG,
    maxYawRateErrorRadS: 0.5 * DEG,
    maxClimbMS: navigationFlight.navigation.maxClimbMS,
    maxAltitudeOvershootM: 0.15,
    maxTouchdownSpeedMS: 1.2,
  }),
});

export const quadTakeoffAndLandingSchedule: readonly QuadEventAt[] = Object.freeze([
  at(2, { kind: 'setpoint', target: { ...altitudeHold, climbRateMS: navigationFlight.navigation.maxClimbMS } }),
  at(4.5, { kind: 'setpoint', target: altitudeHold }),
  at(10, { kind: 'setpoint', target: { ...altitudeHold, climbRateMS: -navigationFlight.navigation.maxDescentMS } }),
]);

// The position hold over the ground with the rear-right motor, the third (spec §7), at 70 % of its
// thrust from 20 s. It yaws at up to 7.53 deg/s and tilts up to 6.52 deg while the loops take up the
// loss, its yaw rate back under 0.5 deg/s by 20.92 s; the altitude dips by up to 0.33 m. From 25 s
// it holds as the hold does, within 2.85 deg of level, 0.13 deg/s of yaw, 0.18 m of altitude and
// 5.41 m of the target, the weak motor commanded at 0.70 against 0.49 for the others.
export const quadMotorFailure: QuadScenario = navigation({
  name: 'motor failure',
  durationS: 45,
  target: holdTarget,
  ground: OVER_THE_GROUND,
  criteria: Object.freeze({
    ...quadPositionHold.criteria,
    maxTiltErrorRad: 8 * DEG,
    maxYawRateErrorRadS: 10 * DEG,
    maxAltitudeErrorM: 0.4,
    maxTouchdownSpeedMS: 1,
  }),
});

export const quadMotorFailureSchedule: readonly QuadEventAt[] = Object.freeze([
  at(20, { kind: 'motors', thrustScale: { ...defaultQuadParams.motorThrustScale, motorRearRight: 0.7 } }),
]);

// The position hold with the IMU frozen for 50 ms at 20 s (spec §7): 25 ticks of the same reading.
// It passes the hold's checks, with the hold's worst from 15 s: 2.88 deg, 0.13 deg/s, 5.42 m and
// 0.07 m. Against the same run without the freeze, the body rates differ by up to 0.97 deg/s, the tilt
// by 0.08 deg and the position by 0.013 m.
export const quadImuFreeze: QuadScenario = navigation({
  name: 'IMU freeze',
  durationS: 45,
  target: holdTarget,
  criteria: quadPositionHold.criteria,
});

export const quadImuFreezeSchedule: readonly QuadEventAt[] = Object.freeze([
  at(20, { kind: 'imu', params: { ...mpu6050ImuParams, frozen: true } }),
  at(20.05, { kind: 'imu', params: mpu6050ImuParams }),
]);

// The hover a metre over the ground with a gyro reading 20 deg/s of roll that is not there (spec §7),
// from the start. The alignment seeds the bias estimate clamped at biasLimitRadS, 10 deg/s, and the
// estimate then rolls away at the other 10 deg/s faster than the accelerometer pulls it back. The
// quad rolls and sinks, touches down at 3.57 s at 0.99 m/s, tips over on the ground, and is at rest on
// its back by 9.6 s, 178.5 deg from level. It does not pass.
export const quadGyroBias: QuadScenario = Object.freeze({
  ...quadHover,
  name: 'gyro bias',
  imu: Object.freeze({ seed: 0, params: deepFrozen({ ...idealImuParams, gyroBiasRadS: { x: 20 * DEG, y: 0, z: 0 } }) }),
  ground: OVER_THE_GROUND,
});
