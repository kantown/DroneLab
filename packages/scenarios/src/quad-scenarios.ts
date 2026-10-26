import { FLIGHT_MODE_MISSION, type FlightParams } from '@dronelab/flight-wasm';
import { defaultQuadParams, geodeticFromNed, hoverCommand, type Geodetic } from '@dronelab/physics';
import { dipoleField, hmc5883lMagParams, idealImuParams, ms5611BaroParams, neoM8GpsParams } from '@dronelab/sim-sensors';

import { angleFlightParams, angleTarget, type AngleFlightParams, type QuadScenario, type QuadWaypoint } from './quad';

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

// Pole Mokotowskie, a park in Warsaw.
const squareOrigin: Geodetic = Object.freeze({ latitudeRad: 52.2132 * DEG, longitudeRad: 20.9936 * DEG, altitudeM: 105 });

const corner = (northM: number, eastM: number): QuadWaypoint => {
  const { latitudeRad, longitudeRad } = geodeticFromNed(squareOrigin, { x: northM, y: eastM, z: 0 });
  return Object.freeze({ latitudeRad, longitudeRad, altitudeM: 5 });
};

// The starting values of the M4 Decisions that slice 5 flew in closed loop, none measured on this
// mission yet: the filter at 2.5 s and 5 s, each loop at about a quarter of the bandwidth of the one
// it drives (velocity 1.5 rad/s and position 0.4 1/s; vertical speed 3 rad/s, behind only the motor
// lag, and altitude 0.75 1/s).
const navigationFlight: FlightParams = deepFrozen({
  ...m3Flight,
  attitude: {
    ...m3Flight.attitude,
    magKp: 0.5,
    magMinHorizontalUt: 5,
    declinationRad: dipoleField(squareOrigin.latitudeRad, squareOrigin.longitudeRad).declinationRad,
    magOffsetUt: { x: 0, y: 0, z: 0 },
    magTimeoutS: 0.1,
    compensatedKp: 2,
  },
  position: { horizontalTauS: 2.5, verticalTauS: 5, gpsTimeoutS: 0.5, baroTimeoutS: 0.2, accelerationCutoffHz: 2 },
  navigation: {
    positionKp: 0.4,
    velocity: { kp: 1.5, ki: 0.5, kd: 0, iLimit: 3, outLimit: 5 },
    altitudeKp: 0.75,
    climb: { kp: 3, ki: 1, kd: 0, iLimit: 5, outLimit: 6 },
    hoverThrottle: hoverCommand(defaultQuadParams),
    minCollective: 0.1,
    maxSpeedMS: 5,
    maxClimbMS: 2,
    maxDescentMS: 1,
    maxDescentAccelerationMS2: 5,
    maxTiltRad: 35 * DEG,
    headingKp: 2,
    maxYawRateRadS: 1,
    acceptanceRadiusM: 1,
  },
});

// Four waypoints 20 m apart, 5 m above home, flown in MISSION from the release, with a GPS, a
// barometer and a magnetometer: it reaches the last and ends within its acceptance radius, on the
// core's estimate. In MISSION the navigation sets the tilt and the yaw rate, not the target, so the
// checks only bound them loosely, past the navigation's 35° and 1 rad/s limits; slice 8 measures
// what a mission flight should be held to.
export const quadSquareMission: QuadScenario = Object.freeze({
  ...quadHover,
  name: 'square mission',
  // Over sensor seeds 0 to 9 the last leg starts at 22 to 29 s, and at 40 s the estimate is within
  // 0.84 m of the last waypoint.
  durationS: 40,
  criteria: Object.freeze({ settledFromS: 2, maxTiltErrorRad: 45 * DEG, maxYawRateErrorRadS: 1.5 }),
  target: Object.freeze({ ...quadHover.target, mode: FLIGHT_MODE_MISSION }),
  flight: navigationFlight,
  origin: squareOrigin,
  gps: Object.freeze({ seed: 1, params: neoM8GpsParams }),
  baro: Object.freeze({ seed: 2, params: ms5611BaroParams }),
  mag: Object.freeze({ seed: 3, params: hmc5883lMagParams }),
  mission: Object.freeze([corner(20, 0), corner(20, 20), corner(0, 20), corner(0, 0)]) as QuadWaypoint[],
});
