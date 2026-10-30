import type { FlightCore, Vec3 } from '@dronelab/flight-wasm';
import { hmc5883lMagParams, mpu6050ImuParams, ms5611BaroParams, neoM8GpsParams } from '@dronelab/sim-sensors';

import {
  createQuadSim,
  quadAltitudeStep,
  quadAltitudeStepSchedule,
  quadCompassOutage,
  quadCompassOutageSchedule,
  quadFastLeg,
  quadGpsOutage,
  quadGpsOutageSchedule,
  quadGust,
  quadGustSchedule,
  quadGyroBias,
  quadHover,
  quadImuFreeze,
  quadImuFreezeSchedule,
  quadLongGpsOutage,
  quadLongGpsOutageSchedule,
  quadMotorFailure,
  quadMotorFailureSchedule,
  quadPositionHold,
  quadRollRecovery,
  quadSquareMission,
  quadTakeoffAndLanding,
  quadTakeoffAndLandingSchedule,
  quadUncalibratedCompass,
  quadWind,
  type QuadEvent,
  type QuadEventAt,
  type QuadScenario,
  type QuadSim,
} from '../src/index';

// The runs the log tests cover: every built-in scenario with its schedule, and one with every kind
// of event.
export const tickAt = (tS: number) => Math.round(tS / quadSquareMission.controlDtS);
export const timeUs = (tick: number) => Math.round(tick * quadSquareMission.controlDtS * 1e6);

export const KICK_RAD_S: Vec3 = { x: 0.3, y: -0.2, z: 0.1 };
export const kick: QuadEvent = { kind: 'kick', deltaBodyRateRadS: KICK_RAD_S };
const retune = (angleKp: number): QuadEvent => ({ kind: 'params', flight: { ...quadSquareMission.flight, angleKp } });
const gpsOutage = (outage: boolean): QuadEvent => ({ kind: 'gps', params: { ...neoM8GpsParams, outage } });
const magOutage = (outage: boolean): QuadEvent => ({ kind: 'mag', params: { ...hmc5883lMagParams, outage } });
const noisyImu: QuadEvent = { kind: 'imu', params: { ...mpu6050ImuParams, gyroSigmaRadS: 2 * mpu6050ImuParams.gyroSigmaRadS } };
const offsetBaro: QuadEvent = { kind: 'baro', params: { ...ms5611BaroParams, offsetPa: 30 } };
const [first, second, third] = quadSquareMission.mission!;
const shortcut = (current: number): QuadEvent => ({ kind: 'mission', waypoints: [first!, third!, second!], current });
const climb: QuadEvent = { kind: 'setpoint', target: { ...quadSquareMission.target, altitudeM: 8 } };

// The square mission retuned before its first update, kicked, given new params for each sensor,
// its mission edited and a setpoint, some of it scheduled and some applied live, two events in one
// tick, and stopped at 12 s with a mission edit applied for the tick it has not run.
const EDITED_SCHEDULE = (
  [
    [0, retune(1.2)],
    [3, kick],
    [3, noisyImu],
    [4, offsetBaro],
    [5, gpsOutage(true)],
    [6, gpsOutage(false)],
  ] as const
).map(([tS, event]): QuadEventAt => ({ tick: tickAt(tS), event }));
const EDITED_LIVE = [
  [7, magOutage(true)],
  [8, shortcut(1)],
  [9, climb],
  [10, kick],
  [10, retune(0.9)],
  [11, magOutage(false)],
] as const;

export function editedRun(core: FlightCore): QuadSim {
  const sim = createQuadSim(quadSquareMission, core, EDITED_SCHEDULE);
  for (const [tS, event] of EDITED_LIVE) {
    while (sim.tick < tickAt(tS)) sim.step();
    sim.apply(event);
  }
  while (sim.tick < tickAt(12)) sim.step();
  sim.apply(shortcut(2));
  return sim;
}

export interface SuiteRun {
  scenario: QuadScenario;
  run: (core: FlightCore) => QuadSim;
}

const finished =
  (scenario: QuadScenario, schedule: readonly QuadEventAt[] = []) =>
  (core: FlightCore) => {
    const sim = createQuadSim(scenario, core, schedule);
    while (!sim.done) sim.step();
    return sim;
  };

export const EDITED: SuiteRun = { scenario: quadSquareMission, run: editedRun };
export const HOVER: SuiteRun = { scenario: quadHover, run: finished(quadHover) };
export const LONGEST: SuiteRun = { scenario: quadUncalibratedCompass, run: finished(quadUncalibratedCompass) };
export const SUITE = new Map<string, SuiteRun>([
  ['hover', HOVER],
  ['roll recovery', { scenario: quadRollRecovery, run: finished(quadRollRecovery) }],
  ['position hold', { scenario: quadPositionHold, run: finished(quadPositionHold) }],
  ['altitude step', { scenario: quadAltitudeStep, run: finished(quadAltitudeStep, quadAltitudeStepSchedule) }],
  ['square mission', { scenario: quadSquareMission, run: finished(quadSquareMission) }],
  ['GPS outage', { scenario: quadGpsOutage, run: finished(quadGpsOutage, quadGpsOutageSchedule) }],
  ['compass outage', { scenario: quadCompassOutage, run: finished(quadCompassOutage, quadCompassOutageSchedule) }],
  ['long GPS outage', { scenario: quadLongGpsOutage, run: finished(quadLongGpsOutage, quadLongGpsOutageSchedule) }],
  ['uncalibrated compass', LONGEST],
  ['fast leg', { scenario: quadFastLeg, run: finished(quadFastLeg) }],
  ['wind', { scenario: quadWind, run: finished(quadWind) }],
  ['gust', { scenario: quadGust, run: finished(quadGust, quadGustSchedule) }],
  ['takeoff and landing', { scenario: quadTakeoffAndLanding, run: finished(quadTakeoffAndLanding, quadTakeoffAndLandingSchedule) }],
  ['motor failure', { scenario: quadMotorFailure, run: finished(quadMotorFailure, quadMotorFailureSchedule) }],
  ['IMU freeze', { scenario: quadImuFreeze, run: finished(quadImuFreeze, quadImuFreezeSchedule) }],
  ['gyro bias', { scenario: quadGyroBias, run: finished(quadGyroBias) }],
  ['square mission, edited live and stopped', EDITED],
]);
