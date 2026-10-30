import {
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
} from '@dronelab/scenarios';
import { expect, it } from 'vitest';

import { BUILT_IN } from '../src/builtIn';

it('plays each built-in scenario’s own schedule, the one its bounds were measured on', () => {
  expect(BUILT_IN.map(({ scenario, schedule }) => [scenario, schedule])).toEqual([
    [quadRollRecovery, []],
    [quadPositionHold, []],
    [quadAltitudeStep, quadAltitudeStepSchedule],
    [quadSquareMission, []],
    [quadGpsOutage, quadGpsOutageSchedule],
    [quadCompassOutage, quadCompassOutageSchedule],
    [quadLongGpsOutage, quadLongGpsOutageSchedule],
    [quadUncalibratedCompass, []],
    [quadFastLeg, []],
    [quadWind, []],
    [quadGust, quadGustSchedule],
    [quadTakeoffAndLanding, quadTakeoffAndLandingSchedule],
    [quadMotorFailure, quadMotorFailureSchedule],
    [quadImuFreeze, quadImuFreezeSchedule],
    [quadGyroBias, []],
  ]);
});
