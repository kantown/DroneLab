import {
  quadAltitudeStep,
  quadAltitudeStepSchedule,
  quadCompassOutage,
  quadCompassOutageSchedule,
  quadFastLeg,
  quadGpsOutage,
  quadGpsOutageSchedule,
  quadLongGpsOutage,
  quadLongGpsOutageSchedule,
  quadPositionHold,
  quadRollRecovery,
  quadSquareMission,
  quadUncalibratedCompass,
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
  ]);
});
