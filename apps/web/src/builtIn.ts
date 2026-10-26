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
  type QuadEventAt,
  type QuadScenario,
} from '@dronelab/scenarios';

export const NO_EVENTS: readonly QuadEventAt[] = [];

// A scenario and the events it plays, such as an outage.
export interface Choice {
  scenario: QuadScenario;
  schedule: readonly QuadEventAt[];
}

// Where the page starts, and what it offers a run with no place: a mission over the map shows the most.
export const SQUARE_MISSION: Choice = { scenario: quadSquareMission, schedule: NO_EVENTS };

export const BUILT_IN: readonly Choice[] = [
  { scenario: quadRollRecovery, schedule: NO_EVENTS },
  { scenario: quadPositionHold, schedule: NO_EVENTS },
  { scenario: quadAltitudeStep, schedule: quadAltitudeStepSchedule },
  SQUARE_MISSION,
  { scenario: quadGpsOutage, schedule: quadGpsOutageSchedule },
  { scenario: quadCompassOutage, schedule: quadCompassOutageSchedule },
  { scenario: quadLongGpsOutage, schedule: quadLongGpsOutageSchedule },
  { scenario: quadUncalibratedCompass, schedule: NO_EVENTS },
  { scenario: quadFastLeg, schedule: NO_EVENTS },
];
