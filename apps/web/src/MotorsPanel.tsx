import type { QuadMotors } from '@dronelab/physics';
import type { QuadEventAt, QuadScenario } from '@dronelab/scenarios';

import { FieldGroup, type Field } from './FieldGroup';
import { parseNonNegative, sameValues } from './fields';
import type { LiveQuadSim } from './useQuadSim';
import './pid.css';

const MOTORS = [
  ['motorFrontLeft', 'Front left'],
  ['motorFrontRight', 'Front right'],
  ['motorRearRight', 'Rear right'],
  ['motorRearLeft', 'Rear left'],
] as const;

// Each motor's share of its maximum thrust, in percent: 0 is a dead motor.
export const MOTOR_FIELDS: readonly Field<QuadMotors>[] = MOTORS.map(([key, label]) => ({
  key,
  label,
  unit: '%',
  get: (scale) => scale[key] * 100,
  set: (scale, v) => ({ ...scale, [key]: v / 100 }),
  parse: (text) => {
    const percent = parseNonNegative(text);
    return percent !== null && percent <= 100 ? percent : null;
  },
  error: 'Enter 0 to 100',
}));

type Vehicle = Pick<QuadScenario, 'vehicle'>;

// Reset keeps the motors set in the run, as it keeps the sensors. The scenario's own schedule plays
// again, so what it had set by the run's tick is not a change.
export function keepTunedMotors(live: Pick<LiveQuadSim, 'vehicle' | 'tick'>, scenario: Vehicle, schedule: readonly QuadEventAt[] = []): QuadEventAt[] {
  let scheduled = scenario.vehicle.motorThrustScale;
  for (const { tick, event } of schedule) if (tick <= live.tick && event.kind === 'motors') scheduled = event.thrustScale;
  const thrustScale = live.vehicle.motorThrustScale;
  return sameValues(thrustScale, scheduled) ? [] : [{ tick: 0, event: { kind: 'motors', thrustScale } }];
}

export function MotorsPanel({ live, scenario, replaying = false }: { live: LiveQuadSim; scenario: Vehicle; replaying?: boolean }) {
  const { vehicle, done } = live;
  const defaults = scenario.vehicle.motorThrustScale;

  // apply() throws once the run is over, and a blur or a click can still land after the last tick.
  const apply = (thrustScale: QuadMotors) => {
    try {
      live.apply({ kind: 'motors', thrustScale });
    } catch {
      // The run ended after the last render; the next one disables the controls and says so.
    }
  };

  return (
    <div className="tuning">
      <div className="gain-sets">
        <div className="gain-groups">
          <FieldGroup legend="Thrust" fields={MOTOR_FIELDS} value={vehicle.motorThrustScale} disabled={done} onApply={apply} />
        </div>
        <div className="presets">
          <button type="button" className="restore-gains" disabled={done || sameValues(vehicle.motorThrustScale, defaults)} onClick={() => apply(defaults)}>
            Scenario motors
          </button>
        </div>
        <p className="tuning-hint">
          {done
            ? `The run has ended; ${replaying ? 'Reset replays the recorded motors too.' : 'Reset starts over with these motors.'}`
            : 'Enter or leaving a field sets that motor’s share of its maximum thrust from the next controller tick: a weak motor, or at 0 a dead one. The controller is not told.'}
        </p>
      </div>
    </div>
  );
}
