import type { ControlTarget } from '@dronelab/flight-wasm';

import { FieldGroup, type Field } from './FieldGroup';
import { parseInRange, parseSigned, sameValues } from './fields';
import type { LiveQuadSim } from './useQuadSim';
import './pid.css';

const DEG = Math.PI / 180;

// Past a half turn the same tilt is reached the other way round.
const angle = (key: 'rollRad' | 'pitchRad', label: string): Field<ControlTarget> => ({
  key,
  label,
  unit: '°',
  get: (t) => t[key] / DEG,
  set: (t, v) => ({ ...t, [key]: v * DEG }),
  parse: (text) => parseInRange(text, -180, 180),
  error: 'Enter −180 to 180',
});

const FIELDS: readonly Field<ControlTarget>[] = [
  angle('rollRad', 'Roll'),
  angle('pitchRad', 'Pitch'),
  {
    key: 'yawRateRadS',
    label: 'Yaw rate',
    unit: '°/s',
    get: (t) => t.yawRateRadS / DEG,
    set: (t, v) => ({ ...t, yawRateRadS: v * DEG }),
    parse: parseSigned,
    error: 'Enter a number',
  },
  {
    key: 'throttle',
    label: 'Throttle',
    unit: '',
    get: (t) => t.throttle,
    set: (t, v) => ({ ...t, throttle: v }),
    // The core clamps the throttle to [0, 1], so a value outside it is a typo, not a command.
    parse: (text) => parseInRange(text, 0, 1),
    error: 'Enter 0 to 1',
  },
];

export interface SetpointPanelProps {
  live: Pick<LiveQuadSim, 'target' | 'done' | 'apply'>;
  defaults: ControlTarget;
  // The collective command whose thrust carries the vehicle's weight.
  hoverThrottle: number;
  replaying?: boolean;
}

// What the core is asked to hold: a roll and a pitch, a yaw rate and a collective throttle.
export function SetpointPanel({ live, defaults, hoverThrottle, replaying = false }: SetpointPanelProps) {
  const { target, done } = live;

  // apply() throws once the run is over, and a blur or a click can still land after the last tick.
  const apply = (next: ControlTarget) => {
    try {
      live.apply({ kind: 'setpoint', target: next });
    } catch {
      // The run ended after the last render; the next one disables the controls and says so.
    }
  };

  return (
    <div className="tuning">
      <div className="gain-sets">
        <FieldGroup legend="Setpoint" fields={FIELDS} value={target} disabled={done} onApply={apply} />
        <div className="presets">
          <button
            type="button"
            className="restore-gains"
            disabled={done || target.throttle === hoverThrottle}
            onClick={() => apply({ ...target, throttle: hoverThrottle })}
          >
            Hover throttle
          </button>
          <button type="button" className="restore-gains" disabled={done || sameValues(target, defaults)} onClick={() => apply(defaults)}>
            Scenario setpoint
          </button>
        </div>
        <p className="tuning-hint">
          {done
            ? `The run has ended; ${replaying ? 'Reset replays the recorded setpoints.' : 'Reset starts over from the scenario setpoint.'}`
            : 'Enter or leaving a field sets the target from the next controller tick, held or not. Roll and pitch are angles from level, the yaw rate is about body z.'}
        </p>
      </div>
    </div>
  );
}
