import { FLIGHT_MODE_ALTITUDE, FLIGHT_MODE_ANGLE, FLIGHT_MODE_MISSION, FLIGHT_MODE_POSITION, type FlightMode } from '@dronelab/flight-wasm';
import type { Place, QuadTarget } from '@dronelab/scenarios';
import { useId } from 'react';

import { FieldGroup, type Field } from './FieldGroup';
import { parseInRange, parseSigned, sameValues } from './fields';
import { enterMode } from './modes';
import type { LiveQuadSim } from './useQuadSim';
import './pid.css';

const DEG = Math.PI / 180;

type AngleKey = 'rollRad' | 'pitchRad' | 'latitudeRad' | 'longitudeRad' | 'headingRad';

const angle = (key: AngleKey, label: string, limit: number, digits?: number): Field<QuadTarget> => ({
  key,
  label,
  unit: '°',
  get: (t) => t[key] / DEG,
  set: (t, v) => ({ ...t, [key]: v * DEG }),
  parse: (text) => parseInRange(text, -limit, limit),
  error: `Enter −${limit} to ${limit}`,
  digits,
});

const signed = (key: 'yawRateRadS' | 'climbRateMS' | 'altitudeM', label: string, unit: string, scale = 1): Field<QuadTarget> => ({
  key,
  label,
  unit,
  get: (t) => t[key] / scale,
  set: (t, v) => ({ ...t, [key]: v * scale }),
  parse: parseSigned,
  error: 'Enter a number',
});

// Past a half turn the same tilt is reached the other way round.
const ROLL = angle('rollRad', 'Roll', 180);
const PITCH = angle('pitchRad', 'Pitch', 180);
const YAW_RATE = signed('yawRateRadS', 'Yaw rate', '°/s', DEG);
const THROTTLE: Field<QuadTarget> = {
  key: 'throttle',
  label: 'Throttle',
  unit: '',
  get: (t) => t.throttle,
  set: (t, v) => ({ ...t, throttle: v }),
  // The core clamps the throttle to [0, 1], so a value outside it is a typo, not a command.
  parse: (text) => parseInRange(text, 0, 1),
  error: 'Enter 0 to 1',
};

// Ten digits of a degree are about a centimetre, near the core's binary angles.
const MODES: readonly { mode: FlightMode; label: string; fields: readonly Field<QuadTarget>[]; hint: string }[] = [
  {
    mode: FLIGHT_MODE_ANGLE,
    label: 'Angle',
    fields: [ROLL, PITCH, YAW_RATE, THROTTLE],
    hint: 'Roll and pitch are angles from level, the yaw rate is about body z, and the throttle is the collective.',
  },
  {
    mode: FLIGHT_MODE_ALTITUDE,
    label: 'Altitude',
    fields: [ROLL, PITCH, YAW_RATE, signed('climbRateMS', 'Climb rate', 'm/s'), THROTTLE],
    hint: 'The tilt and yaw rate as in Angle; the climb rate moves the altitude held, 0 holds it.',
  },
  {
    mode: FLIGHT_MODE_POSITION,
    label: 'Position',
    fields: [
      angle('latitudeRad', 'Latitude', 90, 10),
      angle('longitudeRad', 'Longitude', 180, 10),
      signed('altitudeM', 'Altitude', 'm'),
      angle('headingRad', 'Heading', 360),
      THROTTLE,
    ],
    hint: 'The altitude is above home, the heading from true north, clockwise. Entering it holds where the core estimates the quad is.',
  },
  {
    mode: FLIGHT_MODE_MISSION,
    label: 'Mission',
    fields: [THROTTLE],
    hint: 'It flies the waypoints on the map in turn and holds the last.',
  },
];

export interface SetpointPanelProps {
  live: Pick<LiveQuadSim, 'target' | 'samples' | 'done' | 'apply'>;
  defaults: QuadTarget;
  // The collective command whose thrust carries the vehicle's weight.
  hoverThrottle: number;
  replaying?: boolean;
  // Where POSITION holds when entered before the core has a position and the target no place.
  origin?: Place;
}

// What the core is asked to fly: its mode and the fields that mode reads.
export function SetpointPanel({ live, defaults, hoverThrottle, replaying = false, origin }: SetpointPanelProps) {
  const id = useId();
  const { target, done } = live;
  const shown = MODES.find((m) => m.mode === target.mode)!;

  // apply() throws once the run is over, and a blur or a click can still land after the last tick.
  const apply = (next: QuadTarget) => {
    try {
      live.apply({ kind: 'setpoint', target: next });
    } catch {
      // The run ended after the last render; the next one disables the controls and says so.
    }
  };

  return (
    <div className="tuning">
      <div className="gain-sets">
        <fieldset className="gains choices">
          <legend>Mode</legend>
          {MODES.map(({ mode, label }) => (
            <label key={mode}>
              <input
                type="radio"
                name={`${id}-mode`}
                checked={mode === target.mode}
                disabled={done}
                onChange={() => apply(enterMode(target, mode, live.samples.at(-1)?.output, origin))}
              />
              {label}
            </label>
          ))}
        </fieldset>
        <FieldGroup legend="Setpoint" fields={shown.fields} value={target} disabled={done} onApply={apply} />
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
            : `Enter, leaving a field or a mode sets the target from the next controller tick, held or not. ${shown.hint}${
                target.mode === FLIGHT_MODE_ANGLE ? '' : ' The throttle only switches the motors on: above 0 they run.'
              }`}
        </p>
      </div>
    </div>
  );
}
