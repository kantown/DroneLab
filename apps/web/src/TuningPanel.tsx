import type { FlightParams, PidParams } from '@dronelab/flight-wasm';
import type { QuadEventAt } from '@dronelab/scenarios';

import { FieldGroup, type Field } from './FieldGroup';
import { parseNonNegative, sameValues } from './fields';
import type { LiveQuadSim } from './useQuadSim';
import './pid.css';

const DEG = Math.PI / 180;
const NON_NEGATIVE = 'Enter a number ≥ 0';

const gain = (key: string, label: string, unit: string, get: (p: FlightParams) => number, set: (p: FlightParams, v: number) => FlightParams): Field<FlightParams> => ({
  key,
  label,
  unit,
  get,
  set,
  parse: parseNonNegative,
  error: NON_NEGATIVE,
});

type RateAxis = 'rollRate' | 'pitchRate' | 'yawRate';
// Units follow from P = kp * error, I = sum(ki * error * dt), D = -kd * d(rate)/dt, with the error a
// rate in rad/s and the output dimensionless.
const ratePid = (axis: RateAxis): Field<FlightParams>[] =>
  (
    [
      ['kp', 's/rad'],
      ['ki', '1/rad'],
      ['kd', 's²/rad'],
    ] as const
  ).map(([name, unit]: readonly [keyof PidParams, string]) =>
    gain(`${axis}-${name}`, name, unit, (p) => p[axis][name], (p, v) => ({ ...p, [axis]: { ...p[axis], [name]: v } })),
  );

const estimator = (name: 'kp' | 'ki', unit: string) =>
  gain(`attitude-${name}`, name, unit, (p) => p.attitude[name], (p, v) => ({ ...p, attitude: { ...p.attitude, [name]: v } }));

const GROUPS: readonly { legend: string; fields: Field<FlightParams>[] }[] = [
  {
    legend: 'Angle loop',
    fields: [
      gain('angle-kp', 'kp', '1/s', (p) => p.angleKp, (p, v) => ({ ...p, angleKp: v })),
      gain('tilt-rate-limit', 'Tilt rate limit', '°/s', (p) => p.tiltRateLimitRadS / DEG, (p, v) => ({ ...p, tiltRateLimitRadS: v * DEG })),
    ],
  },
  { legend: 'Roll rate PID gains', fields: ratePid('rollRate') },
  { legend: 'Pitch rate PID gains', fields: ratePid('pitchRate') },
  { legend: 'Yaw rate PID gains', fields: ratePid('yawRate') },
  // The estimate's error follows s^2 + kp s + ki, so kp is a rate and ki a rate squared.
  { legend: 'Estimator gains', fields: [estimator('kp', '1/s'), estimator('ki', '1/s²')] },
];

// Reset keeps the gains tuned in the run, so tune, reset and watch the recovery again is one loop.
export function keepTunedGains(live: LiveQuadSim, defaults: FlightParams): QuadEventAt[] {
  return sameValues(live.params, defaults) ? [] : [{ tick: 0, event: { kind: 'params', flight: live.params } }];
}

// Gains that fly nothing now, once the run is over or over a log: a replay or re-run compared as B
// pins what they change, and after a run Reset starts over with them.
export interface Retune {
  params: FlightParams;
  onChange(flight: FlightParams): void;
  hint: string;
}

// replaying: Reset then plays the recording again rather than keeping the gains.
export function TuningPanel({ live, defaults, replaying = false, retune }: { live: LiveQuadSim; defaults: FlightParams; replaying?: boolean; retune?: Retune }) {
  const params = retune?.params ?? live.params;
  const done = live.done && !retune;

  // apply() throws once the run is over, and a blur or a click can still land after the last tick.
  const apply = (flight: FlightParams) => {
    if (retune) return retune.onChange(flight);
    try {
      live.apply({ kind: 'params', flight });
    } catch {
      // The run ended after the last render; the next one disables the controls and says so.
    }
  };

  return (
    <div className="tuning">
      <div className="gain-sets">
        <div className="gain-groups">
          {GROUPS.map(({ legend, fields }) => (
            <FieldGroup key={legend} legend={legend} fields={fields} value={params} disabled={done} onApply={apply} />
          ))}
        </div>
        <button type="button" className="restore-gains" disabled={done || sameValues(params, defaults)} onClick={() => apply(defaults)}>
          Scenario gains
        </button>
        <p className="tuning-hint">
          {retune
            ? retune.hint
            : done
              ? `The run has ended; ${replaying ? 'Reset replays the recording.' : 'Reset starts over with these gains.'}`
              : 'Press Enter or leave the field to apply at the next controller tick; Esc reverts.'}
        </p>
      </div>
    </div>
  );
}
