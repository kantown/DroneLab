import type { FlightParams, PidParams } from '@dronelab/flight-wasm';
import type { QuadEventAt } from '@dronelab/scenarios';
import type { Fields } from '@dronelab/telemetry';

import { FieldGroup, type Field } from './FieldGroup';
import { parseNonNegative, sameValues, show } from './fields';
import type { LiveQuadSim } from './useQuadSim';
import './pid.css';

const DEG = Math.PI / 180;
const NON_NEGATIVE = 'Enter a number ≥ 0';

interface Gain extends Field<FlightParams> {
  // The stored value, in the params' unit; undefined where a log's PARAMS lacks it.
  read(p: Fields<FlightParams>): number | undefined;
}

// `perUnit`: the params' unit in the shown one.
const gain = (
  key: string,
  label: string,
  unit: string,
  read: (p: Fields<FlightParams>) => number | undefined,
  write: (p: FlightParams, v: number) => FlightParams,
  perUnit = 1,
): Gain => ({
  key,
  label,
  unit,
  read,
  get: (p) => read(p)! / perUnit,
  set: (p, v) => write(p, v * perUnit),
  parse: parseNonNegative,
  error: NON_NEGATIVE,
});

type RateAxis = 'rollRate' | 'pitchRate' | 'yawRate';
// Units follow from P = kp * error, I = sum(ki * error * dt), D = -kd * d(rate)/dt, with the error a
// rate in rad/s and the output dimensionless.
const ratePid = (axis: RateAxis): Gain[] =>
  (
    [
      ['kp', 's/rad'],
      ['ki', '1/rad'],
      ['kd', 's²/rad'],
    ] as const
  ).map(([name, unit]: readonly [keyof PidParams, string]) =>
    gain(`${axis}-${name}`, name, unit, (p) => p[axis]?.[name], (p, v) => ({ ...p, [axis]: { ...p[axis], [name]: v } })),
  );

const estimator = (name: 'kp' | 'ki', unit: string) =>
  gain(`attitude-${name}`, name, unit, (p) => p.attitude?.[name], (p, v) => ({ ...p, attitude: { ...p.attitude, [name]: v } }));

// `name` before a field's label where it stands alone: `roll rate kp`.
const GROUPS: readonly { legend: string; name: string; fields: Gain[] }[] = [
  {
    legend: 'Angle loop',
    name: 'angle loop',
    fields: [
      gain('angle-kp', 'kp', '1/s', (p) => p.angleKp, (p, v) => ({ ...p, angleKp: v })),
      gain('tilt-rate-limit', 'Tilt rate limit', '°/s', (p) => p.tiltRateLimitRadS, (p, v) => ({ ...p, tiltRateLimitRadS: v }), DEG),
    ],
  },
  { legend: 'Roll rate PID gains', name: 'roll rate', fields: ratePid('rollRate') },
  { legend: 'Pitch rate PID gains', name: 'pitch rate', fields: ratePid('pitchRate') },
  { legend: 'Yaw rate PID gains', name: 'yaw rate', fields: ratePid('yawRate') },
  // The estimate's error follows s^2 + kp s + ki, so kp is a rate and ki a rate squared.
  { legend: 'Estimator gains', name: 'estimator', fields: [estimator('kp', '1/s'), estimator('ki', '1/s²')] },
];

// Each gain of `params` that one of `flown`, the PARAMS a run flew, sets otherwise, as Tuning shows it:
// `roll rate kp = 0.09 s/rad`. Compared as f32s, as a log holds them.
export function gainsApart(params: FlightParams, flown: readonly Fields<FlightParams>[]): string[] {
  const same = (a: number | undefined, b: number) => a !== undefined && Object.is(Math.fround(a), Math.fround(b));
  return GROUPS.flatMap(({ name, fields }) =>
    fields
      .filter((field) => flown.some((p) => !same(field.read(p), field.read(params)!)))
      .map((field) => `${name} ${field.label.toLowerCase()} = ${show(field.get(params), field.digits)} ${field.unit}`),
  );
}

// Reset keeps the gains tuned in the run, so tune, reset and watch the recovery again is one loop.
export function keepTunedGains(live: LiveQuadSim, defaults: FlightParams): QuadEventAt[] {
  return sameValues(live.params, defaults) ? [] : [{ tick: 0, event: { kind: 'params', flight: live.params } }];
}

// Gains that fly nothing now, once the run is over or over a log: a replay or re-run compared as B
// flies them from its start, and after a run Reset starts over with them.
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
