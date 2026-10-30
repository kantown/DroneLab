import { stillAir, type WindParams } from '@dronelab/physics';
import type { QuadEventAt, QuadScenario } from '@dronelab/scenarios';
import { useMemo, useState } from 'react';

import { editWind, windForm, type WindForm } from './environment';
import { FieldGroup, type Field } from './FieldGroup';
import { parseInRange, parseNonNegative, parsePositive, parseSigned, sameValues } from './fields';
import type { LiveQuadSim } from './useQuadSim';
import './pid.css';

const MEAN: Field<WindForm>[] = [
  {
    key: 'speed',
    label: 'Speed',
    unit: 'm/s',
    get: (f) => f.speedMS,
    set: (f, v) => ({ ...f, speedMS: v }),
    parse: parseNonNegative,
    error: 'Enter a number ≥ 0',
  },
  {
    key: 'from',
    label: 'From',
    unit: '°',
    get: (f) => f.fromDeg,
    set: (f, v) => ({ ...f, fromDeg: v % 360 }),
    parse: (text) => parseInRange(text, 0, 360),
    error: 'Enter 0 to 360',
  },
  { key: 'up', label: 'Rising', unit: 'm/s', get: (f) => f.upMS, set: (f, v) => ({ ...f, upMS: v }), parse: parseSigned, error: 'Enter a number' },
];

const TURBULENCE: Field<WindForm>[] = [
  {
    key: 'sigma',
    label: 'σ',
    unit: 'm/s',
    get: (f) => f.turbulenceSigmaMS,
    set: (f, v) => ({ ...f, turbulenceSigmaMS: v }),
    parse: parseNonNegative,
    error: 'Enter a number ≥ 0',
  },
  {
    key: 'time',
    label: 'Time',
    unit: 's',
    get: (f) => f.turbulenceTimeS,
    set: (f, v) => ({ ...f, turbulenceTimeS: v }),
    parse: parsePositive,
    error: 'Enter a number > 0',
  },
];

const GROUPS = [
  { legend: 'Mean wind', fields: MEAN },
  { legend: 'Turbulence', fields: TURBULENCE },
];

type Air = Pick<QuadScenario, 'wind'>;

// Reset keeps the wind set in the run, as it keeps the sensors; the seed stays the scenario's. The
// scenario's own schedule, a gust, plays again, so what it had set by the run's tick is not a change.
export function keepTunedWind(live: Pick<LiveQuadSim, 'windParams' | 'tick'>, scenario: Air, schedule: readonly QuadEventAt[] = []): QuadEventAt[] {
  let scheduled = scenario.wind?.params ?? stillAir;
  for (const { tick, event } of schedule) if (tick <= live.tick && event.kind === 'wind') scheduled = event.params;
  return sameValues(live.windParams, scheduled) ? [] : [{ tick: 0, event: { kind: 'wind', params: live.windParams } }];
}

export function WindPanel({ live, scenario, replaying = false }: { live: LiveQuadSim; scenario: Air; replaying?: boolean }) {
  const { windParams: params, done } = live;
  const [calmFromDeg, setCalmFromDeg] = useState(0);
  // Kept while the run's wind is, so a draft survives the renders of a running sim.
  const form = useMemo(() => windForm(params, calmFromDeg), [params, calmFromDeg]);
  const defaults = scenario.wind?.params ?? stillAir;

  // apply() throws once the run is over, and a blur or a click can still land after the last tick.
  const apply = (next: WindParams) => {
    try {
      live.apply({ kind: 'wind', params: next });
    } catch {
      // The run ended after the last render; the next one disables the controls and says so.
    }
  };

  return (
    <div className="tuning">
      <div className="gain-sets">
        <div className="gain-groups">
          {GROUPS.map(({ legend, fields }) => (
            <FieldGroup
              key={legend}
              legend={legend}
              fields={fields}
              value={form}
              disabled={done}
              onApply={(next) => {
                setCalmFromDeg(next.fromDeg);
                apply(editWind(params, form, next));
              }}
            />
          ))}
        </div>
        <div className="presets">
          <button type="button" className="restore-gains" disabled={done || sameValues(params, defaults)} onClick={() => apply(defaults)}>
            Scenario wind
          </button>
          <button type="button" className="restore-gains" disabled={done || sameValues(params, stillAir)} onClick={() => apply(stillAir)}>
            Still air
          </button>
        </div>
        <p className="tuning-hint">
          {done
            ? `The run has ended; ${replaying ? 'Reset replays the recorded wind too.' : 'Reset starts over in this wind.'}`
            : 'Enter or leaving a field sets the wind from the next controller tick. The turbulence wanders around the mean on each axis by about σ, changing over about its time; its seed stays the scenario’s.'}
        </p>
      </div>
    </div>
  );
}
