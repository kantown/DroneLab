import type { FlightParams } from '@dronelab/flight-wasm';
import type { AxisEventAt } from '@dronelab/scenarios';
import { useId, type KeyboardEvent } from 'react';

import { formatSigned } from './chart';
import { parseNonNegative, useDrafts } from './fields';
import type { LiveAxisSim } from './useAxisSim';
import './pid.css';

const DEG = 180 / Math.PI;

// Units follow from P = kp * error, I = sum(ki * error * dt), D = -kd * rate, with the output dimensionless.
const GAINS = [
  { key: 'kp', unit: '1/rad' },
  { key: 'ki', unit: '1/(rad·s)' },
  { key: 'kd', unit: 's/rad' },
] as const;
type Gain = (typeof GAINS)[number]['key'];

const sameFields = <T extends object>(a: T, b: T) => (Object.keys(a) as (keyof T)[]).every((k) => a[k] === b[k]);
const sameParams = (a: FlightParams, b: FlightParams) =>
  a.baseThrottle === b.baseThrottle && sameFields(a.roll, b.roll) && sameFields(a.attitude, b.attitude);

// Reset keeps the gains tuned in the run, so tune, reset and watch the recovery again is one loop.
export function keepTunedGains(live: LiveAxisSim, defaults: FlightParams): AxisEventAt[] {
  return sameParams(live.params, defaults) ? [] : [{ tick: 0, event: { kind: 'params', flight: live.params } }];
}

// replaying: Reset then plays the recording again rather than keeping the gains.
export function TuningPanel({ live, defaults, replaying = false }: { live: LiveAxisSim; defaults: FlightParams; replaying?: boolean }) {
  const id = useId();
  const { params, done } = live;
  const { text, edit } = useDrafts<Gain>(params);

  // apply() throws once the run is over, and a blur or a click can still land after the last tick.
  const apply = (flight: FlightParams) => {
    try {
      live.apply({ kind: 'params', flight });
    } catch {
      // The run ended after the last render; the next one disables the controls and says so.
    }
  };

  const commit = (gain: Gain) => {
    const draft = text[gain];
    const value = draft === undefined ? null : parseNonNegative(draft);
    if (value === null) return;
    if (value === params.roll[gain]) return edit(gain, undefined);
    apply({ ...params, roll: { ...params.roll, [gain]: value } });
  };

  const onKeyDown = (gain: Gain) => (e: KeyboardEvent<HTMLInputElement>) => {
    if (e.key === 'Enter') commit(gain);
    else if (e.key === 'Escape') edit(gain, undefined);
  };

  const last = live.samples[live.samples.length - 1];
  const pid = last?.output.rollPid;
  const readout = (value: number | undefined, digits: number, suffix = '') =>
    value === undefined ? '–' : `${formatSigned(value, digits)}${suffix}`;

  return (
    <div className="tuning">
      <fieldset className="gains">
        <legend>Roll PID gains</legend>
        <div className="gain-fields">
          {GAINS.map(({ key, unit }) => {
            const draft = text[key];
            const invalid = draft !== undefined && parseNonNegative(draft) === null;
            return (
              <div key={key} className="gain-field">
                <label htmlFor={`${id}-${key}`}>
                  {key} <span className="unit">{unit}</span>
                </label>
                <input
                  id={`${id}-${key}`}
                  type="text"
                  inputMode="decimal"
                  autoComplete="off"
                  spellCheck={false}
                  disabled={done}
                  value={draft ?? String(params.roll[key])}
                  aria-invalid={invalid}
                  aria-describedby={invalid ? `${id}-${key}-error` : undefined}
                  onChange={(e) => edit(key, e.target.value)}
                  onBlur={() => commit(key)}
                  onKeyDown={onKeyDown(key)}
                />
                {invalid && (
                  <span id={`${id}-${key}-error`} className="field-error">
                    <span className="icon" aria-hidden="true">
                      ✗
                    </span>
                    Enter a number ≥ 0
                  </span>
                )}
              </div>
            );
          })}
        </div>
        <button
          type="button"
          className="restore-gains"
          disabled={done || sameParams(params, defaults)}
          onClick={() => apply(defaults)}
        >
          Scenario gains
        </button>
        <p className="tuning-hint">
          {done
            ? `The run has ended; ${replaying ? 'Reset replays the recording.' : 'Reset starts over with these gains.'}`
            : 'Press Enter or leave the field to apply at the next controller tick; Esc reverts.'}
        </p>
      </fieldset>

      <section className="readout" aria-labelledby={`${id}-readout`}>
        <h3 id={`${id}-readout`}>Roll {last ? `at t = ${last.tS.toFixed(3)} s` : 'before the first tick'}</h3>
        <dl>
          <dt>
            <span className="key series-roll" />
            Actual
          </dt>
          <dd>{readout(last && last.rollRad * DEG, 2, '°')}</dd>
          <dt>
            <span className="key series-target" />
            Target
          </dt>
          <dd>{readout(last && last.targetRollRad * DEG, 2, '°')}</dd>
          <dt className="group-start">
            <span className="key series-p" />P
          </dt>
          <dd className="group-start">{readout(pid?.p, 3)}</dd>
          <dt>
            <span className="key series-i" />I
          </dt>
          <dd>{readout(pid?.i, 3)}</dd>
          <dt>
            <span className="key series-d" />D
          </dt>
          <dd>{readout(pid?.d, 3)}</dd>
        </dl>
      </section>
    </div>
  );
}
