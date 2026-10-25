import type { AxisFlightParams, PidParams } from '@dronelab/flight-wasm';
import type { AxisEventAt } from '@dronelab/scenarios';
import { useId, type KeyboardEvent } from 'react';

import { formatSigned } from './chart';
import { parseNonNegative, useDrafts } from './fields';
import type { LiveAxisSim } from './useAxisSim';
import './pid.css';

const DEG = 180 / Math.PI;

interface Gain {
  id: string;
  name: string;
  unit: string;
  get(params: AxisFlightParams): number;
  set(params: AxisFlightParams, value: number): AxisFlightParams;
}

const pidGain = (name: keyof PidParams, unit: string): Gain => ({
  id: `roll-${name}`,
  name,
  unit,
  get: (p) => p.roll[name],
  set: (p, v) => ({ ...p, roll: { ...p.roll, [name]: v } }),
});
const estimatorGain = (name: 'kp' | 'ki', unit: string): Gain => ({
  id: `attitude-${name}`,
  name,
  unit,
  get: (p) => p.attitude[name],
  set: (p, v) => ({ ...p, attitude: { ...p.attitude, [name]: v } }),
});

const GROUPS = [
  {
    legend: 'Roll PID gains',
    // Units follow from P = kp * error, I = sum(ki * error * dt), D = -kd * rate, with the output dimensionless.
    gains: [pidGain('kp', '1/rad'), pidGain('ki', '1/(rad·s)'), pidGain('kd', 's/rad')],
  },
  {
    legend: 'Estimator gains',
    // The estimate's error follows s^2 + kp s + ki, so kp is a rate and ki a rate squared.
    gains: [estimatorGain('kp', '1/s'), estimatorGain('ki', '1/s²')],
  },
];

const sameFields = <T extends object>(a: T, b: T) => (Object.keys(a) as (keyof T)[]).every((k) => a[k] === b[k]);
const sameParams = (a: AxisFlightParams, b: AxisFlightParams) =>
  a.baseThrottle === b.baseThrottle && sameFields(a.roll, b.roll) && sameFields(a.attitude, b.attitude);

// Reset keeps the gains tuned in the run, so tune, reset and watch the recovery again is one loop.
export function keepTunedGains(live: LiveAxisSim, defaults: AxisFlightParams): AxisEventAt[] {
  return sameParams(live.params, defaults) ? [] : [{ tick: 0, event: { kind: 'params', flight: live.params } }];
}

// replaying: Reset then plays the recording again rather than keeping the gains.
export function TuningPanel({ live, defaults, replaying = false }: { live: LiveAxisSim; defaults: AxisFlightParams; replaying?: boolean }) {
  const id = useId();
  const { params, done } = live;
  const { text, edit } = useDrafts<string>(params);

  // apply() throws once the run is over, and a blur or a click can still land after the last tick.
  const apply = (flight: AxisFlightParams) => {
    try {
      live.apply({ kind: 'params', flight });
    } catch {
      // The run ended after the last render; the next one disables the controls and says so.
    }
  };

  const commit = (gain: Gain) => {
    const draft = text[gain.id];
    const value = draft === undefined ? null : parseNonNegative(draft);
    if (value === null) return;
    if (value === gain.get(params)) return edit(gain.id, undefined);
    apply(gain.set(params, value));
  };

  const onKeyDown = (gain: Gain) => (e: KeyboardEvent<HTMLInputElement>) => {
    if (e.key === 'Enter') commit(gain);
    else if (e.key === 'Escape') edit(gain.id, undefined);
  };

  const last = live.samples[live.samples.length - 1];
  const pid = last?.output.rollPid;
  const readout = (value: number | undefined, digits: number, suffix = '') =>
    value === undefined ? '–' : `${formatSigned(value, digits)}${suffix}`;

  return (
    <div className="tuning">
      <div className="gain-sets">
        <div className="gain-groups">
          {GROUPS.map(({ legend, gains }) => (
            <fieldset key={legend} className="gains">
              <legend>{legend}</legend>
              <div className="gain-fields">
                {gains.map((gain) => {
                  const draft = text[gain.id];
                  const invalid = draft !== undefined && parseNonNegative(draft) === null;
                  const field = `${id}-${gain.id}`;
                  return (
                    <div key={gain.id} className="gain-field">
                      <label htmlFor={field}>
                        {gain.name} <span className="unit">{gain.unit}</span>
                      </label>
                      <input
                        id={field}
                        type="text"
                        inputMode="decimal"
                        autoComplete="off"
                        spellCheck={false}
                        disabled={done}
                        value={draft ?? String(gain.get(params))}
                        aria-invalid={invalid}
                        aria-describedby={invalid ? `${field}-error` : undefined}
                        onChange={(e) => edit(gain.id, e.target.value)}
                        onBlur={() => commit(gain)}
                        onKeyDown={onKeyDown(gain)}
                      />
                      {invalid && (
                        <span id={`${field}-error`} className="field-error">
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
            </fieldset>
          ))}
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
      </div>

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
