import type { AxisEventAt } from '@dronelab/scenarios';
import { STANDARD_GRAVITY_MS2, mpu6050ImuParams, type ImuParams } from '@dronelab/sim-sensors';
import { useId, type KeyboardEvent } from 'react';

import { parseNonNegative, parseSigned, useDrafts } from './fields';
import type { LiveAxisSim } from './useAxisSim';
import './pid.css';

const DEG = Math.PI / 180;
const MG = 1e-3 * STANDARD_GRAVITY_MS2;

// Each field in the unit a datasheet quotes, converted to SI on the way in and out. Biases only where
// a roll estimate feels them: the gyro x rate it integrates, and accelerometer y, which tilts the
// gravity it reads when level; a z bias does not move it there.
const FIELDS = [
  {
    key: 'gyroSigma',
    label: 'Gyro noise σ',
    unit: '°/s',
    signed: false,
    get: (p: ImuParams) => p.gyroSigmaRadS / DEG,
    set: (p: ImuParams, v: number): ImuParams => ({ ...p, gyroSigmaRadS: v * DEG }),
  },
  {
    key: 'accelSigma',
    label: 'Accel noise σ',
    unit: 'mg',
    signed: false,
    get: (p: ImuParams) => p.accelSigmaMS2 / MG,
    set: (p: ImuParams, v: number): ImuParams => ({ ...p, accelSigmaMS2: v * MG }),
  },
  {
    key: 'gyroBiasX',
    label: 'Gyro bias x',
    unit: '°/s',
    signed: true,
    get: (p: ImuParams) => p.gyroBiasRadS.x / DEG,
    set: (p: ImuParams, v: number): ImuParams => ({ ...p, gyroBiasRadS: { ...p.gyroBiasRadS, x: v * DEG } }),
  },
  {
    key: 'accelBiasY',
    label: 'Accel bias y',
    unit: 'mg',
    signed: true,
    get: (p: ImuParams) => p.accelBiasMS2.y / MG,
    set: (p: ImuParams, v: number): ImuParams => ({ ...p, accelBiasMS2: { ...p.accelBiasMS2, y: v * MG } }),
  },
] as const;
type Field = (typeof FIELDS)[number]['key'];

const sameVec = (a: ImuParams['gyroBiasRadS'], b: ImuParams['gyroBiasRadS']) => a.x === b.x && a.y === b.y && a.z === b.z;
const sameImu = (a: ImuParams, b: ImuParams) =>
  a.gyroSigmaRadS === b.gyroSigmaRadS &&
  a.accelSigmaMS2 === b.accelSigmaMS2 &&
  sameVec(a.gyroBiasRadS, b.gyroBiasRadS) &&
  sameVec(a.accelBiasMS2, b.accelBiasMS2);

// Six significant digits hide the float noise the unit conversions leave in the last digits.
const show = (value: number) => String(Number(value.toPrecision(6)));

// Reset keeps the IMU set in the run, like the gains. The seed stays the scenario's, so the same
// settings give the same noise again.
export function keepTunedImu(live: LiveAxisSim, defaults: ImuParams): AxisEventAt[] {
  return sameImu(live.imuParams, defaults) ? [] : [{ tick: 0, event: { kind: 'imu', params: live.imuParams } }];
}

// replaying: Reset then plays the recording again rather than keeping the IMU.
export function ImuPanel({ live, defaults, replaying = false }: { live: LiveAxisSim; defaults: ImuParams; replaying?: boolean }) {
  const id = useId();
  const { imuParams, done } = live;
  const { text, edit } = useDrafts<Field>(imuParams);
  const mpu6050 = { ...imuParams, gyroSigmaRadS: mpu6050ImuParams.gyroSigmaRadS, accelSigmaMS2: mpu6050ImuParams.accelSigmaMS2 };

  const parse = (field: (typeof FIELDS)[number], draft: string) => (field.signed ? parseSigned : parseNonNegative)(draft);

  // apply() throws once the run is over, and a blur or a click can still land after the last tick.
  const apply = (params: ImuParams) => {
    try {
      live.apply({ kind: 'imu', params });
    } catch {
      // The run ended after the last render; the next one disables the controls and says so.
    }
  };

  const commit = (field: (typeof FIELDS)[number]) => {
    const draft = text[field.key];
    const value = draft === undefined ? null : parse(field, draft);
    if (value === null) return;
    // Against what the field shows rather than the stored value, which can have more digits.
    if (value === Number(show(field.get(imuParams)))) return edit(field.key, undefined);
    apply(field.set(imuParams, value));
  };

  const onKeyDown = (field: (typeof FIELDS)[number]) => (e: KeyboardEvent<HTMLInputElement>) => {
    if (e.key === 'Enter') commit(field);
    else if (e.key === 'Escape') edit(field.key, undefined);
  };

  return (
    <div className="tuning">
      <fieldset className="gains">
        <legend>IMU</legend>
        <div className="gain-fields">
          {FIELDS.map((field) => {
            const { key, label, unit } = field;
            const draft = text[key];
            const invalid = draft !== undefined && parse(field, draft) === null;
            return (
              <div key={key} className="gain-field">
                <label htmlFor={`${id}-${key}`}>
                  {label} <span className="unit">{unit}</span>
                </label>
                <input
                  id={`${id}-${key}`}
                  type="text"
                  inputMode="decimal"
                  autoComplete="off"
                  spellCheck={false}
                  disabled={done}
                  value={draft ?? show(field.get(imuParams))}
                  aria-invalid={invalid}
                  aria-describedby={invalid ? `${id}-${key}-error` : undefined}
                  onChange={(e) => edit(key, e.target.value)}
                  onBlur={() => commit(field)}
                  onKeyDown={onKeyDown(field)}
                />
                {invalid && (
                  <span id={`${id}-${key}-error`} className="field-error">
                    <span className="icon" aria-hidden="true">
                      ✗
                    </span>
                    {field.signed ? 'Enter a number' : 'Enter a number ≥ 0'}
                  </span>
                )}
              </div>
            );
          })}
        </div>
        <div className="imu-presets">
          <button
            type="button"
            className="restore-gains"
            disabled={done || sameImu(imuParams, defaults)}
            onClick={() => apply(defaults)}
          >
            Scenario IMU
          </button>
          <button
            type="button"
            className="restore-gains"
            disabled={done || sameImu(imuParams, mpu6050)}
            onClick={() => apply(mpu6050)}
          >
            MPU6050 noise
          </button>
        </div>
        <p className="tuning-hint">
          {done
            ? `The run has ended; ${replaying ? 'Reset replays the recorded IMU too.' : 'Reset starts over with this IMU.'}`
            : 'Enter or leaving a field sets the IMU from the next controller tick, whose estimate reads the gyro and the accelerometer. The noise seed stays the scenario’s.'}
        </p>
      </fieldset>
    </div>
  );
}
