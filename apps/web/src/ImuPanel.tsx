import type { QuadEventAt } from '@dronelab/scenarios';
import { STANDARD_GRAVITY_MS2, mpu6050ImuParams, type ImuParams, type Vec3 } from '@dronelab/sim-sensors';

import { FieldGroup, type Field } from './FieldGroup';
import { parseNonNegative, parseSigned, sameValues } from './fields';
import type { LiveQuadSim } from './useQuadSim';
import './pid.css';

const DEG = Math.PI / 180;
const MG = 1e-3 * STANDARD_GRAVITY_MS2;

// Each field in the unit a datasheet quotes, converted to SI on the way in and out.
const NOISE: Field<ImuParams>[] = [
  {
    key: 'gyro-sigma',
    label: 'Gyro σ',
    unit: '°/s',
    get: (p) => p.gyroSigmaRadS / DEG,
    set: (p, v) => ({ ...p, gyroSigmaRadS: v * DEG }),
    parse: parseNonNegative,
    error: 'Enter a number ≥ 0',
  },
  {
    key: 'accel-sigma',
    label: 'Accel σ',
    unit: 'mg',
    get: (p) => p.accelSigmaMS2 / MG,
    set: (p, v) => ({ ...p, accelSigmaMS2: v * MG }),
    parse: parseNonNegative,
    error: 'Enter a number ≥ 0',
  },
];

const bias = (sensor: 'gyroBiasRadS' | 'accelBiasMS2', unit: string, scale: number): Field<ImuParams>[] =>
  (['x', 'y', 'z'] as const).map((axis) => ({
    key: `${sensor}-${axis}`,
    label: axis,
    unit,
    get: (p) => p[sensor][axis] / scale,
    set: (p, v) => ({ ...p, [sensor]: { ...p[sensor], [axis]: v * scale } as Vec3 }),
    parse: parseSigned,
    error: 'Enter a number',
  }));

const GROUPS = [
  { legend: 'IMU noise', fields: NOISE },
  { legend: 'Gyro bias', fields: bias('gyroBiasRadS', '°/s', DEG) },
  { legend: 'Accelerometer bias', fields: bias('accelBiasMS2', 'mg', MG) },
];

// Reset keeps the IMU set in the run, like the gains. The seed stays the scenario's, so the same
// settings give the same noise again. It starts unfrozen: frozen from tick 0 the IMU reads zero, so
// the core would never align and the run never fly.
export function keepTunedImu(live: LiveQuadSim, defaults: ImuParams): QuadEventAt[] {
  const params = { ...live.imuParams, frozen: false };
  return sameValues(params, defaults) ? [] : [{ tick: 0, event: { kind: 'imu', params } }];
}

// replaying: Reset then plays the recording again rather than keeping the IMU.
export function ImuPanel({ live, defaults, replaying = false }: { live: LiveQuadSim; defaults: ImuParams; replaying?: boolean }) {
  const { imuParams, done } = live;
  const mpu6050 = { ...imuParams, gyroSigmaRadS: mpu6050ImuParams.gyroSigmaRadS, accelSigmaMS2: mpu6050ImuParams.accelSigmaMS2 };

  // apply() throws once the run is over, and a blur or a click can still land after the last tick.
  const apply = (params: ImuParams) => {
    try {
      live.apply({ kind: 'imu', params });
    } catch {
      // The run ended after the last render; the next one disables the controls and says so.
    }
  };

  return (
    <div className="tuning">
      <div className="gain-sets">
        <div className="gain-groups">
          {GROUPS.map(({ legend, fields }) => (
            <FieldGroup key={legend} legend={legend} fields={fields} value={imuParams} disabled={done} onApply={apply} />
          ))}
          <label className="outage">
            <input type="checkbox" checked={imuParams.frozen} disabled={done} onChange={(e) => apply({ ...imuParams, frozen: e.target.checked })} />
            Freeze
          </label>
        </div>
        <div className="presets">
          <button type="button" className="restore-gains" disabled={done || sameValues(imuParams, defaults)} onClick={() => apply(defaults)}>
            Scenario IMU
          </button>
          <button type="button" className="restore-gains" disabled={done || sameValues(imuParams, mpu6050)} onClick={() => apply(mpu6050)}>
            MPU6050 noise
          </button>
        </div>
        <p className="tuning-hint">
          {done
            ? `The run has ended; ${replaying ? 'Reset replays the recorded IMU too.' : 'Reset starts over with this IMU.'}`
            : 'Enter or leaving a field sets the IMU from the next controller tick, whose estimate reads the gyro and the accelerometer. Freeze repeats its last reading, as a hung sensor would. The noise seed stays the scenario’s.'}
        </p>
      </div>
    </div>
  );
}
