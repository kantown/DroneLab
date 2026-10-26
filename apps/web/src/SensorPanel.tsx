import type { QuadEvent, QuadEventAt, QuadScenario } from '@dronelab/scenarios';
import type { BaroParams, GpsParams, MagParams, Vec3 } from '@dronelab/sim-sensors';
import { FieldGroup, type Field } from './FieldGroup';
import { parseNonNegative, parsePositive, parseSigned, sameValues } from './fields';
import type { LiveQuadSim } from './useQuadSim';
import './pid.css';

type Numeric<P> = { [K in keyof P]: P[K] extends number ? K : never }[keyof P] & string;

const field = <P,>(key: Numeric<P>, label: string, unit: string, parse = parseNonNegative): Field<P> => ({
  key,
  label,
  unit,
  get: (p) => p[key] as number,
  set: (p, v) => ({ ...p, [key]: v }),
  parse,
  error: parse === parseNonNegative ? 'Enter a number ≥ 0' : parse === parsePositive ? 'Enter a number > 0' : 'Enter a number',
});

const GPS: Field<GpsParams>[] = [
  field('positionSigmaM', 'Position σ', 'm'),
  field('driftSigmaM', 'Drift σ', 'm'),
  field('driftTimeS', 'Drift time', 's', parsePositive),
  field('velocitySigmaMS', 'Velocity σ', 'm/s'),
];

const BARO: Field<BaroParams>[] = [field('sigmaPa', 'Pressure σ', 'Pa'), field('offsetPa', 'Offset', 'Pa', parseSigned)];

const MAG: Field<MagParams>[] = [
  field('sigmaUt', 'Field σ', 'µT'),
  ...(['x', 'y', 'z'] as const).map(
    (axis): Field<MagParams> => ({
      key: `offset-${axis}`,
      label: `Hard iron ${axis}`,
      unit: 'µT',
      get: (p) => p.offsetUt[axis],
      set: (p, v) => ({ ...p, offsetUt: { ...p.offsetUt, [axis]: v } as Vec3 }),
      parse: parseSigned,
      error: 'Enter a number',
    }),
  ),
];

type Sensors = Pick<QuadScenario, 'gps' | 'baro' | 'mag'>;
type SensorEvent = Extract<QuadEvent, { kind: 'gps' | 'baro' | 'mag' }>;

// Each sensor the run has set apart from the scenario's: as the run has it, and as the scenario has
// it. The run has exactly the scenario's sensors.
function changed(live: LiveQuadSim, { gps, baro, mag }: Sensors): { run: SensorEvent; scenario: SensorEvent }[] {
  const pairs: { run: SensorEvent; scenario: SensorEvent }[] = [];
  if (gps && !sameValues(live.gpsParams, gps.params)) {
    pairs.push({ run: { kind: 'gps', params: live.gpsParams! }, scenario: { kind: 'gps', params: gps.params } });
  }
  if (baro && !sameValues(live.baroParams, baro.params)) {
    pairs.push({ run: { kind: 'baro', params: live.baroParams! }, scenario: { kind: 'baro', params: baro.params } });
  }
  if (mag && !sameValues(live.magParams, mag.params)) {
    pairs.push({ run: { kind: 'mag', params: live.magParams! }, scenario: { kind: 'mag', params: mag.params } });
  }
  return pairs;
}

// Reset keeps the sensors set in the run, as it keeps the IMU; their seeds stay the scenario's. The
// scenario's own schedule plays again, so what it had set by the run's tick is not a change: the sim
// applies a tick's events as it reaches the tick, before the sample taken in it.
export function keepTunedSensors(live: LiveQuadSim, scenario: Sensors, schedule: readonly QuadEventAt[] = []): QuadEventAt[] {
  return changed(live, scheduledSensors(scenario, schedule, live.tick)).map(({ run }) => ({ tick: 0, event: run }));
}

function scheduledSensors({ gps, baro, mag }: Sensors, schedule: readonly QuadEventAt[], reached: number): Sensors {
  const sensors = { gps, baro, mag };
  for (const { tick, event } of schedule) {
    if (tick > reached) continue;
    if (event.kind === 'gps' && sensors.gps) sensors.gps = { ...sensors.gps, params: event.params };
    if (event.kind === 'baro' && sensors.baro) sensors.baro = { ...sensors.baro, params: event.params };
    if (event.kind === 'mag' && sensors.mag) sensors.mag = { ...sensors.mag, params: event.params };
  }
  return sensors;
}

interface SensorProps<P extends { outage: boolean }> {
  name: string;
  fields: readonly Field<P>[];
  params: P;
  disabled: boolean;
  onApply(params: P): void;
}

function Sensor<P extends { outage: boolean }>({ name, fields, params, disabled, onApply }: SensorProps<P>) {
  return (
    <div>
      <FieldGroup legend={name} fields={fields} value={params} disabled={disabled} onApply={onApply} />
      <label className="outage">
        <input type="checkbox" checked={params.outage} disabled={disabled} onChange={(e) => onApply({ ...params, outage: e.target.checked })} />
        {name} outage
      </label>
    </div>
  );
}

export interface SensorPanelProps {
  live: LiveQuadSim;
  scenario: Sensors;
  // Reset then plays the recording again rather than keeping the sensors.
  replaying?: boolean;
}

// The navigation sensors the scenario has, each in the unit its datasheet quotes.
export function SensorPanel({ live, scenario, replaying = false }: SensorPanelProps) {
  const { gpsParams, baroParams, magParams, done } = live;
  const restore = changed(live, scenario).map((pair) => pair.scenario);

  // apply() throws once the run is over, and a blur or a click can still land after the last tick.
  const apply = (event: QuadEvent) => {
    try {
      live.apply(event);
    } catch {
      // The run ended after the last render; the next one disables the controls and says so.
    }
  };

  return (
    <div className="tuning">
      <div className="gain-sets">
        <div className="gain-groups">
          {gpsParams && <Sensor name="GPS" fields={GPS} params={gpsParams} disabled={done} onApply={(params) => apply({ kind: 'gps', params })} />}
          {baroParams && (
            <Sensor name="Barometer" fields={BARO} params={baroParams} disabled={done} onApply={(params) => apply({ kind: 'baro', params })} />
          )}
          {magParams && (
            <Sensor name="Magnetometer" fields={MAG} params={magParams} disabled={done} onApply={(params) => apply({ kind: 'mag', params })} />
          )}
        </div>
        <div className="presets">
          <button type="button" className="restore-gains" disabled={done || restore.length === 0} onClick={() => restore.forEach(apply)}>
            Scenario sensors
          </button>
        </div>
        <p className="tuning-hint">
          {done
            ? `The run has ended; ${replaying ? 'Reset replays the recorded sensors too.' : 'Reset starts over with these sensors.'}`
            : 'Enter, leaving a field or an outage sets the sensor from the next controller tick. An outage stops its readings, and the core coasts without them. The noise seeds stay the scenario’s.'}
        </p>
      </div>
    </div>
  );
}
