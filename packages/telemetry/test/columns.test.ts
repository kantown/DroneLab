import { LOG_FLAG_ORIGIN, MESSAGE_TYPE_FLIGHT_OUTPUT, type LogStart } from '@dronelab/protocol';
import { fromBinaryAngle } from '@dronelab/physics';
import { describe, expect, it } from 'vitest';

import { ESTIMATE_ATTITUDE, ESTIMATE_POSITION, OWN_DESCRIPTION, TRUTH_ATTITUDE, TRUTH_POSITION, compareRuns, leaves, readLog, type LogModel, type TickView } from '../src';
import { logStart, rearranged, simLog } from './logs';

function model(bytes: Uint8Array): LogModel {
  const result = readLog(bytes);
  if (!result.ok) throw new Error(result.reason);
  return result.model;
}

const camelCase = (snake: string) => snake.replace(/_([a-z0-9])/g, (_, c: string) => c.toUpperCase());

// The value a generated readX gave the TickView for a schema path.
function viewed(tick: TickView, path: string): number | undefined {
  let value: unknown = tick;
  for (const key of path.split('.').map(camelCase)) value = (value as Record<string, unknown> | undefined)?.[key];
  return value as number | undefined;
}

const paths = (struct: string, prefix = '') => leaves(OWN_DESCRIPTION, struct, prefix).map((leaf) => leaf.path);

describe('LogModel columns', () => {
  const log = model(simLog({ ticks: 30, targetChanges: [9] }));

  it('are the schema field paths of the input, target, output and truth', () => {
    expect([...log.columns.columns.keys()]).toEqual([
      ...paths('TickInput').filter((p) => p !== 'tick'),
      ...paths('ControlTarget', 'target.'),
      ...paths('TickOutput').filter((p) => p !== 'tick'),
      ...paths('SimTruth', 'truth.').filter((p) => p !== 'truth.tick'),
    ]);
    for (const path of ['dt_s', 'sensors.gyro_rad_s.x', 'target.roll_rad', 'output.position_m.x', 'output.home_latitude_bam', 'truth.attitude.w']) expect(log.columns.columns.has(path)).toBe(true);
  });

  it('read by offset what the generated readX read, on every row', () => {
    for (const [path, column] of log.columns.columns) {
      expect(column.values.length, path).toBe(log.tickCount);
      expect(Array.from({ length: log.tickCount }, (_, i) => column.values[i]), path).toEqual(Array.from({ length: log.tickCount }, (_, i) => viewed(log.tick(i), path)));
    }
  });

  it('come from structs the description has', () => {
    expect(() => leaves(OWN_DESCRIPTION, 'NoSuchStruct')).toThrow('the description has no struct NoSuchStruct');
  });

  it('name the flag set a field holds', () => {
    const bits = (set: string) => Object.entries(OWN_DESCRIPTION.flagSets[set]!).map(([name, bit]) => ({ name, mask: 2 ** bit }));
    expect(log.columns.columns.get('output.flags')!.flags).toEqual(bits('FlightFlags'));
    expect(log.columns.columns.get('sensors.fresh')!.flags).toEqual(bits('SensorFresh'));
    expect(log.columns.columns.get('truth.flags')!.flags).toEqual(bits('SimTruthFlags'));
    expect(log.columns.columns.get('output.position_m.x')!.flags).toBeUndefined();
  });

  it('carry the ticks, their times, the nominal dt and the origin', () => {
    const { ticks, timeS, controlDtS, origin } = log.columns;
    expect(Array.from(ticks)).toEqual(Array.from({ length: 30 }, (_, i) => i));
    expect(Array.from(timeS)).toEqual(Array.from({ length: 30 }, (_, i) => (i * 2000) / 1e6));
    expect(controlDtS).toBe(logStart().controlDtS);
    expect(origin).toEqual({ latitudeRad: fromBinaryAngle(logStart().originLatitudeBam), longitudeRad: fromBinaryAngle(logStart().originLongitudeBam), altitudeM: logStart().originAltitudeM });
    const start: LogStart = logStart({ flags: 0 });
    expect(model(simLog({ ticks: 3, start })).columns.origin).toBeUndefined();
  });

  it('leave the rows a log lacks undefined, and have no truth columns for a log without truth', () => {
    const lost = model(rearranged(simLog({ ticks: 10 }), (fs) => fs.filter((f) => f !== fs.filter(({ type }) => type === MESSAGE_TYPE_FLIGHT_OUTPUT)[3])));
    const row = lost.columns.columns.get('output.motor_front_left')!.values;
    expect(Array.from({ length: 10 }, (_, i) => row[i] === undefined)).toEqual(Array.from({ length: 10 }, (_, i) => lost.tick(i).output === undefined));
    expect(Array.from({ length: 10 }, (_, i) => row[i] === undefined).filter(Boolean).length).toBe(1);
    expect(row.length).toBe(10);
    expect(lost.columns.columns.get('sensors.pressure_pa')!.values).toBeInstanceOf(Float32Array);
    expect(lost.columns.columns.get('output.home_latitude_bam')!.values).not.toBeInstanceOf(Float32Array);
    expect([...model(simLog({ ticks: 3, truth: false })).columns.columns.keys()].some((p) => p.startsWith('truth.'))).toBe(false);
  });

  it('give compareRuns the derived values and both tracks of two logs', () => {
    const a = model(simLog({ ticks: 40 }));
    const b = model(simLog({ ticks: 40, outputSeed: 2 }));
    const comparison = compareRuns(a.columns, b.columns);
    expect(comparison.alignment).toBe('tick');
    expect(comparison.derived.map((d) => [d.path, d.kind, d.compared])).toEqual([
      [ESTIMATE_ATTITUDE, 'attitude', 40],
      [TRUTH_ATTITUDE, 'attitude', 40],
      [ESTIMATE_POSITION, 'horizontal distance', 40],
      [TRUTH_POSITION, 'horizontal distance', 40],
    ]);
    expect(comparison.derived[0]!.firstDivergence).toBeDefined();
    expect(comparison.derived[1]!.firstDivergence).toBeUndefined();
    expect(comparison.tracks.kind).toBe('truth');
    expect([comparison.tracks.a.length, comparison.tracks.b.length]).toEqual([40, 40]);
    expect(comparison.flags.map((f) => f.path)).toEqual(['output.flags', 'sensors.fresh', 'truth.flags']);
    expect(comparison.onlyA).toEqual([]);

    const untruthed = compareRuns(model(simLog({ ticks: 20, truth: false })).columns, model(simLog({ ticks: 20, truth: false, start: logStart({ flags: LOG_FLAG_ORIGIN }) })).columns);
    expect(untruthed.tracks.kind).toBe('estimate');
    expect([untruthed.tracks.a.length, untruthed.tracks.b.length]).toEqual([20, 20]);
  });
});
