import { describe, expect, it } from 'vitest';

import { BINARY_ANGLE_RAD, geodeticFromNed, nedFromGeodetic, radiiOfCurvature, toBinaryAngle, type Geodetic } from '@dronelab/physics';

import { attitudeAngle, compareRuns, type Column, type FlagBit, type RunColumns } from '../src/index';

const DT = 0.002;

type Values = (number | undefined)[];

function run(spec: { dt?: number; ticks: number[]; timeS?: number[]; columns: Record<string, Values | Column>; origin?: Geodetic }): RunColumns {
  const dt = spec.dt ?? DT;
  const columns = new Map<string, Column>();
  for (const [path, c] of Object.entries(spec.columns)) columns.set(path, Array.isArray(c) ? { values: c } : c);
  return { controlDtS: dt, ticks: spec.ticks, timeS: spec.timeS ?? spec.ticks.map((t) => t * dt), columns, origin: spec.origin };
}

const range = (n: number, from = 0) => Array.from({ length: n }, (_, i) => from + i);

function field(a: RunColumns, b: RunColumns, path: string) {
  const found = compareRuns(a, b).fields.find((f) => f.path === path);
  if (!found) throw new Error(`no field ${path}`);
  return found;
}

describe('compareRuns metrics', () => {
  const a = run({ ticks: range(4), columns: { 'output.collective': [0, 1, 2, 3] } });
  const b = run({ ticks: range(4), columns: { 'output.collective': [0, 1, 5, 7] } });

  it('gives the RMS, the largest difference with its time and the first divergence of known differences', () => {
    const f = field(a, b, 'output.collective');
    expect([...f.difference]).toEqual([0, 0, 3, 4]);
    expect(f.compared).toBe(4);
    // sqrt((9 + 16) / 4); the mean |Δ| would be 1.75.
    expect(f.rms).toBe(2.5);
    expect(f.largest).toEqual({ tick: 3, tS: 3 * DT, value: 4 });
    expect(f.firstDivergence).toEqual({ tick: 2, tS: 2 * DT, a: 2, b: 5 });
  });

  it('measures the largest difference by its size, whatever its sign', () => {
    const f = field(a, run({ ticks: range(4), columns: { 'output.collective': [0, -4, 2, 6] } }), 'output.collective');
    expect([...f.difference]).toEqual([0, -5, 0, 3]);
    expect(f.largest).toEqual({ tick: 1, tS: DT, value: 5 });
  });

  it('gives zeros and no divergence for identical runs', () => {
    const f = field(a, a, 'output.collective');
    expect([...f.difference]).toEqual([0, 0, 0, 0]);
    expect(f.rms).toBe(0);
    expect(f.largest).toEqual({ tick: 0, tS: 0, value: 0 });
    expect(f.firstDivergence).toBeUndefined();
  });

  it('counts two NaNs, two equal infinities, and 0 against −0 as equal', () => {
    const values = [NaN, Infinity, 0, 1];
    const f = field(
      run({ ticks: range(4), columns: { x: values } }),
      run({ ticks: range(4), columns: { x: [NaN, Infinity, -0, 1] } }),
      'x',
    );
    expect([...f.difference]).toEqual([0, 0, 0, 0]);
    expect(f.rms).toBe(0);
    expect(f.firstDivergence).toBeUndefined();
  });

  it('counts a NaN against a number as a divergence that outranks any finite difference', () => {
    const f = field(run({ ticks: range(3), columns: { x: [0, 1, 2] } }), run({ ticks: range(3), columns: { x: [9, NaN, 2] } }), 'x');
    expect(f.firstDivergence).toEqual({ tick: 0, tS: 0, a: 0, b: 9 });
    expect(f.largest?.tick).toBe(1);
    expect(f.largest?.value).toBeNaN();
    expect(f.rms).toBeNaN();
  });

  it('keeps the first of equal largest differences', () => {
    const f = field(run({ ticks: range(3), columns: { x: [0, 0, 0] } }), run({ ticks: range(3), columns: { x: [0, 2, -2] } }), 'x');
    expect(f.largest).toEqual({ tick: 1, tS: DT, value: 2 });
  });

  it('lists a path only one run has, and does not compare it', () => {
    const r = compareRuns(
      run({ ticks: range(2), columns: { both: [1, 2], 'truth.position_m.x': [0, 0] } }),
      run({ ticks: range(2), columns: { both: [1, 2], 'sensors.extra': [3, 4] } }),
    );
    expect(r.fields.map((f) => f.path)).toEqual(['both']);
    expect(r.onlyA).toEqual(['truth.position_m.x']);
    expect(r.onlyB).toEqual(['sensors.extra']);
  });

  it('leaves a row uncompared where either run lacks the value', () => {
    const f = field(run({ ticks: range(3), columns: { x: [1, undefined, 1] } }), run({ ticks: range(3), columns: { x: [1, 5, undefined] } }), 'x');
    expect(f.compared).toBe(1);
    expect([...f.difference]).toEqual([0, NaN, NaN]);
    expect(f.firstDivergence).toBeUndefined();
  });

  it('compares only the paths asked for', () => {
    const r = compareRuns(
      run({ ticks: range(1), columns: { x: [1], y: [1], z: [1] } }),
      run({ ticks: range(1), columns: { x: [1], y: [2] } }),
      ['y', 'z'],
    );
    expect(r.fields.map((f) => f.path)).toEqual(['y']);
    expect(r.onlyA).toEqual(['z']);
  });

  it('lists the fields by path', () => {
    const r = compareRuns(run({ ticks: range(1), columns: { z: [1], a: [1], m: [1] } }), run({ ticks: range(1), columns: { m: [1], z: [1], a: [1] } }));
    expect(r.fields.map((f) => f.path)).toEqual(['a', 'm', 'z']);
  });

  it('derives only what the paths asked for name', () => {
    const columns = { ...quat('output.attitude', [IDENTITY]), ...estimate([{ x: 0, y: 0, z: 0 }]) };
    const a = run({ ticks: range(1), columns });
    expect(compareRuns(a, a, ['output.attitude']).derived.map((d) => d.path)).toEqual(['output.attitude']);
    expect(compareRuns(a, a, ['output.position_m']).derived.map((d) => d.path)).toEqual(['output.position_m']);
    expect(compareRuns(a, a, ['output.attitude.w']).derived).toEqual([]);
  });

  it('has no RMS and no largest difference when nothing is compared', () => {
    const f = field(run({ ticks: range(2), columns: { x: [1, 2] } }), run({ ticks: range(2, 5), columns: { x: [1, 2] } }), 'x');
    expect(f.compared).toBe(0);
    expect(f.rms).toBeUndefined();
    expect(f.largest).toBeUndefined();
  });
});

describe('compareRuns alignment', () => {
  it('aligns by tick when the nominal dt is the same, whatever the times say', () => {
    const a = run({ ticks: range(5), columns: { x: [0, 1, 2, 3, 4] } });
    // B's clock runs late, as a real log's may.
    const b = run({ ticks: range(5, 2), timeS: range(5, 2).map((t) => t * DT + 0.5), columns: { x: [2, 3, 4, 5, 6] } });
    const r = compareRuns(a, b);
    expect(r.alignment).toBe('tick');
    expect([...r.ticks]).toEqual([2, 3, 4]);
    expect(r.fields[0]!.compared).toBe(3);
    expect(r.fields[0]!.firstDivergence).toBeUndefined();
  });

  it('skips ticks either run lacks', () => {
    const a = run({ ticks: [0, 1, 2, 4, 5], columns: { x: [0, 1, 2, 4, 5] } });
    const b = run({ ticks: [0, 2, 3, 4, 6], columns: { x: [0, 2, 3, 4, 6] } });
    const r = compareRuns(a, b);
    expect([...r.ticks]).toEqual([0, 2, 4]);
    expect(r.fields[0]!.firstDivergence).toBeUndefined();
  });

  describe('with another dt', () => {
    // As a log holds time: whole µs.
    const timed = (dt: number, ticks: number[], x: number[]) => run({ dt, ticks, timeS: ticks.map((t) => Math.round(t * dt * 1e6) / 1e6), columns: { x } });
    // B ticks every 3 ms and steps at its tick 3, 9 ms in: between A's ticks 4 (8 ms) and 5 (10 ms).
    const a = timed(DT, range(10), range(10).map(() => 0));
    const b = timed(0.003, range(7), [0, 0, 0, 1, 1, 1, 1]);
    const r = compareRuns(a, b);
    const f = r.fields[0]!;

    it('holds B onto A’s ticks, so a step in B shows at A’s next tick, never before', () => {
      expect(r.alignment).toBe('time');
      expect([...f.difference]).toEqual([0, 0, 0, 0, 0, 1, 1, 1, 1, 1]);
      expect(f.firstDivergence).toEqual({ tick: 5, tS: 0.01, a: 0, b: 1 });
    });

    it('shows a step in B at an A tick of the same time', () => {
      // B's tick 4 is at 12 ms, A's tick 6.
      const step = compareRuns(a, timed(0.003, range(7), [0, 0, 0, 0, 1, 1, 1])).fields[0]!;
      expect(step.firstDivergence?.tick).toBe(6);
    });

    it('compares nothing against an empty run', () => {
      const r = compareRuns(a, timed(0.003, [], []));
      expect([...r.ticks]).toEqual([]);
      expect(r.fields[0]!.compared).toBe(0);
    });

    it('counts only the overlap', () => {
      // B covers 0 to 18 ms; A runs to 18 ms, but not before B's first row.
      const late = compareRuns(a, timed(0.003, range(5, 2), [0, 0, 0, 0, 0]));
      expect([...late.ticks]).toEqual([3, 4, 5, 6, 7, 8, 9]);
      const short = compareRuns(a, timed(0.003, range(3), [0, 0, 0]));
      expect([...short.ticks]).toEqual([0, 1, 2, 3]);
    });

    it('holds a B row for its own tick only, so lost B ticks are not filled', () => {
      expect(f.compared).toBe(10);
      // B has only its ticks 0, 1 and 6: 0 to 6 ms and 18 to 21 ms.
      const lossy = compareRuns(a, timed(0.003, [0, 1, 6], [0, 0, 1]));
      expect([...lossy.ticks]).toEqual([0, 1, 2, 9]);
      expect([...lossy.fields[0]!.difference]).toEqual([0, 0, 0, 1]);
      expect(lossy.fields[0]!.compared).toBe(4);
    });

    it('ends a B row’s hold exactly one B step after it', () => {
      // A every 1 ms; B every 3 ms, without its ticks 1 and 3, so its tick 0 covers 0 to 3 ms and not
      // 3 ms itself. The nominal dts are f32, as a log holds them, which puts 3 ms a hair short of B's
      // step, and 9 ms − 6 ms is a hair short of 3 ms in seconds.
      const fine = timed(Math.fround(0.001), range(13), range(13).map(() => 0));
      const r = compareRuns(fine, timed(Math.fround(0.003), [0, 2, 4], [0, 0, 0]));
      expect([...r.ticks]).toEqual([0, 1, 2, 6, 7, 8, 12]);
    });
  });
});

describe('compareRuns flags', () => {
  const SET: FlagBit[] = [
    { name: 'FAILSAFE', mask: 1 },
    { name: 'UNALIGNED', mask: 2 },
    { name: 'NO_HEADING', mask: 4 },
    { name: 'NO_POSITION', mask: 16 },
  ];
  const flags = (values: Values, set = SET): Column => ({ values, flags: set });

  it('gives the first tick they differ, and the bits that differ, by name', () => {
    const r = compareRuns(
      run({ ticks: range(4), columns: { 'output.flags': flags([2, 2, 1 | 4, 0]) } }),
      run({ ticks: range(4), columns: { 'output.flags': flags([2, 2, 1 | 16, 0]) } }),
    );
    expect(r.fields).toEqual([]);
    expect(r.flags).toEqual([
      { path: 'output.flags', compared: 4, differing: 1, first: { tick: 2, tS: 2 * DT, a: 5, b: 17, bits: ['NO_HEADING', 'NO_POSITION'] }, onlyA: [], onlyB: [] },
    ]);
  });

  it('gives the first of several differing ticks, and counts them all', () => {
    const f = compareRuns(run({ ticks: range(4), columns: { f: flags([0, 1, 0, 1]) } }), run({ ticks: range(4), columns: { f: flags([0, 2, 2, 1]) } })).flags[0]!;
    expect(f.differing).toBe(2);
    expect(f.first).toEqual({ tick: 1, tS: DT, a: 1, b: 2, bits: ['FAILSAFE', 'UNALIGNED'] });
  });

  it('leaves a tick uncompared where either run lacks the flags', () => {
    const f = compareRuns(run({ ticks: range(3), columns: { f: flags([1, undefined, 1]) } }), run({ ticks: range(3), columns: { f: flags([1, 1, undefined]) } })).flags[0]!;
    expect(f.compared).toBe(1);
    expect(f.differing).toBe(0);
  });

  it('has no difference for runs with the same flags', () => {
    const f = compareRuns(run({ ticks: range(2), columns: { f: flags([3, 5]) } }), run({ ticks: range(2), columns: { f: flags([3, 5]) } })).flags[0]!;
    expect(f.differing).toBe(0);
    expect(f.first).toBeUndefined();
  });

  it('matches bits by name across sets that number them differently', () => {
    const renumbered: FlagBit[] = [
      { name: 'UNALIGNED', mask: 1 },
      { name: 'FAILSAFE', mask: 2 },
      { name: 'NO_HEADING', mask: 4 },
      { name: 'NO_ALTITUDE', mask: 8 },
    ];
    const f = compareRuns(
      run({ ticks: range(3), columns: { f: flags([1, 2, 16]) } }),
      run({ ticks: range(3), columns: { f: flags([2, 1, 8], renumbered) } }),
    ).flags[0]!;
    expect(f.differing).toBe(0);
    expect(f.onlyA).toEqual(['NO_POSITION']);
    expect(f.onlyB).toEqual(['NO_ALTITUDE']);
  });

  it('compares a bit neither set names where it stands', () => {
    const f = compareRuns(run({ ticks: range(2), columns: { f: flags([0, 0]) } }), run({ ticks: range(2), columns: { f: flags([0, 2 ** 5 + 2 ** 31]) } })).flags[0]!;
    expect(f.first?.bits).toEqual(['bit 5', 'bit 31']);
  });

  it('compares as flags when only one run’s column names the set', () => {
    const r = compareRuns(run({ ticks: range(1), columns: { f: flags([4]) } }), run({ ticks: range(1), columns: { f: [4] } }));
    expect(r.fields).toEqual([]);
    expect(r.flags[0]!.differing).toBe(0);
    expect(r.flags[0]!.onlyA).toEqual(['FAILSAFE', 'UNALIGNED', 'NO_HEADING', 'NO_POSITION']);
  });
});

const quat = (path: string, q: { w: number; x: number; y: number; z: number }[]) => ({
  [`${path}.w`]: q.map((v) => v.w),
  [`${path}.x`]: q.map((v) => v.x),
  [`${path}.y`]: q.map((v) => v.y),
  [`${path}.z`]: q.map((v) => v.z),
});
const vec = (path: string, p: { x: number; y: number; z: number }[]) => ({
  [`${path}.x`]: p.map((v) => v.x),
  [`${path}.y`]: p.map((v) => v.y),
  [`${path}.z`]: p.map((v) => v.z),
});
const IDENTITY = { w: 1, x: 0, y: 0, z: 0 };
const about = (axis: 'x' | 'y' | 'z', rad: number) => ({ ...{ w: Math.cos(rad / 2), x: 0, y: 0, z: 0 }, [axis]: Math.sin(rad / 2) });

function derived(a: RunColumns, b: RunColumns, path: string) {
  const found = compareRuns(a, b).derived.find((d) => d.path === path);
  if (!found) throw new Error(`no derived ${path}`);
  return found;
}

describe('compareRuns attitude', () => {
  it('reads a 90° yaw apart as π/2', () => {
    const d = derived(
      run({ ticks: range(2), columns: quat('output.attitude', [IDENTITY, about('x', 0.3)]) }),
      run({ ticks: range(2), columns: quat('output.attitude', [about('z', Math.PI / 2), about('x', 0.3)]) }),
      'output.attitude',
    );
    expect(d.kind).toBe('attitude');
    expect(d.value[0]).toBeCloseTo(Math.PI / 2, 12);
    expect(d.value[1]).toBeCloseTo(0, 12);
    expect(d.firstDivergence?.tick).toBe(0);
    expect(d.largest?.value).toBeCloseTo(Math.PI / 2, 12);
  });

  it('reads q against −q as 0', () => {
    const q = about('y', 1.1);
    const minus = { w: -q.w, x: -q.x, y: -q.y, z: -q.z };
    expect(attitudeAngle(q, minus)).toBe(0);
  });

  it('measures the rotation between two attitudes, not from level', () => {
    expect(attitudeAngle(about('x', 0.5), about('x', 0.8))).toBeCloseTo(0.3, 12);
    // Yaw then roll against yaw alone: the roll, whatever the yaw.
    const yaw = about('z', 1);
    const roll = about('x', 0.2);
    const yawThenRoll = {
      w: yaw.w * roll.w - yaw.z * roll.z,
      x: yaw.w * roll.x - yaw.z * roll.z,
      y: yaw.z * roll.x,
      z: yaw.z * roll.w + yaw.w * roll.z,
    };
    expect(attitudeAngle(yaw, yawThenRoll)).toBeCloseTo(0.2, 12);
    expect(attitudeAngle(yawThenRoll, yaw)).toBeCloseTo(0.2, 12);
  });

  it('keeps a tiny angle that acos(|w|) would round to 0', () => {
    expect(attitudeAngle(IDENTITY, about('x', 1e-8)) / 1e-8).toBeCloseTo(1, 9);
    expect(attitudeAngle(about('z', 2), about('z', 2 + 1e-9)) / 1e-9).toBeCloseTo(1, 4);
  });

  it('leaves a row uncompared where a component is missing', () => {
    const columns = quat('output.attitude', [IDENTITY, IDENTITY]);
    const d = derived(
      run({ ticks: range(2), columns: { ...columns, 'output.attitude.y': [0, undefined] } }),
      run({ ticks: range(2), columns: quat('output.attitude', [about('x', 0.1), about('x', 0.2)]) }),
      'output.attitude',
    );
    expect(d.compared).toBe(1);
    expect(d.value[1]).toBeNaN();
  });

  it('derives the truth attitude too, when both runs have it', () => {
    const r = compareRuns(
      run({ ticks: range(1), columns: quat('truth.attitude', [IDENTITY]) }),
      run({ ticks: range(1), columns: quat('truth.attitude', [about('x', 0.25)]) }),
    );
    expect(r.derived.map((d) => d.path)).toEqual(['truth.attitude']);
    expect(r.derived[0]!.value[0]).toBeCloseTo(0.25, 12);
  });
});

// About 50.06° N, 19.94° E.
const ORIGIN: Geodetic = { latitudeRad: 0.8737, longitudeRad: 0.348, altitudeM: 220 };
const HOME_BAM = { lat: toBinaryAngle(ORIGIN.latitudeRad), lon: toBinaryAngle(ORIGIN.longitudeRad) };
const HOME: Geodetic = { latitudeRad: HOME_BAM.lat * BINARY_ANGLE_RAD, longitudeRad: HOME_BAM.lon * BINARY_ANGLE_RAD, altitudeM: 0 };

function estimate(positions: { x: number; y: number; z: number }[], home: { lat: number; lon: number }[] | { lat: number; lon: number } = HOME_BAM) {
  const homes = Array.isArray(home) ? home : positions.map(() => home);
  return {
    ...vec('output.position_m', positions),
    'output.home_latitude_bam': homes.map((h) => h.lat),
    'output.home_longitude_bam': homes.map((h) => h.lon),
  };
}

describe('compareRuns distance', () => {
  it('reads positions 3 m north and 4 m east apart as 5 m, and a difference in down not at all', () => {
    const d = derived(
      run({ ticks: range(2), columns: estimate([{ x: 1, y: 1, z: -2 }, { x: 0, y: 0, z: 0 }]) }),
      run({ ticks: range(2), columns: estimate([{ x: 4, y: 5, z: -30 }, { x: 0, y: 0, z: 7 }]) }),
      'output.position_m',
    );
    expect(d.kind).toBe('horizontal distance');
    expect([...d.value]).toEqual([5, 0]);
    expect(d.firstDivergence).toEqual({ tick: 0, tS: 0, value: 5 });
  });

  it('gives the first row the positions differ at', () => {
    const d = derived(
      run({ ticks: range(3), columns: estimate([{ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0 }]) }),
      run({ ticks: range(3), columns: estimate([{ x: 0, y: 0, z: 0 }, { x: 2, y: 0, z: 0 }, { x: 7, y: 0, z: 0 }]) }),
      'output.position_m',
    );
    expect(d.firstDivergence).toEqual({ tick: 1, tS: DT, value: 2 });
    expect(d.largest).toEqual({ tick: 2, tS: 2 * DT, value: 7 });
  });

  it('takes a home on the equator or the prime meridian as a home', () => {
    for (const home of [{ lat: 0, lon: HOME_BAM.lon }, { lat: HOME_BAM.lat, lon: 0 }]) {
      const d = derived(
        run({ ticks: range(1), columns: estimate([{ x: 0, y: 0, z: 0 }], home) }),
        run({ ticks: range(1), columns: estimate([{ x: 0, y: 1, z: 0 }], home) }),
        'output.position_m',
      );
      expect(d.compared).toBe(1);
    }
  });

  it('measures across two homes', () => {
    const { northM } = radiiOfCurvature(HOME.latitudeRad);
    const north = { lat: toBinaryAngle(HOME.latitudeRad + 30 / northM), lon: HOME_BAM.lon };
    // B's home is 30 m north of A's, and B is 30 m south of it: they are in the same place.
    const d = derived(
      run({ ticks: range(1), columns: estimate([{ x: 0, y: 4, z: 0 }]) }),
      run({ ticks: range(1), columns: estimate([{ x: -30, y: 4, z: 0 }], north) }),
      'output.position_m',
    );
    // The home is a binary angle, about 9.3 mm a step.
    expect(d.value[0]).toBeLessThan(0.01);
  });

  it('leaves rows uncompared until both runs have a home', () => {
    const d = derived(
      run({ ticks: range(3), columns: estimate([{ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0 }], [{ lat: 0, lon: 0 }, HOME_BAM, HOME_BAM]) }),
      run({ ticks: range(3), columns: estimate([{ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }], [HOME_BAM, { lat: 0, lon: 0 }, HOME_BAM]) }),
      'output.position_m',
    );
    expect(d.compared).toBe(1);
    expect([...d.value]).toEqual([NaN, NaN, 1]);
  });

  it('takes the home of each row', () => {
    const moved = { lat: HOME_BAM.lat, lon: toBinaryAngle(HOME.longitudeRad + 50 / (radiiOfCurvature(HOME.latitudeRad).eastM * Math.cos(HOME.latitudeRad))) };
    const d = derived(
      run({ ticks: range(2), columns: estimate([{ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0 }]) }),
      run({ ticks: range(2), columns: estimate([{ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0 }], [HOME_BAM, moved]) }),
      'output.position_m',
    );
    expect(d.value[0]).toBe(0);
    expect(d.value[1]).toBeCloseTo(50, 1);
  });

  it('measures truth from each run’s origin, and in the local frame when neither has one', () => {
    const shifted = geodeticFromNed(ORIGIN, { x: 0, y: 10, z: 0 });
    const placedBoth = derived(
      run({ ticks: range(1), origin: ORIGIN, columns: vec('truth.position_m', [{ x: 0, y: 10, z: 0 }]) }),
      run({ ticks: range(1), origin: shifted, columns: vec('truth.position_m', [{ x: 3, y: 4, z: 0 }]) }),
      'truth.position_m',
    );
    const expected = nedFromGeodetic(ORIGIN, geodeticFromNed(shifted, { x: 3, y: 4, z: 0 }));
    expect(placedBoth.value[0]).toBeCloseTo(Math.hypot(expected.x, expected.y - 10), 9);
    expect(placedBoth.value[0]).toBeCloseTo(5, 3);
    const local = derived(
      run({ ticks: range(1), columns: vec('truth.position_m', [{ x: 0, y: 0, z: 0 }]) }),
      run({ ticks: range(1), columns: vec('truth.position_m', [{ x: 3, y: 4, z: 1 }]) }),
      'truth.position_m',
    );
    expect(local.value[0]).toBe(5);
  });

  it('measures no truth distance between a placed run and a local one', () => {
    const r = compareRuns(
      run({ ticks: range(1), origin: ORIGIN, columns: vec('truth.position_m', [{ x: 0, y: 0, z: 0 }]) }),
      run({ ticks: range(1), columns: vec('truth.position_m', [{ x: 3, y: 4, z: 0 }]) }),
    );
    expect(r.derived).toEqual([]);
  });
});

describe('compareRuns tracks', () => {
  const truthAndEstimate = (truth: { x: number; y: number; z: number }[], est: { x: number; y: number; z: number }[]) => ({
    ...vec('truth.position_m', truth),
    ...estimate(est),
  });

  it('gives truth for both when both have truth', () => {
    const t = compareRuns(
      run({ ticks: range(2), origin: ORIGIN, columns: truthAndEstimate([{ x: 0, y: 0, z: 0 }, { x: 10, y: 0, z: 0 }], [{ x: 99, y: 0, z: 0 }, { x: 99, y: 0, z: 0 }]) }),
      run({ ticks: range(3), origin: ORIGIN, columns: truthAndEstimate([{ x: 0, y: 5, z: 0 }, { x: 0, y: 6, z: 0 }, { x: 0, y: 7, z: 0 }], range(3).map(() => ({ x: 99, y: 0, z: 0 }))) }),
    ).tracks;
    expect(t.kind).toBe('truth');
    expect(t.a).toHaveLength(2);
    expect(t.b).toHaveLength(3);
    const north = geodeticFromNed(ORIGIN, { x: 10, y: 0, z: 0 });
    expect(t.a[1]).toEqual({ tick: 1, tS: DT, latitudeRad: north.latitudeRad, longitudeRad: north.longitudeRad });
    const east = geodeticFromNed(ORIGIN, { x: 0, y: 7, z: 0 });
    expect(t.b[2]).toEqual({ tick: 2, tS: 2 * DT, latitudeRad: east.latitudeRad, longitudeRad: east.longitudeRad });
  });

  it('gives estimates for both, placed from home, when either lacks truth', () => {
    const t = compareRuns(
      run({ ticks: range(2), origin: ORIGIN, columns: truthAndEstimate([{ x: 0, y: 0, z: 0 }, { x: 0, y: 0, z: 0 }], [{ x: 1, y: 2, z: 0 }, { x: 3, y: 4, z: 0 }]) }),
      run({ ticks: range(2), columns: estimate([{ x: 0, y: 0, z: 0 }, { x: 5, y: 6, z: 0 }], [{ lat: 0, lon: 0 }, HOME_BAM]) }),
    ).tracks;
    expect(t.kind).toBe('estimate');
    const at = (p: { x: number; y: number; z: number }) => {
      const g = geodeticFromNed(HOME, p);
      return { latitudeRad: g.latitudeRad, longitudeRad: g.longitudeRad };
    };
    expect(t.a).toEqual([
      { tick: 0, tS: 0, ...at({ x: 1, y: 2, z: 0 }) },
      { tick: 1, tS: DT, ...at({ x: 3, y: 4, z: 0 }) },
    ]);
    // Nothing before home.
    expect(t.b).toEqual([{ tick: 1, tS: DT, ...at({ x: 5, y: 6, z: 0 }) }]);
  });

  it('gives estimates when either run’s truth has no origin to place it', () => {
    const placed = run({ ticks: range(1), origin: ORIGIN, columns: truthAndEstimate([{ x: 0, y: 0, z: 0 }], [{ x: 1, y: 0, z: 0 }]) });
    const local = run({ ticks: range(1), columns: truthAndEstimate([{ x: 0, y: 0, z: 0 }], [{ x: 2, y: 0, z: 0 }]) });
    for (const [a, b] of [
      [placed, local],
      [local, placed],
    ] as const) {
      const t = compareRuns(a, b).tracks;
      expect(t.kind).toBe('estimate');
      expect(t.a).toHaveLength(1);
      expect(t.b).toHaveLength(1);
    }
  });

  it('gives empty estimate tracks for runs with nothing to place', () => {
    const t = compareRuns(run({ ticks: range(1), columns: { x: [1] } }), run({ ticks: range(1), columns: { x: [1] } })).tracks;
    expect(t).toEqual({ kind: 'estimate', a: [], b: [] });
  });
});
