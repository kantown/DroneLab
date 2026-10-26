import { fromBinaryAngle, geodeticFromNed, nedFromGeodetic, type Geodetic, type Vec3 } from '@dronelab/physics';

export interface FlagBit {
  name: string;
  mask: number;
}

export interface Column {
  // One a row; undefined where the log lacks the field at that tick.
  values: ArrayLike<number | undefined>;
  // The field holds this flag set, so it compares as bits, by name.
  flags?: readonly FlagBit[];
}

export interface RunColumns {
  // Nominal.
  controlDtS: number;
  // One row a tick, in ascending order.
  ticks: ArrayLike<number>;
  timeS: ArrayLike<number>;
  // By field path, as `output.position_m.x`.
  columns: ReadonlyMap<string, Column>;
  // What the truth positions are measured from; absent when the log has none.
  origin?: Geodetic;
}

// The fields the derived differences and the tracks read.
export const ESTIMATE_ATTITUDE = 'output.attitude';
export const ESTIMATE_POSITION = 'output.position_m';
export const HOME_LATITUDE = 'output.home_latitude_bam';
export const HOME_LONGITUDE = 'output.home_longitude_bam';
export const TRUTH_ATTITUDE = 'truth.attitude';
export const TRUTH_POSITION = 'truth.position_m';

export interface At {
  tick: number;
  tS: number;
}

export interface Largest extends At {
  value: number;
}

export interface Divergence extends At {
  a: number;
  b: number;
}

export interface FieldComparison {
  path: string;
  // B − A on each aligned row; NaN where the row is not compared.
  difference: Float64Array;
  compared: number;
  // Undefined when no row is compared.
  rms?: number;
  // The largest |B − A|.
  largest?: Largest;
  firstDivergence?: Divergence;
}

export interface DerivedComparison {
  // The quaternion or the position the value derives from.
  path: string;
  kind: 'attitude' | 'horizontal distance';
  // Rad or m on each aligned row; NaN where the row is not compared.
  value: Float64Array;
  compared: number;
  rms?: number;
  largest?: Largest;
  // The first row where they differ at all.
  firstDivergence?: Largest;
}

export interface FlagComparison {
  path: string;
  compared: number;
  // Rows where any compared bit differs.
  differing: number;
  first?: Divergence & { bits: string[] };
  // Bits only one run's set names, not compared.
  onlyA: string[];
  onlyB: string[];
}

export interface TrackPoint extends At {
  latitudeRad: number;
  longitudeRad: number;
}

export interface Tracks {
  kind: 'truth' | 'estimate';
  a: TrackPoint[];
  b: TrackPoint[];
}

export interface RunComparison {
  alignment: 'tick' | 'time';
  // A's rows in the overlap, the ones every series runs over.
  ticks: Float64Array;
  timeS: Float64Array;
  fields: FieldComparison[];
  flags: FlagComparison[];
  derived: DerivedComparison[];
  // Paths only one run has, not compared.
  onlyA: string[];
  onlyB: string[];
  tracks: Tracks;
}

interface Pairs {
  a: number[];
  b: number[];
}

// By tick when the nominal dt is the same. Otherwise B is held onto A's ticks: outputs hold between
// ticks, and interpolating would invent values.
function align(a: RunColumns, b: RunColumns): Pairs {
  const pairs: Pairs = { a: [], b: [] };
  if (b.ticks.length === 0) return pairs;
  let j = 0;
  if (a.controlDtS === b.controlDtS) {
    for (let i = 0; i < a.ticks.length; i++) {
      const tick = a.ticks[i]!;
      while (j < b.ticks.length && b.ticks[j]! < tick) j++;
      if (j < b.ticks.length && b.ticks[j] === tick) {
        pairs.a.push(i);
        pairs.b.push(j);
      }
    }
    return pairs;
  }
  const first = b.timeS[0]!;
  const last = b.timeS[b.timeS.length - 1]!;
  // In whole µs, as a log holds time, so a sum of seconds cannot round across the bound.
  const holdUs = Math.round(b.controlDtS * 1e6);
  for (let i = 0; i < a.timeS.length; i++) {
    const t = a.timeS[i]!;
    if (t < first || t > last) continue;
    while (j + 1 < b.timeS.length && b.timeS[j + 1]! <= t) j++;
    // A B row holds for its own tick only, so a lost B tick is left uncompared, not filled from the one before.
    if (Math.round((t - b.timeS[j]!) * 1e6) >= holdUs) continue;
    pairs.a.push(i);
    pairs.b.push(j);
  }
  return pairs;
}

// Two NaNs are the same value, and so are 0 and −0.
const same = (a: number, b: number) => a === b || (a !== a && b !== b);

class Tally {
  compared = 0;
  private sumSq = 0;
  largest: Largest | undefined;

  add(at: At, d: number) {
    this.compared++;
    this.sumSq += d * d;
    const m = Math.abs(d);
    // A NaN difference outranks any number, as the one that cannot be measured.
    if (!this.largest || m > this.largest.value || (m !== m && this.largest.value === this.largest.value)) {
      this.largest = { ...at, value: m };
    }
  }

  get rms() {
    return this.compared === 0 ? undefined : Math.sqrt(this.sumSq / this.compared);
  }
}

function compareField(path: string, a: Column, b: Column, pairs: Pairs, rowAt: (k: number) => At): FieldComparison {
  const difference = new Float64Array(pairs.a.length).fill(NaN);
  const tally = new Tally();
  let firstDivergence: Divergence | undefined;
  for (let k = 0; k < pairs.a.length; k++) {
    const va = a.values[pairs.a[k]!];
    const vb = b.values[pairs.b[k]!];
    if (va === undefined || vb === undefined) continue;
    const d = same(va, vb) ? 0 : vb - va;
    difference[k] = d;
    tally.add(rowAt(k), d);
    if (!firstDivergence && !same(va, vb)) firstDivergence = { ...rowAt(k), a: va, b: vb };
  }
  return { path, difference, compared: tally.compared, rms: tally.rms, largest: tally.largest, firstDivergence };
}

const bitName = (bit: number) => `bit ${bit}`;

function compareFlags(path: string, a: Column, b: Column, pairs: Pairs, rowAt: (k: number) => At): FlagComparison {
  const setA = a.flags ?? [];
  const setB = b.flags ?? [];
  const masksB = new Map(setB.map((f) => [f.name, f.mask]));
  const namesA = new Set(setA.map((f) => f.name));
  const shared = setA.filter((f) => masksB.has(f.name)).map((f) => ({ name: f.name, a: f.mask, b: masksB.get(f.name)! }));
  // A bit neither set names compares where it stands.
  const named = [...setA, ...setB].reduce((bits, f) => bits | f.mask, 0);
  for (let bit = 0; bit < 32; bit++) {
    const mask = 2 ** bit;
    if ((named & mask) === 0) shared.push({ name: bitName(bit), a: mask, b: mask });
  }
  let differing = 0;
  let compared = 0;
  let first: FlagComparison['first'];
  for (let k = 0; k < pairs.a.length; k++) {
    const va = a.values[pairs.a[k]!];
    const vb = b.values[pairs.b[k]!];
    if (va === undefined || vb === undefined) continue;
    compared++;
    const bits = shared.filter((s) => ((va & s.a) !== 0) !== ((vb & s.b) !== 0)).map((s) => s.name);
    if (bits.length === 0) continue;
    differing++;
    first ??= { ...rowAt(k), a: va, b: vb, bits };
  }
  return {
    path,
    compared,
    differing,
    first,
    onlyA: setA.filter((f) => !masksB.has(f.name)).map((f) => f.name),
    onlyB: setB.filter((f) => !namesA.has(f.name)).map((f) => f.name),
  };
}

const QUAT = ['w', 'x', 'y', 'z'] as const;
const VEC = ['x', 'y', 'z'] as const;

function reader<K extends string>(run: RunColumns, path: string, keys: readonly K[]) {
  const columns = keys.map((key) => run.columns.get(`${path}.${key}`));
  if (columns.some((c) => c === undefined)) return undefined;
  return (row: number): Record<K, number> | undefined => {
    const out = {} as Record<K, number>;
    for (let i = 0; i < keys.length; i++) {
      const v = columns[i]!.values[row];
      if (v === undefined) return undefined;
      out[keys[i]!] = v;
    }
    return out;
  };
}

type Quat = Record<(typeof QUAT)[number], number>;

// The angle of q_a* ⊗ q_b: 2·atan2(|vec|, |w|), so q and −q read 0, and small angles keep their
// precision where acos(|w|) would round them to 0.
export function attitudeAngle(qa: Quat, qb: Quat): number {
  const w = qa.w * qb.w + qa.x * qb.x + qa.y * qb.y + qa.z * qb.z;
  const x = qa.w * qb.x - qb.w * qa.x - (qa.y * qb.z - qa.z * qb.y);
  const y = qa.w * qb.y - qb.w * qa.y - (qa.z * qb.x - qa.x * qb.z);
  const z = qa.w * qb.z - qb.w * qa.z - (qa.x * qb.y - qa.y * qb.x);
  return 2 * Math.atan2(Math.hypot(x, y, z), Math.abs(w));
}

// Where a run's position on a row is measured from, or undefined when it cannot be placed.
type Reference = (row: number) => Geodetic | undefined;

function homeReference(run: RunColumns): Reference | undefined {
  const latitude = run.columns.get(HOME_LATITUDE);
  const longitude = run.columns.get(HOME_LONGITUDE);
  if (!latitude || !longitude) return undefined;
  return (row) => {
    const lat = latitude.values[row];
    const lon = longitude.values[row];
    // The core reports home as zero until it has one.
    if (lat === undefined || lon === undefined || (lat === 0 && lon === 0)) return undefined;
    return { latitudeRad: fromBinaryAngle(lat), longitudeRad: fromBinaryAngle(lon), altitudeM: 0 };
  };
}

interface Placed {
  position: (row: number) => Vec3 | undefined;
  // Undefined for truth without an origin: a sim's local frame.
  reference: Reference | undefined;
}

function placed(run: RunColumns, kind: Tracks['kind']): Placed | undefined {
  if (kind === 'truth') {
    const position = reader(run, TRUTH_POSITION, VEC);
    const { origin } = run;
    return position && { position, reference: origin && (() => origin) };
  }
  const position = reader(run, ESTIMATE_POSITION, VEC);
  const reference = homeReference(run);
  return position && reference && { position, reference };
}

const sameGeodetic = (p: Geodetic, q: Geodetic) => p.latitudeRad === q.latitudeRad && p.longitudeRad === q.longitudeRad;

function horizontalDistance(path: string, a: Placed, b: Placed, pairs: Pairs, rowAt: (k: number) => At): DerivedComparison | undefined {
  // One placed and one in a local frame have nothing to measure between them.
  if ((a.reference === undefined) !== (b.reference === undefined)) return undefined;
  return derive(path, 'horizontal distance', pairs, rowAt, (ra, rb) => {
    const pa = a.position(ra);
    let pb = b.position(rb);
    if (!pa || !pb) return undefined;
    if (a.reference && b.reference) {
      const refA = a.reference(ra);
      const refB = b.reference(rb);
      if (!refA || !refB) return undefined;
      if (!sameGeodetic(refA, refB)) pb = nedFromGeodetic(refA, geodeticFromNed(refB, pb));
    }
    return Math.hypot(pb.x - pa.x, pb.y - pa.y);
  });
}

function derive(
  path: string,
  kind: DerivedComparison['kind'],
  pairs: Pairs,
  rowAt: (k: number) => At,
  valueAt: (rowA: number, rowB: number) => number | undefined,
): DerivedComparison {
  const value = new Float64Array(pairs.a.length).fill(NaN);
  const tally = new Tally();
  let firstDivergence: Largest | undefined;
  for (let k = 0; k < pairs.a.length; k++) {
    const v = valueAt(pairs.a[k]!, pairs.b[k]!);
    if (v === undefined) continue;
    value[k] = v;
    tally.add(rowAt(k), v);
    if (!firstDivergence && v !== 0) firstDivergence = { ...rowAt(k), value: v };
  }
  return { path, kind, value, compared: tally.compared, rms: tally.rms, largest: tally.largest, firstDivergence };
}

function track(run: RunColumns, place: Placed): TrackPoint[] {
  const points: TrackPoint[] = [];
  for (let row = 0; row < run.ticks.length; row++) {
    const position = place.position(row);
    const reference = place.reference?.(row);
    if (!position || !reference) continue;
    const { latitudeRad, longitudeRad } = geodeticFromNed(reference, position);
    points.push({ tick: run.ticks[row]!, tS: run.timeS[row]!, latitudeRad, longitudeRad });
  }
  return points;
}

// Truth for both when both have truth to place, so the two tracks are always the same kind.
function tracks(a: RunColumns, b: RunColumns): Tracks {
  const truthA = a.origin && placed(a, 'truth');
  const truthB = b.origin && placed(b, 'truth');
  if (truthA && truthB) return { kind: 'truth', a: track(a, truthA), b: track(b, truthB) };
  const estimateA = placed(a, 'estimate');
  const estimateB = placed(b, 'estimate');
  return { kind: 'estimate', a: estimateA ? track(a, estimateA) : [], b: estimateB ? track(b, estimateB) : [] };
}

// `paths` limits the fields, and the derived values by their source's path; all of them when absent.
export function compareRuns(a: RunColumns, b: RunColumns, paths?: readonly string[]): RunComparison {
  const pairs = align(a, b);
  const ticks = Float64Array.from(pairs.a, (i) => a.ticks[i]!);
  const timeS = Float64Array.from(pairs.a, (i) => a.timeS[i]!);
  const rowAt = (k: number): At => ({ tick: ticks[k]!, tS: timeS[k]! });
  const wanted = (path: string) => paths === undefined || paths.includes(path);

  const fields: FieldComparison[] = [];
  const flags: FlagComparison[] = [];
  const onlyA: string[] = [];
  const onlyB: string[] = [];
  const all = [...new Set([...a.columns.keys(), ...b.columns.keys()])].filter(wanted).sort();
  for (const path of all) {
    const ca = a.columns.get(path);
    const cb = b.columns.get(path);
    if (!cb) onlyA.push(path);
    else if (!ca) onlyB.push(path);
    else if (ca.flags || cb.flags) flags.push(compareFlags(path, ca, cb, pairs, rowAt));
    else fields.push(compareField(path, ca, cb, pairs, rowAt));
  }

  const derived: DerivedComparison[] = [];
  for (const path of [ESTIMATE_ATTITUDE, TRUTH_ATTITUDE].filter(wanted)) {
    const qa = reader(a, path, QUAT);
    const qb = reader(b, path, QUAT);
    if (!qa || !qb) continue;
    derived.push(
      derive(path, 'attitude', pairs, rowAt, (ra, rb) => {
        const p = qa(ra);
        const q = qb(rb);
        return p && q && attitudeAngle(p, q);
      }),
    );
  }
  for (const [path, kind] of [
    [ESTIMATE_POSITION, 'estimate'],
    [TRUTH_POSITION, 'truth'],
  ] as const) {
    if (!wanted(path)) continue;
    const pa = placed(a, kind);
    const pb = placed(b, kind);
    const distance = pa && pb && horizontalDistance(path, pa, pb, pairs, rowAt);
    if (distance) derived.push(distance);
  }

  return { alignment: a.controlDtS === b.controlDtS ? 'tick' : 'time', ticks, timeS, fields, flags, derived, onlyA, onlyB, tracks: tracks(a, b) };
}
