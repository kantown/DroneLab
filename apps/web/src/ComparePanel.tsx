import { BINARY_ANGLE_RAD } from '@dronelab/physics';
import type { At, DerivedComparison, FieldComparison, RunComparison } from '@dronelab/telemetry';
import { useId, useMemo, useState } from 'react';

import type { TickClock } from './tickClock';
import { TimeChartView, useWidth, type TimeSeries } from './TimeChart';
import './compare.css';

const DEG = 180 / Math.PI;
const HEIGHT = 180;

// By the unit suffix of the field's name, the last segment that has one: `output.position_m.x` is in
// metres. Angles in degrees, in the UI only (MUST 3).
const UNITS: readonly (readonly [RegExp, string, number])[] = [
  [/_rad_s$/, '°/s', DEG],
  [/_rad$/, '°', DEG],
  [/_bam$/, '°', BINARY_ANGLE_RAD * DEG],
  [/_m_s2$/, 'm/s²', 1],
  [/_m_s$/, 'm/s', 1],
  [/_m$/, 'm', 1],
  [/_pa$/, 'Pa', 1],
  [/_ut$/, 'µT', 1],
  [/_n$/, 'N', 1],
  [/_s$/, 's', 1],
];

export function unitOf(path: string): { unit: string; scale: number } {
  for (const segment of path.split('.').reverse()) {
    const known = UNITS.find(([suffix]) => suffix.test(segment));
    if (known) return { unit: known[1], scale: known[2] };
  }
  return { unit: '', scale: 1 };
}

export const formatMetric = (value: number) => (value === 0 ? '0' : value.toPrecision(4));
const formatTime = (tS: number) => `t = ${tS.toFixed(3)} s`;

const DERIVED_LABEL: Record<DerivedComparison['kind'], string> = { attitude: 'Attitude difference', 'horizontal distance': 'Horizontal distance' };
const derivedUnit = (kind: DerivedComparison['kind']) => (kind === 'attitude' ? { unit: '°', scale: DEG } : { unit: 'm', scale: 1 });
// Truth paths start `truth.`; the rest are the core's.
const sideOf = (path: string) => (path.startsWith('truth.') ? 'Truth' : 'Estimate');

interface Row {
  key: string;
  label: string;
  unit: string;
  compared: number;
  rms?: number;
  largest?: { value: number; tS: number };
  first?: At & { text?: string };
}

// compareRuns' times are the log's; the page's count from A's start, as A's ticks are on its clock.
function rows(comparison: RunComparison, clock: TickClock): Row[] {
  const at = ({ tick }: At): At => ({ tick, tS: clock.timeS(tick) });
  const derived = comparison.derived.map((d): Row => {
    const { unit, scale } = derivedUnit(d.kind);
    return {
      key: `${d.kind} ${d.path}`,
      label: `${DERIVED_LABEL[d.kind]} (${d.path})`,
      unit,
      compared: d.compared,
      ...(d.rms !== undefined && { rms: d.rms * scale }),
      ...(d.largest && { largest: { ...at(d.largest), value: d.largest.value * scale } }),
      ...(d.firstDivergence && { first: at(d.firstDivergence) }),
    };
  });
  const fields = comparison.fields.map((f): Row => {
    const { unit, scale } = unitOf(f.path);
    return {
      key: f.path,
      label: f.path,
      unit,
      compared: f.compared,
      ...(f.rms !== undefined && { rms: f.rms * scale }),
      ...(f.largest && { largest: { ...at(f.largest), value: f.largest.value * scale } }),
      ...(f.firstDivergence && { first: at(f.firstDivergence) }),
    };
  });
  const flags = comparison.flags.map(
    (f): Row => ({
      key: f.path,
      label: f.path,
      unit: '',
      compared: f.compared,
      ...(f.first && { first: { ...at(f.first), text: `bits ${f.first.bits.join(', ')}` } }),
    }),
  );
  // What diverges first leads, the rest after it in the comparison's order.
  const others = [...fields, ...flags];
  const diverged = others.filter((row) => row.first).sort((p, q) => p.first!.tick - q.first!.tick);
  return [...derived, ...diverged, ...others.filter((row) => !row.first)];
}

export interface ComparePanelProps {
  name: string;
  // Null while A cannot be compared yet: a live run still flying.
  comparison: RunComparison | null;
  durationS: number;
  controlDtS: number;
  // A's: where its ticks are on the page's time axis.
  clock: TickClock;
  hoverS: number | null;
  onHover(tS: number | null): void;
  // At A's tick, its time the page's.
  onSeek(at: At): void;
}

interface DiffSample {
  tS: number;
  k: number;
}

export function ComparePanel({ name, comparison, ...rest }: ComparePanelProps) {
  if (!comparison) return <p className="subtitle">B is {name}. The comparison is drawn once the run has finished.</p>;
  return <Comparison name={name} comparison={comparison} {...rest} />;
}

function Comparison({ name, comparison, durationS, controlDtS, clock, hoverS, onHover, onSeek }: Omit<ComparePanelProps, 'comparison'> & { comparison: RunComparison }) {
  const { width, measure } = useWidth();
  const table = useMemo(() => rows(comparison, clock), [comparison, clock]);
  const samples = useMemo(() => Array.from(comparison.ticks, (tick, k): DiffSample => ({ tS: clock.timeS(tick), k })), [comparison, clock]);
  const diverged = comparison.fields.filter((f) => f.firstDivergence).length + comparison.flags.filter((f) => f.first).length;
  const n = comparison.ticks.length;
  const fieldPaths = comparison.fields.map((f) => f.path);
  const [picked, setPicked] = useState<string | null>(null);
  // The field that diverges first, as the table leads with it, until another is picked.
  const field = useMemo(() => {
    const earliest = comparison.fields.filter((f) => f.firstDivergence).sort((p, q) => p.firstDivergence!.tick - q.firstDivergence!.tick)[0];
    return comparison.fields.find((f) => f.path === picked) ?? earliest ?? comparison.fields[0];
  }, [comparison, picked]);
  const selectId = useId();

  // Stable while the comparison and the field are, so a plot does not rebuild its paths on a hover.
  const charts = useMemo(() => diffCharts(comparison, field), [comparison, field]);

  return (
    <div className="compare">
      <p className="subtitle">
        B is {name}.{' '}
        {n === 0
          ? 'A and B do not overlap, so nothing is compared.'
          : `${n} ticks compared, ${comparison.alignment === 'tick' ? 'aligned by tick' : 'by time, B held onto A’s ticks'}, from ${formatTime(samples[0]!.tS)} to ${samples[n - 1]!.tS.toFixed(3)} s. `}
        {n > 0 &&
          (diverged === 0
            ? 'No differences: every field both runs have is the same in A and B.'
            : `${diverged} of ${comparison.fields.length + comparison.flags.length} fields differ.`)}
      </p>
      {(comparison.onlyA.length > 0 || comparison.onlyB.length > 0) && (
        <p className="tool-hint">
          {comparison.onlyA.length > 0 && `Only A has ${comparison.onlyA.join(', ')}. `}
          {comparison.onlyB.length > 0 && `Only B has ${comparison.onlyB.join(', ')}.`}
        </p>
      )}
      {n > 0 && (
        <div className="quad-grid">
          {charts.map((chart, i) => (
            <div key={chart.title} className="quad-panel">
              <p className="pid-caption">
                {chart.title}
                {chart.unit && ` in ${chart.unit}`}
              </p>
              <p className="tool-hint">
                {chart.field && (
                  <>
                    <label htmlFor={selectId}>Field </label>
                    <select id={selectId} value={field!.path} onChange={(e) => setPicked(e.target.value)}>
                      {fieldPaths.map((path) => (
                        <option key={path} value={path}>
                          {path}
                        </option>
                      ))}
                    </select>
                  </>
                )}
              </p>
              <ul className="legend pid-legend">
                {chart.series.map((line) => (
                  <li key={line.key}>
                    <span className={`key series-${line.key}`} />
                    {line.label}
                  </li>
                ))}
              </ul>
              <div ref={i === 0 ? measure : undefined} className="plot quad-plot">
                {width > 0 && (
                  <DiffChart
                    samples={samples}
                    series={chart.series}
                    label={`${chart.title} over ${durationS} s${chart.unit ? `, in ${chart.unit}` : ''}`}
                    unit={chart.unit}
                    durationS={durationS}
                    controlDtS={controlDtS}
                    width={width}
                    hoverS={hoverS}
                    onHover={onHover}
                  />
                )}
              </div>
            </div>
          ))}
        </div>
      )}
      <div className="compare-table">
        <table>
          <caption>Each field both runs have, B against A: what diverges first leads</caption>
          <thead>
            <tr>
              <th>Field</th>
              <th>Ticks</th>
              <th>RMS of B − A</th>
              <th>Largest |B − A|</th>
              <th>First divergence</th>
            </tr>
          </thead>
          <tbody>
            {table.map((row) => (
              <tr key={row.key} className={row.first ? 'diverged' : undefined}>
                <th scope="row">{row.label}</th>
                <td>{row.compared}</td>
                <td>{row.rms === undefined ? '–' : `${formatMetric(row.rms)}${row.unit && ` ${row.unit}`}`}</td>
                <td>{row.largest ? `${formatMetric(row.largest.value)}${row.unit && ` ${row.unit}`} at ${formatTime(row.largest.tS)}` : '–'}</td>
                <td>
                  {row.first ? (
                    <button type="button" className="link-button" onClick={() => onSeek(row.first!)} aria-label={`Seek to the first divergence of ${row.label}`}>
                      {formatTime(row.first.tS)}
                      {row.first.text && `, ${row.first.text}`}
                    </button>
                  ) : (
                    'none'
                  )}
                </td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </div>
  );
}

interface DiffChartSpec {
  title: string;
  unit: string;
  series: readonly TimeSeries<DiffSample>[];
  // The one whose field is picked.
  field?: true;
}

function diffCharts(comparison: RunComparison, field: FieldComparison | undefined): DiffChartSpec[] {
  const charts = (['attitude', 'horizontal distance'] as const).flatMap((kind): DiffChartSpec[] => {
    const lines = comparison.derived.filter((d) => d.kind === kind);
    if (lines.length === 0) return [];
    const { unit, scale } = derivedUnit(kind);
    const series = lines.map((d): TimeSeries<DiffSample> => ({
      key: d.path.startsWith('truth.') ? 'quad-true' : 'quad-estimate',
      label: sideOf(d.path),
      value: (s) => d.value[s.k]! * scale,
    }));
    return [{ title: DERIVED_LABEL[kind], unit, series }];
  });
  if (!field) return charts;
  const { unit, scale } = unitOf(field.path);
  return [...charts, { title: `${field.path}, B − A`, unit, field: true, series: [{ key: 'quad-x', label: 'B − A', value: (s) => field.difference[s.k]! * scale }] }];
}

function DiffChart({
  label,
  unit,
  ...rest
}: {
  samples: readonly DiffSample[];
  series: readonly TimeSeries<DiffSample>[];
  label: string;
  unit: string;
  durationS: number;
  controlDtS: number;
  width: number;
  hoverS: number | null;
  onHover(tS: number | null): void;
}) {
  return (
    <TimeChartView
      {...rest}
      markers={[]}
      height={HEIGHT}
      label={`${label}. Arrow keys move the readout.`}
      format={(v) => `${formatMetric(v)}${unit && ` ${unit}`}`}
    />
  );
}
