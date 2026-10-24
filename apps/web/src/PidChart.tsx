import type { PidOutput } from '@dronelab/flight-wasm';
import type { AxisEventAt, AxisSample } from '@dronelab/scenarios';
import { useCallback, useMemo, useState, type KeyboardEvent, type PointerEvent } from 'react';

import { crosshairKey, everyNth, formatSigned, linePath, linearScale, nearestIndex, niceTicks } from './chart';
import './pid.css';

const HEIGHT = 200;
// The roll chart's margins, so the two plots put the same t at the same x.
const MARGIN = { top: 12, right: 16, bottom: 32, left: 48 };
const KEY_STEP_S = 0.1;
const TABLE_EVERY_S = 0.1;

const TERMS: readonly { key: keyof Omit<PidOutput, 'out'>; label: string }[] = [
  { key: 'p', label: 'P' },
  { key: 'i', label: 'I' },
  { key: 'd', label: 'D' },
];

export interface PidChartProps {
  samples: readonly AxisSample[];
  events: readonly AxisEventAt[];
  durationS: number;
  controlDtS: number;
}

export function PidChart(props: PidChartProps) {
  const [width, setWidth] = useState(0);
  const [hoverS, setHoverS] = useState<number | null>(null);

  const measure = useCallback((el: HTMLDivElement | null) => {
    if (!el) return;
    const observer = new ResizeObserver(([entry]) => setWidth(entry?.contentRect.width ?? 0));
    observer.observe(el);
    return () => observer.disconnect();
  }, []);

  return (
    <>
      <p className="pid-caption">
        Roll PID terms in controller output units: the throttle fraction added to the left motor and taken from the
        right
      </p>
      <ul className="legend pid-legend">
        {TERMS.map((t) => (
          <li key={t.key}>
            <span className={`key series-${t.key}`} />
            {t.label}
          </li>
        ))}
        <li>
          <span className="key gain-change" />
          Gain change
        </li>
      </ul>
      <div ref={measure} className="plot pid-plot">
        {width > 0 && <PidChartView {...props} width={width} hoverS={hoverS} onHover={setHoverS} />}
      </div>
    </>
  );
}

export interface PidChartViewProps extends PidChartProps {
  width: number;
  // The pointer's time rather than a sample index, so a readout under a still pointer follows the run
  // as it grows.
  hoverS: number | null;
  onHover(tS: number | null): void;
}

export function PidChartView({ samples, events, durationS, controlDtS, width, hoverS, onHover }: PidChartViewProps) {
  const geometry = useMemo(() => {
    const times = samples.map((s) => s.tS);
    // A float32 overflow in the core turns a term infinite; leaving it out keeps the rest of the chart.
    // A loop, not Math.min(...values): a long run has more values than a call takes arguments.
    let lo = 0;
    let hi = 0;
    for (const s of samples) {
      for (const t of TERMS) {
        const v = s.output.rollPid[t.key];
        if (!Number.isFinite(v)) continue;
        lo = Math.min(lo, v);
        hi = Math.max(hi, v);
      }
    }
    // A floor on the padding keeps an all-zero run (or no samples yet) from collapsing the axis.
    const pad = Math.max(0.1 * (hi - lo), 0.01);
    const x = linearScale([0, durationS], [MARGIN.left, width - MARGIN.right]);
    const y = linearScale([lo - pad, hi + pad], [HEIGHT - MARGIN.bottom, MARGIN.top]);
    return {
      times,
      x,
      y,
      xTicks: niceTicks(0, durationS, Math.max(2, Math.floor(width / 90))),
      yTicks: niceTicks(lo - pad, hi + pad, 5),
      lines: TERMS.map((t) => ({ ...t, d: linePath(samples.map((s) => [x(s.tS), y(s.output.rollPid[t.key])])) })),
    };
  }, [samples, durationS, width]);

  const gainTicks = useMemo(
    () => [...new Set(events.filter((e) => e.event.kind === 'params').map((e) => e.tick))],
    [events],
  );

  const { times, x, y } = geometry;
  const keyStep = Math.max(1, Math.round(KEY_STEP_S / controlDtS));
  const hoverIndex = useMemo(() => (hoverS === null ? null : nearestIndex(times, hoverS)), [times, hoverS]);
  const hovered = hoverIndex === null ? undefined : samples[hoverIndex];

  const onPointerMove = (e: PointerEvent<SVGSVGElement>) => {
    const left = e.currentTarget.getBoundingClientRect().left;
    onHover(x.invert(e.clientX - left));
  };
  const onKeyDown = (e: KeyboardEvent<SVGSVGElement>) => {
    const next = crosshairKey(e.key, hoverIndex, samples.length, keyStep);
    if (next === undefined) return;
    e.preventDefault();
    onHover(next === null ? null : (samples[next]?.tS ?? null));
  };

  return (
    <>
      <svg
        width={width}
        height={HEIGHT}
        role="img"
        aria-label={`P, I and D terms of the roll controller over ${durationS} s, in controller output units, with ${gainTicks.length} gain ${gainTicks.length === 1 ? 'change' : 'changes'} marked. Arrow keys move the readout.`}
        tabIndex={0}
        onPointerMove={onPointerMove}
        onPointerLeave={() => onHover(null)}
        onKeyDown={onKeyDown}
        onBlur={() => onHover(null)}
      >
        {geometry.yTicks.map((v) => (
          <g key={`y${v}`}>
            <line className="grid" x1={MARGIN.left} x2={width - MARGIN.right} y1={y(v)} y2={y(v)} />
            <text className="tick" x={MARGIN.left - 8} y={y(v)} dy="0.32em" textAnchor="end">
              {v}
            </text>
          </g>
        ))}
        <line className="axis" x1={MARGIN.left} x2={width - MARGIN.right} y1={HEIGHT - MARGIN.bottom} y2={HEIGHT - MARGIN.bottom} />
        {geometry.xTicks.map((t) => (
          <text key={`x${t}`} className="tick" x={x(t)} y={HEIGHT - MARGIN.bottom + 20} textAnchor="middle">
            {t} s
          </text>
        ))}

        {gainTicks.map((tick) => (
          <line
            key={`gain${tick}`}
            className="gain-change-marker"
            x1={x(tick * controlDtS)}
            x2={x(tick * controlDtS)}
            y1={MARGIN.top}
            y2={HEIGHT - MARGIN.bottom}
          />
        ))}

        {geometry.lines.map((l) => (
          <path key={l.key} className={`line series-${l.key}`} d={l.d} />
        ))}

        {hovered && (
          <g className="crosshair">
            <line x1={x(hovered.tS)} x2={x(hovered.tS)} y1={MARGIN.top} y2={HEIGHT - MARGIN.bottom} />
            {TERMS.map((t) => (
              <circle key={t.key} className={`dot series-${t.key}`} cx={x(hovered.tS)} cy={y(hovered.output.rollPid[t.key])} r={4} />
            ))}
          </g>
        )}
      </svg>

      {hovered && (
        <div
          className="tooltip"
          role="status"
          style={
            x(hovered.tS) > width / 2
              ? { right: width - x(hovered.tS) + 12, top: MARGIN.top }
              : { left: x(hovered.tS) + 12, top: MARGIN.top }
          }
        >
          <div className="tooltip-time">t = {hovered.tS.toFixed(3)} s</div>
          {TERMS.map((t) => (
            <div key={t.key} className="tooltip-row">
              <span className={`key series-${t.key}`} />
              <strong>{formatSigned(hovered.output.rollPid[t.key], 3)}</strong> {t.label}
            </div>
          ))}
        </div>
      )}
    </>
  );
}

export function PidTable({ samples, controlDtS }: { samples: readonly AxisSample[]; controlDtS: number }) {
  return (
    <details>
      <summary>P, I, D table (every {TABLE_EVERY_S} s)</summary>
      <table>
        <thead>
          <tr>
            <th>t (s)</th>
            {TERMS.map((t) => (
              <th key={t.key}>{t.label}</th>
            ))}
          </tr>
        </thead>
        <tbody>
          {everyNth(samples, Math.round(TABLE_EVERY_S / controlDtS)).map((row) => (
            <tr key={row.tS}>
              <td>{row.tS.toFixed(1)}</td>
              {TERMS.map((t) => (
                <td key={t.key}>{formatSigned(row.output.rollPid[t.key], 3)}</td>
              ))}
            </tr>
          ))}
        </tbody>
      </table>
    </details>
  );
}
