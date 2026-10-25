import type { AxisSampleBase } from '@dronelab/scenarios';
import { useCallback, useMemo, useState, type KeyboardEvent, type PointerEvent } from 'react';

import { crosshairKey, linePath, linearScale, nearestIndex, niceTicks } from './chart';

interface Timed {
  tS: number;
}

// The roll chart's margins, so every plot puts the same t at the same x.
const MARGIN = { top: 12, right: 16, bottom: 32, left: 48 };
const KEY_STEP_S = 0.1;

// For a chart whose width follows its container.
export function useWidth() {
  const [width, setWidth] = useState(0);
  const measure = useCallback((el: HTMLDivElement | null) => {
    if (!el) return;
    const observer = new ResizeObserver(([entry]) => setWidth(entry?.contentRect.width ?? 0));
    observer.observe(el);
    return () => observer.disconnect();
  }, []);
  return { width, measure };
}

export interface TimeSeries<S extends Timed = AxisSampleBase> {
  // Styled by the class series-<key>.
  key: string;
  label: string;
  // In the unit the chart shows; NaN where the series has no value, which leaves a gap.
  value(sample: S): number;
}

// A vertical line at a controller tick.
export interface Marker {
  tick: number;
  className: string;
}

// Shaded from fromS to the end of the run, between min and max, in the chart's unit.
export interface Band {
  fromS: number;
  min: number;
  max: number;
  label: string;
}

export interface TimeChartViewProps<S extends Timed> {
  samples: readonly S[];
  // Stable across renders (a module constant), or the paths are rebuilt every render.
  series: readonly TimeSeries<S>[];
  markers: readonly Marker[];
  band?: Band;
  durationS: number;
  controlDtS: number;
  width: number;
  height: number;
  label: string;
  format(value: number): string;
  // The pointer's time rather than a sample index, so a readout under a still pointer follows the run
  // as it grows.
  hoverS: number | null;
  onHover(tS: number | null): void;
}

// Line chart over the run's time axis, with 0 always on the y axis, a crosshair and a readout.
export function TimeChartView<S extends Timed>(props: TimeChartViewProps<S>) {
  const { samples, series, markers, band, durationS, controlDtS, width, height, label, format, hoverS, onHover } = props;
  const geometry = useMemo(() => {
    const times = samples.map((s) => s.tS);
    // A float32 overflow in the core can turn a value infinite; leaving it out keeps the rest of the
    // chart. A loop, not Math.min(...values): a long run has more values than a call takes arguments.
    let lo = Math.min(0, band?.min ?? 0);
    let hi = Math.max(0, band?.max ?? 0);
    for (const s of samples) {
      for (const line of series) {
        const v = line.value(s);
        if (!Number.isFinite(v)) continue;
        lo = Math.min(lo, v);
        hi = Math.max(hi, v);
      }
    }
    // A floor on the padding keeps an all-zero run (or no samples yet) from collapsing the axis.
    const pad = Math.max(0.1 * (hi - lo), 0.01);
    const x = linearScale([0, durationS], [MARGIN.left, width - MARGIN.right]);
    const y = linearScale([lo - pad, hi + pad], [height - MARGIN.bottom, MARGIN.top]);
    return {
      times,
      x,
      y,
      xTicks: niceTicks(0, durationS, Math.max(2, Math.floor(width / 90))),
      yTicks: niceTicks(lo - pad, hi + pad, 5),
      lines: series.map((line) => ({ key: line.key, d: linePath(samples.map((s) => [x(s.tS), y(line.value(s))])) })),
    };
  }, [samples, series, band?.min, band?.max, durationS, width, height]);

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
        height={height}
        role="img"
        aria-label={label}
        tabIndex={0}
        onPointerMove={onPointerMove}
        onPointerLeave={() => onHover(null)}
        onKeyDown={onKeyDown}
        onBlur={() => onHover(null)}
      >
        {band && (
          <>
            <rect
              className="band"
              x={x(band.fromS)}
              width={x(durationS) - x(band.fromS)}
              y={y(band.max)}
              height={y(band.min) - y(band.max)}
            />
            <text className="band-label" x={x(band.fromS) + 6} y={y(band.max) - 6}>
              {band.label}
            </text>
          </>
        )}

        {geometry.yTicks.map((v) => (
          <g key={`y${v}`}>
            <line className="grid" x1={MARGIN.left} x2={width - MARGIN.right} y1={y(v)} y2={y(v)} />
            <text className="tick" x={MARGIN.left - 8} y={y(v)} dy="0.32em" textAnchor="end">
              {v}
            </text>
          </g>
        ))}
        <line className="axis" x1={MARGIN.left} x2={width - MARGIN.right} y1={height - MARGIN.bottom} y2={height - MARGIN.bottom} />
        {geometry.xTicks.map((t) => (
          <text key={`x${t}`} className="tick" x={x(t)} y={height - MARGIN.bottom + 20} textAnchor="middle">
            {t} s
          </text>
        ))}

        {markers.map(({ tick, className }) => (
          <line
            key={`${className}${tick}`}
            className={className}
            x1={x(tick * controlDtS)}
            x2={x(tick * controlDtS)}
            y1={MARGIN.top}
            y2={height - MARGIN.bottom}
          />
        ))}

        {geometry.lines.map((l) => (
          <path key={l.key} className={`line series-${l.key}`} d={l.d} />
        ))}

        {hovered && (
          <g className="crosshair">
            <line x1={x(hovered.tS)} x2={x(hovered.tS)} y1={MARGIN.top} y2={height - MARGIN.bottom} />
            {series.map((line) => {
              const v = line.value(hovered);
              return (
                Number.isFinite(v) && <circle key={line.key} className={`dot series-${line.key}`} cx={x(hovered.tS)} cy={y(v)} r={4} />
              );
            })}
          </g>
        )}
      </svg>

      {hovered && (
        <div
          className="tooltip"
          role="status"
          // Capped at the room on its side, so on a narrow plot a row wraps rather than spilling past
          // the edge of the page.
          style={
            x(hovered.tS) > width / 2
              ? { right: width - x(hovered.tS) + 12, top: MARGIN.top, maxWidth: x(hovered.tS) - 12 }
              : { left: x(hovered.tS) + 12, top: MARGIN.top, maxWidth: width - x(hovered.tS) - 12 }
          }
        >
          <div className="tooltip-time">t = {hovered.tS.toFixed(3)} s</div>
          {series.map((line) => {
            const v = line.value(hovered);
            return (
              <div key={line.key} className="tooltip-row">
                <span className={`key series-${line.key}`} />
                <strong>{Number.isFinite(v) ? format(v) : '–'}</strong> {line.label}
              </div>
            );
          })}
        </div>
      )}
    </>
  );
}
