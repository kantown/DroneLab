import type { AxisSampleBase } from '@dronelab/scenarios';
import { useCallback, useMemo, useRef, useState, type KeyboardEvent, type PointerEvent } from 'react';

import { crosshairKey, extendPaths, extendValues, linearScale, nearestIndex, niceTicks, roundedDomain, type SeriesPaths, type SeriesValues } from './chart';

interface Timed {
  tS: number;
}

// The roll chart's margins, so every plot puts the same t at the same x.
const MARGIN = { top: 12, right: 16, bottom: 32, left: 48 };
const KEY_STEP_S = 0.1;
const Y_TICKS = 5;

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
  // For an angle wrapped into one turn: the line breaks where it wraps.
  period?: number;
}

// A vertical line at a controller tick.
export interface Marker {
  tick: number;
  className: string;
  // Where a log has the tick, which need not be tick · controlDtS from its start.
  timeS?: number;
}

// Shaded from fromS to the end of the run, between min and max, in the chart's unit.
export interface Band {
  fromS: number;
  min: number;
  max: number;
  label: string;
}

// A second run drawn dashed over the first, on the same time axis.
export interface TimeChartB<S extends Timed> {
  samples: readonly S[];
  // Stable, as `series` is; those of the first run's that the second has.
  series: readonly TimeSeries<S>[];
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
  b?: TimeChartB<S>;
}

// Line chart over the run's time axis, with 0 always on the y axis, a crosshair and a readout.
export function TimeChartView<S extends Timed>(props: TimeChartViewProps<S>) {
  const { samples, series, markers, band, durationS, controlDtS, width, height, label, format, hoverS, onHover, b } = props;
  // Caches, not state: each is checked against what it was built from before it is extended, so one
  // left ahead by a render React threw away only costs a rebuild. Late in a run the extremes hold, so a
  // frame costs its new samples alone.
  const valueCache = useRef<SeriesValues<S, TimeSeries<S>> | null>(null);
  const data = useMemo(() => (valueCache.current = extendValues(valueCache.current, samples, series)), [samples, series]);
  const dataB = useMemo(() => b && extendValues(null, b.samples, b.series), [b]);
  const [yMin, yMax] = roundedDomain(Math.min(0, band?.min ?? 0, data.lo, dataB?.lo ?? 0), Math.max(0, band?.max ?? 0, data.hi, dataB?.hi ?? 0));

  const scales = useMemo(
    () => ({
      x: linearScale([0, durationS], [MARGIN.left, width - MARGIN.right]),
      y: linearScale([yMin, yMax], [height - MARGIN.bottom, MARGIN.top]),
      xTicks: niceTicks(0, durationS, Math.max(2, Math.floor(width / 90))),
      yTicks: niceTicks(yMin, yMax, Y_TICKS),
    }),
    [yMin, yMax, durationS, width, height],
  );
  const { x, y } = scales;

  const pathCache = useRef<SeriesPaths | null>(null);
  const lines = useMemo(() => {
    pathCache.current = extendPaths(
      pathCache.current,
      data,
      x,
      y,
      series.map((line) => line.period),
    );
    return series.map((line, k) => ({ key: line.key, d: pathCache.current?.d[k] ?? '' }));
  }, [data, series, x, y]);
  const linesB = useMemo(() => {
    if (!b || !dataB) return [];
    const { d } = extendPaths(
      null,
      dataB,
      x,
      y,
      b.series.map((line) => line.period),
    );
    return b.series.map((line, k) => ({ key: line.key, d: d[k] ?? '' }));
  }, [b, dataB, x, y]);
  const geometry = { ...scales, lines };
  const keyStep = Math.max(1, Math.round(KEY_STEP_S / controlDtS));
  // On data, not times: the times array is the cache's own and grows in place.
  const hoverIndex = useMemo(() => (hoverS === null ? null : nearestIndex(data.times, hoverS)), [data, hoverS]);
  const hovered = hoverIndex === null ? undefined : samples[hoverIndex];
  // None outside B's span, beyond a tick: B has no value there to hold.
  const timesB = dataB?.times;
  const inB = hovered && timesB && timesB.length > 0 && hovered.tS >= timesB[0]! - controlDtS && hovered.tS <= timesB[timesB.length - 1]! + controlDtS;
  const hoveredB = inB ? b!.samples[nearestIndex(timesB, hovered.tS)] : undefined;
  // Plots that share a hover all show the readout, but only the one that set it announces it.
  const [ownS, setOwnS] = useState<number | null>(null);
  const active = ownS === hoverS;
  const hover = (tS: number | null) => {
    setOwnS(tS);
    onHover(tS);
  };

  const onPointerMove = (e: PointerEvent<SVGSVGElement>) => {
    const left = e.currentTarget.getBoundingClientRect().left;
    hover(x.invert(e.clientX - left));
  };
  const onKeyDown = (e: KeyboardEvent<SVGSVGElement>) => {
    const next = crosshairKey(e.key, hoverIndex, samples.length, keyStep);
    if (next === undefined) return;
    e.preventDefault();
    hover(next === null ? null : (samples[next]?.tS ?? null));
  };
  const leave = () => hover(null);

  return (
    <>
      <svg
        width={width}
        height={height}
        role="img"
        aria-label={label}
        tabIndex={0}
        onPointerMove={onPointerMove}
        onPointerLeave={leave}
        onKeyDown={onKeyDown}
        onBlur={leave}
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

        {markers.map(({ tick, className, timeS = tick * controlDtS }) => (
          <line
            key={`${className}${tick}`}
            className={className}
            x1={x(timeS)}
            x2={x(timeS)}
            y1={MARGIN.top}
            y2={height - MARGIN.bottom}
          />
        ))}

        {linesB.map((l) => (
          <path key={`b${l.key}`} className={`line run-b series-${l.key}`} d={l.d} />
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
          role={active ? 'status' : undefined}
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
          {hoveredB &&
            b!.series.map((line) => {
              const v = line.value(hoveredB);
              return (
                <div key={`b${line.key}`} className="tooltip-row">
                  <span className={`key run-b series-${line.key}`} />
                  <strong>{Number.isFinite(v) ? format(v) : '–'}</strong> B: {line.label}
                </div>
              );
            })}
        </div>
      )}
    </>
  );
}
