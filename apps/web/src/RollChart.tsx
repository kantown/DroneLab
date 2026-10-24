import type { AxisSample, AxisScenario } from '@dronelab/scenarios';
import { useCallback, useMemo, useRef, useState, type KeyboardEvent, type PointerEvent } from 'react';

import {
  crosshairKey,
  formatDeg,
  growPath,
  linearScale,
  nearestIndex,
  niceTicks,
  stableDomain,
  type GrowingPath,
  type Scale,
} from './chart';

const DEG = 180 / Math.PI;
const HEIGHT = 320;
const MARGIN = { top: 12, right: 16, bottom: 32, left: 48 };
const KEY_STEP_S = 0.1;

export interface RollChartProps {
  // Grows while the run plays. The axes are sized from the scenario rather than from the samples so
  // far, so they do not rescale every frame.
  samples: readonly AxisSample[];
  scenario: Pick<AxisScenario, 'durationS' | 'initial' | 'targetRollRad' | 'criteria'>;
}

export function RollChart(props: RollChartProps) {
  const [width, setWidth] = useState(0);
  const [hoverS, setHoverS] = useState<number | null>(null);

  const measure = useCallback((el: HTMLDivElement | null) => {
    if (!el) return;
    const observer = new ResizeObserver(([entry]) => setWidth(entry?.contentRect.width ?? 0));
    observer.observe(el);
    return () => observer.disconnect();
  }, []);

  return (
    <div ref={measure} className="plot">
      {width > 0 && <RollChartView {...props} width={width} hoverS={hoverS} onHover={setHoverS} />}
    </div>
  );
}

interface LineCache {
  x: Scale;
  y: Scale;
  roll: GrowingPath<AxisSample> | null;
  target: GrowingPath<AxisSample> | null;
}

export interface RollChartViewProps extends RollChartProps {
  width: number;
  // Sim time the readout is at, in s. It shows the sample nearest to it, found again on every render,
  // so a readout under a still pointer follows the run as it grows.
  hoverS: number | null;
  onHover(tS: number | null): void;
}

export function RollChartView({ samples, scenario, width, hoverS, onHover }: RollChartViewProps) {
  const { durationS } = scenario;
  const { settledFromS } = scenario.criteria;
  const bandCenterDeg = scenario.targetRollRad * DEG;
  const bandHalfDeg = scenario.criteria.maxSettledErrorRad * DEG;
  const initialDeg = scenario.initial.rollRad * DEG;

  const [yMin, yMax] = useMemo(() => {
    let lo = Number.POSITIVE_INFINITY;
    let hi = Number.NEGATIVE_INFINITY;
    const include = (rad: number) => {
      if (!Number.isFinite(rad)) return;
      lo = Math.min(lo, rad * DEG);
      hi = Math.max(hi, rad * DEG);
    };
    for (const s of samples) {
      include(s.rollRad);
      include(s.targetRollRad);
    }
    const base = [Math.min(initialDeg, bandCenterDeg - bandHalfDeg), Math.max(initialDeg, bandCenterDeg + bandHalfDeg)] as const;
    return stableDomain(base, lo, hi);
  }, [samples, initialDeg, bandCenterDeg, bandHalfDeg]);

  const axes = useMemo(() => {
    const x = linearScale([0, durationS], [MARGIN.left, width - MARGIN.right]);
    const y = linearScale([yMin, yMax], [HEIGHT - MARGIN.bottom, MARGIN.top]);
    return {
      x,
      y,
      xTicks: niceTicks(0, durationS, Math.max(2, Math.floor(width / 90))),
      yTicks: niceTicks(yMin, yMax, 6),
    };
  }, [durationS, width, yMin, yMax]);
  const { x, y } = axes;

  // A cache, not state: growPath checks it against the samples before extending it, so one left ahead
  // by a render React threw away only costs a rebuild.
  const paths = useRef<LineCache | null>(null);
  const lines = useMemo(() => {
    const prev = paths.current?.x === x && paths.current.y === y ? paths.current : null;
    const roll = growPath(prev?.roll ?? null, samples, (s) => [x(s.tS), y(s.rollRad * DEG)]);
    const target = growPath(prev?.target ?? null, samples, (s) => [x(s.tS), y(s.targetRollRad * DEG)]);
    paths.current = { x, y, roll, target };
    return { roll: roll?.d ?? '', target: target?.d ?? '' };
  }, [samples, x, y]);

  const keyStep = Math.max(1, Math.round(KEY_STEP_S / ((samples[1]?.tS ?? 1) - (samples[0]?.tS ?? 0))));
  const hoverIndex = useMemo(() => {
    if (hoverS === null || samples.length === 0) return null;
    const times = samples.map((s) => s.tS);
    return nearestIndex(times, hoverS);
  }, [samples, hoverS]);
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
        aria-label={`Roll and target angle over ${durationS} s. Arrow keys move the readout.`}
        tabIndex={0}
        onPointerMove={onPointerMove}
        onPointerLeave={() => onHover(null)}
        onKeyDown={onKeyDown}
        onBlur={() => onHover(null)}
      >
        <rect
          className="band"
          x={x(settledFromS)}
          width={x(durationS) - x(settledFromS)}
          y={y(bandCenterDeg + bandHalfDeg)}
          height={y(bandCenterDeg - bandHalfDeg) - y(bandCenterDeg + bandHalfDeg)}
        />
        <text className="band-label" x={x(settledFromS) + 6} y={y(bandCenterDeg + bandHalfDeg) - 6}>
          pass band ±{formatDeg(bandHalfDeg)} from {settledFromS} s
        </text>

        {axes.yTicks.map((v) => (
          <g key={`y${v}`}>
            <line className="grid" x1={MARGIN.left} x2={width - MARGIN.right} y1={y(v)} y2={y(v)} />
            <text className="tick" x={MARGIN.left - 8} y={y(v)} dy="0.32em" textAnchor="end">
              {formatDeg(v)}
            </text>
          </g>
        ))}
        <line className="axis" x1={MARGIN.left} x2={width - MARGIN.right} y1={HEIGHT - MARGIN.bottom} y2={HEIGHT - MARGIN.bottom} />
        {axes.xTicks.map((t) => (
          <text key={`x${t}`} className="tick" x={x(t)} y={HEIGHT - MARGIN.bottom + 20} textAnchor="middle">
            {t} s
          </text>
        ))}

        <path className="line series-target" d={lines.target} />
        <path className="line series-roll" d={lines.roll} />

        {hovered && (
          <g className="crosshair">
            <line x1={x(hovered.tS)} x2={x(hovered.tS)} y1={MARGIN.top} y2={HEIGHT - MARGIN.bottom} />
            <circle className="dot series-target" cx={x(hovered.tS)} cy={y(hovered.targetRollRad * DEG)} r={4} />
            <circle className="dot series-roll" cx={x(hovered.tS)} cy={y(hovered.rollRad * DEG)} r={4} />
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
          <div className="tooltip-row">
            <span className="key series-roll" />
            <strong>{formatDeg(hovered.rollRad * DEG, 2)}</strong> Roll
          </div>
          <div className="tooltip-row">
            <span className="key series-target" />
            <strong>{formatDeg(hovered.targetRollRad * DEG, 2)}</strong> Target
          </div>
        </div>
      )}
    </>
  );
}
