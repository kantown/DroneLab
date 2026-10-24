import type { AxisSample } from '@dronelab/scenarios';
import { useCallback, useMemo, useState, type KeyboardEvent, type PointerEvent } from 'react';

import { crosshairKey, formatDeg, linePath, linearScale, nearestIndex, niceTicks } from './chart';

const DEG = 180 / Math.PI;
const HEIGHT = 320;
const MARGIN = { top: 12, right: 16, bottom: 32, left: 48 };
const KEY_STEP_S = 0.1;

export interface RollChartProps {
  samples: readonly AxisSample[];
  settledFromS: number;
  maxSettledErrorRad: number;
}

export function RollChart(props: RollChartProps) {
  const [width, setWidth] = useState(0);
  const [hover, setHover] = useState<number | null>(null);

  const measure = useCallback((el: HTMLDivElement | null) => {
    if (!el) return;
    const observer = new ResizeObserver(([entry]) => setWidth(entry?.contentRect.width ?? 0));
    observer.observe(el);
    return () => observer.disconnect();
  }, []);

  return (
    <div ref={measure} className="plot">
      {width > 0 && <RollChartView {...props} width={width} hover={hover} onHover={setHover} />}
    </div>
  );
}

export interface RollChartViewProps extends RollChartProps {
  width: number;
  hover: number | null;
  onHover(index: number | null): void;
}

export function RollChartView({ samples, settledFromS, maxSettledErrorRad, width, hover, onHover }: RollChartViewProps) {
  const geometry = useMemo(() => {
    const times = samples.map((s) => s.tS);
    const tEnd = times[times.length - 1] ?? 0;
    const degs = samples.flatMap((s) => [s.rollRad * DEG, s.targetRollRad * DEG]);
    const yMin = Math.min(0, ...degs) - 1;
    const yMax = Math.max(0, ...degs) + 1;
    const x = linearScale([0, tEnd], [MARGIN.left, width - MARGIN.right]);
    const y = linearScale([yMin, yMax], [HEIGHT - MARGIN.bottom, MARGIN.top]);
    return {
      times,
      tEnd,
      x,
      y,
      xTicks: niceTicks(0, tEnd, Math.max(2, Math.floor(width / 90))),
      yTicks: niceTicks(yMin, yMax, 5),
      roll: linePath(samples.map((s) => [x(s.tS), y(s.rollRad * DEG)])),
      target: linePath(samples.map((s) => [x(s.tS), y(s.targetRollRad * DEG)])),
    };
  }, [samples, width]);

  const { times, tEnd, x, y } = geometry;
  const bandCenterDeg = (samples[0]?.targetRollRad ?? 0) * DEG;
  const bandHalfDeg = maxSettledErrorRad * DEG;
  const keyStep = Math.max(1, Math.round(KEY_STEP_S / ((times[1] ?? 1) - (times[0] ?? 0))));
  const hovered = hover === null ? undefined : samples[hover];

  const onPointerMove = (e: PointerEvent<SVGSVGElement>) => {
    const left = e.currentTarget.getBoundingClientRect().left;
    onHover(nearestIndex(times, x.invert(e.clientX - left)));
  };
  const onKeyDown = (e: KeyboardEvent<SVGSVGElement>) => {
    const next = crosshairKey(e.key, hover, samples.length, keyStep);
    if (next === undefined) return;
    e.preventDefault();
    onHover(next);
  };

  return (
    <>
      <svg
        width={width}
        height={HEIGHT}
        role="img"
        aria-label={`Roll and target angle over ${tEnd.toFixed(0)} s. Arrow keys move the readout.`}
        tabIndex={0}
        onPointerMove={onPointerMove}
        onPointerLeave={() => onHover(null)}
        onKeyDown={onKeyDown}
        onBlur={() => onHover(null)}
      >
        <rect
          className="band"
          x={x(settledFromS)}
          width={x(tEnd) - x(settledFromS)}
          y={y(bandCenterDeg + bandHalfDeg)}
          height={y(bandCenterDeg - bandHalfDeg) - y(bandCenterDeg + bandHalfDeg)}
        />
        <text className="band-label" x={x(settledFromS) + 6} y={y(bandCenterDeg + bandHalfDeg) - 6}>
          pass band ±{formatDeg(bandHalfDeg)} from {settledFromS} s
        </text>

        {geometry.yTicks.map((v) => (
          <g key={`y${v}`}>
            <line className="grid" x1={MARGIN.left} x2={width - MARGIN.right} y1={y(v)} y2={y(v)} />
            <text className="tick" x={MARGIN.left - 8} y={y(v)} dy="0.32em" textAnchor="end">
              {formatDeg(v)}
            </text>
          </g>
        ))}
        <line className="axis" x1={MARGIN.left} x2={width - MARGIN.right} y1={HEIGHT - MARGIN.bottom} y2={HEIGHT - MARGIN.bottom} />
        {geometry.xTicks.map((t) => (
          <text key={`x${t}`} className="tick" x={x(t)} y={HEIGHT - MARGIN.bottom + 20} textAnchor="middle">
            {t} s
          </text>
        ))}

        <path className="line series-target" d={geometry.target} />
        <path className="line series-roll" d={geometry.roll} />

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
