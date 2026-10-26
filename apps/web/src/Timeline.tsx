import { useLayoutEffect, useRef, type CSSProperties } from 'react';

import { progressPercent, simTimeS, SPEEDS } from './clock';
import type { TimelineControls } from './useTimeline';
import './timeline.css';

export interface TimelineProps {
  controls: TimelineControls;
  tick: number;
  done: boolean;
  controlDtS: number;
  durationS: number;
  // Every control off, e.g. while the page shows a recorded run that the sim does not run.
  disabled?: boolean;
  // A log's playhead, which can go back, with what its log marks along the way.
  scrub?: TimelineScrub;
}

export interface TimelineMarker {
  // From the start.
  timeS: number;
  kind: 'release' | 'kick' | 'sensor' | 'arm' | 'disarm';
  label: string;
}

export interface TimelineScrub {
  timeS: number;
  markers: readonly TimelineMarker[];
  onSeek(timeS: number): void;
}

const ICONS = {
  play: 'M4 2.5v11L13 8z',
  pause: 'M4 2.5h3v11H4zM9 2.5h3v11H9z',
  step: 'M3 2.5v11L10.5 8zM11 2.5h2v11h-2z',
  reset: 'M3 2.5h2v11H3zM13 2.5v11L5.5 8z',
  end: 'M1 2.5v11L7 8zM7 2.5v11L13 8zM13 2.5h2v11h-2z',
};

const Icon = ({ d }: { d: string }) => (
  <svg viewBox="0 0 16 16" aria-hidden="true">
    <path d={d} />
  </svg>
);

export function Timeline({ controls, tick, done, controlDtS, durationS, disabled = false, scrub }: TimelineProps) {
  const { playing, speed } = controls;
  const ended = done || disabled;
  const group = useRef<HTMLDivElement>(null);
  const reset = useRef<HTMLButtonElement>(null);

  // Play, Step and Run to end go disabled when the run ends, and a disabled button drops focus to the
  // body at the next rendering update. A layout effect still sees which one had it and hands it to
  // Reset, the one control left that moves the run.
  useLayoutEffect(() => {
    const active = document.activeElement;
    if (done && active instanceof HTMLButtonElement && group.current?.contains(active)) {
      reset.current?.focus();
    }
  }, [done]);

  return (
    <div ref={group} className={scrub ? 'timeline timeline-scrubbed' : 'timeline'} role="group" aria-label="Timeline">
      <div className="timeline-buttons">
        <button type="button" className="timeline-play" disabled={ended} onClick={controls.togglePlay}>
          <Icon d={playing ? ICONS.pause : ICONS.play} />
          <span className="timeline-label">{playing ? 'Pause' : 'Play'}</span>
        </button>
        <button type="button" disabled={ended} onClick={controls.step}>
          <Icon d={ICONS.step} />
          <span className="timeline-label">
            Step <span className="timeline-dt">{Number((controlDtS * 1000).toFixed(3))} ms</span>
          </span>
        </button>
        <button ref={reset} type="button" disabled={disabled} onClick={controls.reset}>
          <Icon d={ICONS.reset} />
          <span className="timeline-label">Reset</span>
        </button>
        <button type="button" disabled={ended} onClick={controls.runToEnd}>
          <Icon d={ICONS.end} />
          <span className="timeline-label">Run to end</span>
        </button>
      </div>
      <label className="timeline-speed">
        <span className="bar-label">Speed</span>
        <select value={speed} disabled={disabled} onChange={(e) => controls.setSpeed(Number(e.currentTarget.value))}>
          {SPEEDS.map((s) => (
            <option key={s} value={s}>
              {s}×
            </option>
          ))}
        </select>
      </label>
      <span className="timeline-time">
        t = {(scrub?.timeS ?? simTimeS(tick, controlDtS, durationS)).toFixed(3)} s <span className="timeline-of">/ {durationS} s</span>
      </span>
      {scrub && <Scrub scrub={scrub} controlDtS={controlDtS} durationS={durationS} disabled={disabled} />}
    </div>
  );
}

// A header with no period still scrubs, by the millisecond.
const NO_PERIOD_S = 0.001;

function Scrub({ scrub, controlDtS, durationS, disabled }: { scrub: TimelineScrub; controlDtS: number; durationS: number; disabled: boolean }) {
  const { timeS, markers, onSeek } = scrub;
  // In whole control periods, the last position the log's end. In seconds, with the f32 period as the
  // step, the end is off the step grid, and the browser keeps the slider a step short of it.
  const periodS = controlDtS > 0 ? controlDtS : NO_PERIOD_S;
  const last = Math.max(1, Math.round(durationS / periodS));
  return (
    <div className="timeline-scrub">
      <input
        type="range"
        aria-label="Time"
        min={0}
        max={last}
        step={1}
        value={Math.round(timeS / periodS)}
        aria-valuetext={`${timeS.toFixed(3)} s`}
        disabled={disabled}
        onChange={(e) => {
          const at = Number(e.currentTarget.value);
          onSeek(at >= last ? durationS : at * periodS);
        }}
      />
      {markers.length > 0 && (
        <ul className="timeline-markers" aria-label="Markers">
          {markers.map((marker, i) => {
            const text = `${marker.label} at ${marker.timeS.toFixed(3)} s`;
            return (
              <li
                key={i}
                className={`timeline-marker timeline-marker-${marker.kind}`}
                style={{ '--at': durationS > 0 ? marker.timeS / durationS : 0 } as CSSProperties}
                title={text}
              >
                <span className="timeline-marker-text">{text}</span>
              </li>
            );
          })}
        </ul>
      )}
    </div>
  );
}

export interface RunProgressProps {
  playing: boolean;
  tick: number;
  controlDtS: number;
  durationS: number;
}

// Stands in for the verdict until the run is done: the pass criteria only hold over the whole run.
export function RunProgress({ playing, tick, controlDtS, durationS }: RunProgressProps) {
  const percent = progressPercent(tick, controlDtS, durationS);
  return <p className="verdict-chip run-progress">{playing ? `Running… ${percent} %` : `Paused at ${percent} %`}</p>;
}

// A log has no verdict to stand in for: how far through it the playhead is.
export function LogProgress({ playing, timeS, durationS }: { playing: boolean; timeS: number; durationS: number }) {
  const percent = durationS > 0 ? Math.floor((100 * timeS) / durationS) : 100;
  return <p className="verdict-chip run-progress">{playing ? `Playing… ${percent} %` : `Paused at ${percent} %`}</p>;
}
