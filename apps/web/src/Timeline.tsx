import { progressPercent, simTimeS, SPEEDS } from './clock';
import type { TimelineControls } from './useTimeline';
import './timeline.css';

export interface TimelineProps {
  controls: TimelineControls;
  tick: number;
  done: boolean;
  controlDtS: number;
  durationS: number;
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

export function Timeline({ controls, tick, done, controlDtS, durationS }: TimelineProps) {
  const { playing, speed } = controls;
  return (
    <div className="timeline" role="group" aria-label="Timeline">
      <div className="timeline-buttons">
        <button type="button" className="timeline-play" disabled={done} onClick={controls.togglePlay}>
          <Icon d={playing ? ICONS.pause : ICONS.play} />
          {playing ? 'Pause' : 'Play'}
        </button>
        <button type="button" disabled={done} onClick={controls.step}>
          <Icon d={ICONS.step} />
          Step <span className="timeline-dt">{Number((controlDtS * 1000).toFixed(3))} ms</span>
        </button>
        <button type="button" onClick={controls.reset}>
          <Icon d={ICONS.reset} />
          Reset
        </button>
        <button type="button" disabled={done} onClick={controls.runToEnd}>
          <Icon d={ICONS.end} />
          Run to end
        </button>
      </div>
      <label className="timeline-speed">
        Speed
        <select value={speed} onChange={(e) => controls.setSpeed(Number(e.currentTarget.value))}>
          {SPEEDS.map((s) => (
            <option key={s} value={s}>
              {s}×
            </option>
          ))}
        </select>
      </label>
      <span className="timeline-time">
        t = {simTimeS(tick, controlDtS, durationS).toFixed(3)} s / {durationS} s
      </span>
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
  return <p className="verdict run-progress">{playing ? `Running… ${percent} %` : `Paused at ${percent} %`}</p>;
}
