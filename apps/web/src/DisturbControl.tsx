import { useId, useState, type FormEvent } from 'react';

import type { LiveAxisSim } from './useAxisSim';
import './run-tools.css';

const RAD_PER_DEG = Math.PI / 180;
const MAX_KICK_DEG = 180;

export function parseKickDeg(text: string): number | null {
  const deg = Number(text);
  return text.trim() !== '' && Number.isFinite(deg) && Math.abs(deg) <= MAX_KICK_DEG ? deg : null;
}

export function DisturbControl({ live }: { live: Pick<LiveAxisSim, 'done' | 'apply'> }) {
  const id = useId();
  const [text, setText] = useState('10');
  const deg = parseKickDeg(text);

  const kick = (e: FormEvent) => {
    e.preventDefault();
    if (deg === null) return;
    try {
      live.apply({ kind: 'disturb', deltaRollRad: deg * RAD_PER_DEG, deltaRollRateRadS: 0 });
    } catch {
      // The run ended after the last render; the next one disables the button and says so.
    }
  };

  const hint =
    deg === null
      ? `Enter an angle from −${MAX_KICK_DEG}° to ${MAX_KICK_DEG}°.`
      : live.done
        ? 'The run has ended; a kick applies only while it runs.'
        : null;

  return (
    <form className="disturb" onSubmit={kick}>
      <label htmlFor={id}>Roll kick (°)</label>
      <input
        id={id}
        type="number"
        step="any"
        min={-MAX_KICK_DEG}
        max={MAX_KICK_DEG}
        value={text}
        onChange={(e) => setText(e.target.value)}
        aria-invalid={deg === null}
        aria-describedby={hint ? `${id}-hint` : undefined}
      />
      <button type="submit" disabled={deg === null || live.done}>
        Kick
      </button>
      {hint && (
        <p className="tool-hint" id={`${id}-hint`}>
          {hint}
        </p>
      )}
    </form>
  );
}
