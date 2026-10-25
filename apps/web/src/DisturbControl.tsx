import { useId, useState, type FormEvent } from 'react';

import type { LiveAxisSim } from './useAxisSim';
import './run-tools.css';

const RAD_PER_DEG = Math.PI / 180;
// Well past the 2000 deg/s or so from which the loop cannot stop the drone before it flips over, so
// a flip can be tried.
const MAX_KICK_DEG_S = 3600;

export function parseKickDegS(text: string): number | null {
  const degS = Number(text);
  return text.trim() !== '' && Number.isFinite(degS) && Math.abs(degS) <= MAX_KICK_DEG_S ? degS : null;
}

export function DisturbControl({ live }: { live: Pick<LiveAxisSim, 'done' | 'apply'> }) {
  const id = useId();
  const [text, setText] = useState('100');
  const degS = parseKickDegS(text);

  const kick = (e: FormEvent) => {
    e.preventDefault();
    if (degS === null) return;
    try {
      live.apply({ kind: 'disturb', deltaRollRateRadS: degS * RAD_PER_DEG });
    } catch {
      // The run ended after the last render; the next one disables the button and says so.
    }
  };

  const hint =
    degS === null
      ? `Enter a rate from −${MAX_KICK_DEG_S}°/s to ${MAX_KICK_DEG_S}°/s.`
      : live.done
        ? 'The run has ended; a kick applies only while it runs.'
        : null;

  return (
    <form className="disturb" onSubmit={kick}>
      <label htmlFor={id}>Roll rate kick (°/s)</label>
      <input
        id={id}
        type="number"
        step="any"
        min={-MAX_KICK_DEG_S}
        max={MAX_KICK_DEG_S}
        value={text}
        onChange={(e) => setText(e.target.value)}
        aria-invalid={degS === null}
        aria-describedby={hint ? `${id}-hint` : undefined}
      />
      <button type="submit" disabled={degS === null || live.done}>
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
