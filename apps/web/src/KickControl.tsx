import { useId, useState, type FormEvent } from 'react';

import type { LiveQuadSim } from './useQuadSim';
import './run-tools.css';

const RAD_PER_DEG = Math.PI / 180;
// Well past the 2000 deg/s or so from which the loop cannot stop the drone before it flips over, so
// a flip can be tried. One kick of three axes at the limit keeps the physics finite; a pile of them may
// not, and the verdict then fails the run on finite values.
const MAX_KICK_DEG_S = 3600;

export function parseKickDegS(text: string): number | null {
  const degS = Number(text);
  return text.trim() !== '' && Number.isFinite(degS) && Math.abs(degS) <= MAX_KICK_DEG_S ? degS : null;
}

const AXES = [
  ['x', 'Roll'],
  ['y', 'Pitch'],
  ['z', 'Yaw'],
] as const;

// A push that changes the body rates at once, about body x (roll right), y (nose up) and z (nose right).
export function KickControl({ live }: { live: Pick<LiveQuadSim, 'done' | 'held' | 'apply'> }) {
  const id = useId();
  const [text, setText] = useState({ x: '100', y: '0', z: '0' });
  const degS = { x: parseKickDegS(text.x), y: parseKickDegS(text.y), z: parseKickDegS(text.z) };
  const { x, y, z } = degS;
  const delta = x !== null && y !== null && z !== null ? { x: x * RAD_PER_DEG, y: y * RAD_PER_DEG, z: z * RAD_PER_DEG } : null;

  const kick = (e: FormEvent) => {
    e.preventDefault();
    // Held, the kick would push nothing but still go into the log.
    if (!delta || live.held) return;
    try {
      live.apply({ kind: 'kick', deltaBodyRateRadS: delta });
    } catch {
      // The run ended after the last render; the next one disables the button and says so.
    }
  };

  const hint = !delta
    ? `Enter rates from −${MAX_KICK_DEG_S}°/s to ${MAX_KICK_DEG_S}°/s.`
    : live.done
      ? 'The run has ended; a kick applies only while it runs.'
      : live.held
        ? 'The quad is still held, so a kick has nothing to push; it is released once the core has aligned.'
        : null;

  return (
    <form className="disturb" onSubmit={kick} aria-labelledby={`${id}-legend`}>
      <span id={`${id}-legend`} className="disturb-title">
        Kick (°/s)
      </span>
      {AXES.map(([axis, name]) => (
        <label key={axis} className="disturb-axis">
          {name}
          <input
            type="number"
            step="any"
            min={-MAX_KICK_DEG_S}
            max={MAX_KICK_DEG_S}
            value={text[axis]}
            onChange={(e) => setText({ ...text, [axis]: e.target.value })}
            aria-invalid={degS[axis] === null}
            aria-describedby={hint ? `${id}-hint` : undefined}
          />
        </label>
      ))}
      <button type="submit" disabled={!delta || live.done || live.held}>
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
