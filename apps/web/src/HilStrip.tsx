import { ARM_MODE_HIL_LOCKSTEP, HIL_STATE_DISARMED, HIL_STATE_LOCKSTEP, HIL_STATE_REAL_TIME } from '@dronelab/flight-wasm';
import type { DeviceClock, DeviceSession, HilCore, LinkState } from '@dronelab/telemetry';
import { useRef } from 'react';

import { useSessionView } from './hardware/useDevice';
import { disarmedBy, roundTrips, type CoreChoice } from './hil';
import './hil.css';

const WINDOW_MS = 5000;

const LINK: Record<LinkState, string> = { waiting: 'waiting', live: 'live', lost: 'lost', closed: 'closed' };

const CORES: readonly { id: CoreChoice; label: string }[] = [
  { id: 'wasm', label: 'WASM' },
  { id: 'stm32', label: 'STM32' },
];

// stm32Missing: why the board's core cannot be chosen, as STM32's title says.
export function CoreSwitch({ core, stm32Missing, onChange }: { core: CoreChoice; stm32Missing: string | undefined; onChange(core: CoreChoice): void }) {
  return (
    <div className="mode-switch core-switch" role="group" aria-label="Core">
      {CORES.map(({ id, label }) => {
        const missing = id === 'stm32' && core !== 'stm32' ? stm32Missing : undefined;
        return (
          <button key={id} type="button" aria-pressed={id === core} disabled={missing !== undefined} title={missing} onClick={() => onChange(id)}>
            {label}
          </button>
        );
      })}
    </div>
  );
}

function boardState(session: DeviceSession): string {
  const status = session.hilStatus;
  if (!status) return 'no status yet';
  if (status.state === HIL_STATE_LOCKSTEP) return 'armed, lockstep';
  if (status.state === HIL_STATE_REAL_TIME) return 'armed, real-time';
  return `disarmed, ${disarmedBy(status.disarmReason)}`;
}

const ms = (value: number) => `${value.toFixed(1)} ms`;
const us = (ns: number) => `${(ns / 1000).toFixed(0)} µs`;

// The achieved rate over the last WINDOW_MS, from the ticks the run has made by each render.
function useTickRate(tick: number, clock: DeviceClock) {
  const seen = useRef<{ atMs: number; tick: number }[]>([]);
  const now = clock.now();
  const history = seen.current;
  // A new run starts again from tick 0.
  if (tick < (history.at(-1)?.tick ?? 0)) history.length = 0;
  if (history.at(-1)?.tick !== tick) history.push({ atMs: now, tick });
  while (history.length > 2 && now - history[1]!.atMs > WINDOW_MS) history.shift();
  const first = history[0]!;
  const spanS = (now - first.atMs) / 1000;
  return { ticksPerS: spanS > 0 ? (tick - first.tick) / spanS : 0, ticksInWindow: tick - first.tick };
}

export interface HilStripProps {
  session: DeviceSession;
  clock: DeviceClock;
  hil: HilCore | null;
  tick: number;
  controlDtS: number;
  halted: string | undefined;
}

// The board's side of a run on STM32, under the bar (docs/milestones/m7.md, Web).
export function HilStrip({ session, clock, hil, tick, controlDtS, halted }: HilStripProps) {
  useSessionView(session, clock);
  const { ticksPerS, ticksInWindow } = useTickRate(tick, clock);
  const link = session.linkState;
  const status = session.hilStatus;
  const disarmed = status === undefined || status.state === HIL_STATE_DISARMED;
  const canArm = disarmed && link === 'live' && session.readOnly === undefined;
  const trips = hil ? roundTrips(hil.roundTripsMs, Math.max(1, ticksInWindow)) : undefined;

  return (
    <div className="app-bar-row hil-strip" role="group" aria-label="HIL">
      <button type="button" className="bar-button" disabled={!canArm} onClick={() => session.arm(ARM_MODE_HIL_LOCKSTEP)}>
        Arm HIL
      </button>
      <dl className="hil-facts">
        <div>
          <dt>Board</dt>
          <dd>{boardState(session)}</dd>
        </div>
        <div>
          <dt>Link</dt>
          <dd>{LINK[link]}</dd>
        </div>
        <div>
          <dt>Rate</dt>
          <dd>{ticksPerS > 0 ? `${ticksPerS.toFixed(0)} ticks/s, ${(ticksPerS * controlDtS).toFixed(2)}× real time` : '—'}</dd>
        </div>
        <div>
          <dt>Round trip</dt>
          <dd>{trips ? `${ms(trips.medianMs)} median, ${ms(trips.p99Ms)} at 99 %` : '—'}</dd>
        </div>
        <div>
          <dt>flight_update</dt>
          <dd>
            {status?.updates && status.computeMeanNs !== undefined && status.computeMaxNs !== undefined
              ? `${us(status.computeMeanNs)} mean, ${us(status.computeMaxNs)} longest`
              : '—'}
          </dd>
        </div>
        <div>
          <dt>Last error</dt>
          <dd>{halted ?? 'none'}</dd>
        </div>
      </dl>
    </div>
  );
}
