import { HIL_STATE_LOCKSTEP, HIL_STATE_REAL_TIME, LOG_SOURCE_HIL } from '@dronelab/flight-wasm';
import type { DeviceSession, HilCore } from '@dronelab/telemetry';

import { DISARM_REASONS } from './hardware/readouts';
import type { RunCore } from './runLog';
import type { BoardCore } from './useQuadSim';

export type CoreChoice = 'wasm' | 'stm32';

export const STOP_ALL_REASON = 'STOP ALL disarmed the board';

export type HilBoard = Pick<DeviceSession, 'firmware' | 'contract' | 'readOnly' | 'linkState'>;

// Why the sim cannot run on the board's core now; undefined when it can (docs/milestones/m7.md, Web).
export function stm32Unavailable(board: HilBoard | undefined): string | undefined {
  if (!board || board.linkState === 'closed') return 'Connect a board running the HIL firmware, in the Hardware view.';
  if (board.firmware === undefined) return 'The board has not said yet which firmware it runs.';
  if (board.firmware !== 'hil') return 'The board runs the diagnostics firmware: flash the HIL firmware to run the sim on it.';
  if (board.contract !== 'match') return `The board cannot take this page’s calls: ${board.readOnly}.`;
  return undefined;
}

export const disarmedBy = (reason: number | undefined) => (reason !== undefined && DISARM_REASONS[reason]) || `reason ${reason ?? 'unknown'}`;

// Updates go only to a board armed in lockstep; connecting never arms it (MUST 8).
export function boardCore(session: DeviceSession, hil: HilCore): BoardCore {
  return {
    board: hil,
    blocked: () => {
      if (session.linkState === 'closed') return 'the link closed';
      const status = session.hilStatus;
      if (status?.state === HIL_STATE_LOCKSTEP) return undefined;
      if (status?.state === HIL_STATE_REAL_TIME) return 'the board is armed in real-time, not lockstep';
      if (status === undefined) return 'the board is not armed';
      return `the board is disarmed, ${disarmedBy(status.disarmReason)}`;
    },
  };
}

// The board's flight-core, from its LOG_START, running the sim in the loop. Read when the log is
// written: the board may have been flashed with another build since.
export const hilRunCore = (hil: HilCore): RunCore => ({
  get coreId() {
    return hil.coreId;
  },
  get sourceId() {
    return hil.sourceId;
  },
  get platform() {
    return hil.platform;
  },
  source: LOG_SOURCE_HIL,
});

export interface RoundTrips {
  medianMs: number;
  p99Ms: number;
}

// Over the last `count` round trips, the newest last; undefined without any.
export function roundTrips(roundTripsMs: readonly number[], count: number): RoundTrips | undefined {
  const window = roundTripsMs.slice(Math.max(0, roundTripsMs.length - count)).sort((a, b) => a - b);
  if (window.length === 0) return undefined;
  const at = (fraction: number) => window[Math.min(window.length - 1, Math.ceil(fraction * window.length) - 1)]!;
  return { medianMs: at(0.5), p99Ms: at(0.99) };
}
