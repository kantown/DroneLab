import {
  BOARD_NUCLEO_F411RE,
  DISARM_REASON_BOOT,
  DISARM_REASON_BUTTON,
  DISARM_REASON_HEARTBEAT_LOST,
  DISARM_REASON_HOST,
  DISARM_REASON_WATCHDOG_RESET,
  RESET_CAUSE_PIN,
  RESET_CAUSE_POWER,
  RESET_CAUSE_SOFTWARE,
  RESET_CAUSE_UNKNOWN,
  RESET_CAUSE_WATCHDOG,
} from '@dronelab/flight-wasm';
import { STANDARD_GRAVITY_MS2, type Vec3 } from '@dronelab/physics';
import type { Fields } from '@dronelab/telemetry';

import { formatSigned } from '../chart';

const DEG_PER_RAD = 180 / Math.PI;

// The SG90's range, which the firmware also enforces.
export const PULSE_MIN_US = 1000;
export const PULSE_MAX_US = 2000;
export const PULSE_CENTRE_US = 1500;

export const clampPulse = (pulseUs: number) => Math.min(PULSE_MAX_US, Math.max(PULSE_MIN_US, Math.round(Number.isFinite(pulseUs) ? pulseUs : PULSE_CENTRE_US)));

export const AXES = ['x', 'y', 'z'] as const;

// Degrees and g in the UI only (MUST 3). NaN for an axis a board of another contract does not send.
const scaled = (v: Fields<Vec3> | undefined, by: number): Vec3 => ({ x: (v?.x ?? NaN) * by, y: (v?.y ?? NaN) * by, z: (v?.z ?? NaN) * by });
export const gyroDegS = (gyroRadS: Fields<Vec3> | undefined) => scaled(gyroRadS, DEG_PER_RAD);
export const accelG = (accelMS2: Fields<Vec3> | undefined) => scaled(accelMS2, 1 / STANDARD_GRAVITY_MS2);

const orDash = (value: number, format: (value: number) => string) => (Number.isFinite(value) ? format(value) : '—');
export const formatDegS = (degS: number) => orDash(degS, (v) => `${formatSigned(v, 2)} °/s`);
export const formatG = (g: number) => orDash(g, (v) => `${formatSigned(v, 2)} g`);

export const BOARDS: Record<number, string> = { [BOARD_NUCLEO_F411RE]: 'NUCLEO-F411RE' };
export const boardName = (board: number | undefined) => (board === undefined ? 'Board' : (BOARDS[board] ?? `Board ${board}`));

export const RESET_CAUSES: Record<number, string> = {
  [RESET_CAUSE_UNKNOWN]: 'unknown',
  [RESET_CAUSE_WATCHDOG]: 'watchdog',
  [RESET_CAUSE_SOFTWARE]: 'software',
  [RESET_CAUSE_POWER]: 'power-on',
  [RESET_CAUSE_PIN]: 'reset pin',
};

export const DISARM_REASONS: Record<number, string> = {
  [DISARM_REASON_BOOT]: 'since boot',
  [DISARM_REASON_HOST]: 'by the host',
  [DISARM_REASON_HEARTBEAT_LOST]: 'the heartbeat was lost',
  [DISARM_REASON_BUTTON]: 'by B1',
  [DISARM_REASON_WATCHDOG_RESET]: 'after a watchdog reset',
};

// DBGMCU IDCODE's device id, bits 0 to 11.
const MCUS: Record<number, string> = { 0x431: 'STM32F411' };

export function mcuName(idCode: number): string {
  const device = idCode & 0xfff;
  return `${MCUS[device] ?? `device 0x${device.toString(16)}`}, revision 0x${(idCode >>> 16).toString(16)}`;
}

// Each answered_k holds addresses 32k to 32k + 31, address 32k + n in bit n.
export function scannedAddresses(answered: readonly number[]): number[] {
  const found: number[] = [];
  answered.forEach((bits, k) => {
    for (let n = 0; n < 32; n++) if ((bits >>> n) & 1) found.push(32 * k + n);
  });
  return found;
}

export const hexByte = (value: number) => `0x${value.toString(16).padStart(2, '0')}`;
