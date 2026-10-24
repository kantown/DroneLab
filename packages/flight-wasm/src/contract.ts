// Mirrors firmware/flight-core/include/flight_core/flight.h by hand (M0): change both in the same commit.

export interface SensorFrame {
  rollRad: number;
  rollRateRadS: number;
}

export interface ControlTarget {
  rollRad: number;
}

export interface PidParams {
  kp: number;
  ki: number;
  kd: number;
  iLimit: number;
  outLimit: number;
}

export interface FlightParams {
  roll: PidParams;
  baseThrottle: number;
}

export interface PidOutput {
  p: number;
  i: number;
  d: number;
  out: number;
}

export interface FlightOutput {
  motorLeft: number;
  motorRight: number;
  rollPid: PidOutput;
  flags: number;
}

export const FLIGHT_FLAG_FAILSAFE = 1;

// Byte offsets inside the C structs; `size` is sizeof.
export const LAYOUT = {
  SensorFrame: { size: 8, rollRad: 0, rollRateRadS: 4 },
  ControlTarget: { size: 4, rollRad: 0 },
  FlightParams: { size: 24, kp: 0, ki: 4, kd: 8, iLimit: 12, outLimit: 16, baseThrottle: 20 },
  FlightOutput: { size: 28, motorLeft: 0, motorRight: 4, p: 8, i: 12, d: 16, out: 20, flags: 24 },
} as const;

// Same order as `layout[]` in firmware/flight-core/wasm/bindings.c.
export function layoutTable(): number[] {
  return Object.values(LAYOUT).flatMap((struct) => Object.values(struct));
}
