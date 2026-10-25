import type { Vec3 } from '@dronelab/physics';

// Bounded to float32 like the gains, which also keeps every reading finite, so a run can always be
// exported. Each throws naming its path.
export function checkSigma(value: number, path: string) {
  if (!(Number.isFinite(Math.fround(value)) && value >= 0)) {
    throw new Error(`${path} must be >= 0 and finite as float32, got ${value}`);
  }
}

export function checkPositive(value: number, path: string) {
  if (!(Number.isFinite(Math.fround(value)) && value > 0)) {
    throw new Error(`${path} must be > 0 and finite as float32, got ${value}`);
  }
}

export function checkFinite(value: number, path: string) {
  if (!Number.isFinite(Math.fround(value))) throw new Error(`${path} must be finite as float32, got ${value}`);
}

export function checkBoolean(value: boolean, what: string) {
  if (typeof value !== 'boolean') throw new Error(`${what} must be a boolean, got ${String(value)}`);
}

export function checkFinite3(v: Vec3, path: string) {
  for (const axis of ['x', 'y', 'z'] as const) checkFinite(v[axis], `${path}.${axis}`);
}
