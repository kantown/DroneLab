import type { Vec3, WindParams } from '@dronelab/physics';
import type { QuadSample } from '@dronelab/scenarios';

const DEG = Math.PI / 180;

// The wind as a forecast gives it: the horizontal speed, the compass bearing it blows from, and how
// fast the air rises.
export interface WindForm {
  speedMS: number;
  fromDeg: number;
  upMS: number;
  turbulenceSigmaMS: number;
  turbulenceTimeS: number;
}

// A calm has no bearing of its own, so it shows `calmFromDeg`, the one last typed.
export function windForm(params: WindParams, calmFromDeg = 0): WindForm {
  const { x, y, z } = params.meanMS;
  const speedMS = Math.hypot(x, y);
  // The air moves towards atan2(east, north), so it comes from the opposite bearing.
  const fromDeg = speedMS > 0 ? (Math.atan2(-y, -x) / DEG + 360) % 360 : calmFromDeg;
  return { speedMS, fromDeg, upMS: -z, turbulenceSigmaMS: params.turbulenceSigmaMS, turbulenceTimeS: params.turbulenceTimeS };
}

// 0 − v rather than −v, so a calm is +0 as still air is.
export function windParams(form: WindForm): WindParams {
  const from = form.fromDeg * DEG;
  return {
    meanMS: { x: 0 - form.speedMS * Math.cos(from), y: 0 - form.speedMS * Math.sin(from), z: 0 - form.upMS },
    turbulenceSigmaMS: form.turbulenceSigmaMS,
    turbulenceTimeS: form.turbulenceTimeS,
  };
}

// `params` with the one field `was` → `next` edited. Speed and bearing go through cos and sin and can
// come back an ulp off, so the mean is rebuilt only from what changed: a scenario's wind stays its own
// when only σ, τ or the rise is edited.
export function editWind(params: WindParams, was: WindForm, next: WindForm): WindParams {
  const horizontal = next.speedMS !== was.speedMS || next.fromDeg !== was.fromDeg;
  const vertical = next.upMS !== was.upMS;
  const built = windParams(next).meanMS;
  const { x, y, z } = params.meanMS;
  return {
    meanMS: horizontal || vertical ? { x: horizontal ? built.x : x, y: horizontal ? built.y : y, z: vertical ? built.z : z } : params.meanMS,
    turbulenceSigmaMS: next.turbulenceSigmaMS,
    turbulenceTimeS: next.turbulenceTimeS,
  };
}

export interface Touchdown {
  tS: number;
  // Downward.
  speedMS: number;
}

// A log's tick that lost its truth reads not in contact, at NaN velocity; it says nothing of the contact.
const hasTruth = (sample: QuadSample) => Number.isFinite(sample.velocityMS.z);

// The last touchdown up to samples[index], judged as the verdict judges one: the first sample in
// contact after one that was not, at the downward velocity of the sample before it. The contact
// carries across ticks without truth, and a touchdown that falls among them has no speed, so none.
export function lastTouchdown(samples: readonly QuadSample[], index: number): Touchdown | null {
  let after = -1;
  for (let i = Math.min(index, samples.length - 1); i >= 0; i--) {
    if (!hasTruth(samples[i]!)) continue;
    if (after === i + 1 && samples[after]!.contact && !samples[i]!.contact) return { tS: samples[after]!.tS, speedMS: samples[i]!.velocityMS.z };
    after = i;
  }
  return null;
}

// World NED. Nothing for still air, the most runs fly in, nor for a log's NaN: a log does not hold
// the air.
export function airText(windMS: Vec3): string | null {
  if (![windMS.x, windMS.y, windMS.z].every(Number.isFinite)) return null;
  const { speedMS, fromDeg, upMS } = windForm({ meanMS: windMS, turbulenceSigmaMS: 0, turbulenceTimeS: 1 });
  if (speedMS === 0 && upMS === 0) return null;
  const rising = upMS === 0 ? '' : `, ${Math.abs(upMS).toFixed(1)} m/s ${upMS > 0 ? 'up' : 'down'}`;
  return `wind ${speedMS.toFixed(1)} m/s from ${Math.round(fromDeg) % 360}°${rising}`;
}
