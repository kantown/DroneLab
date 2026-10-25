import { FLIGHT_FLAG_FAILSAFE, FLIGHT_FLAG_UNALIGNED, FLIGHT_MODE_ANGLE } from '@dronelab/flight-wasm';
import { multiply, type Quat } from '@dronelab/physics';
import { describe, expect, it } from 'vitest';

import { angleFlightParams, angleTarget, evaluateQuadRun, QUAD_SAMPLE_FIELDS, tiltErrorRad, tiltRad, type QuadCriteria, type QuadSample } from '../src/index';
import { quadOutput } from './quad-fixtures';

const DEG = Math.PI / 180;
const about = (axis: 'x' | 'y' | 'z', rad: number): Quat => ({ w: Math.cos(rad / 2), x: 0, y: 0, z: 0, [axis]: Math.sin(rad / 2) });
const HEADINGS = [0, 1, -2.5, Math.PI];

describe('tiltRad', () => {
  it.each(HEADINGS)('reads a 120 deg nose-up pitch as a pitch of 120 deg and no roll, at heading %s', (heading) => {
    const tilt = tiltRad(multiply(about('z', heading), about('y', 120 * DEG)));
    expect(tilt.pitchRad).toBeCloseTo(120 * DEG, 12);
    expect(tilt.rollRad).toBeCloseTo(0, 12);
  });

  it.each(HEADINGS)('reads roll and pitch on the heading forward and right axes, at heading %s', (heading) => {
    const swing = { w: Math.cos(Math.hypot(0.3, -0.2) / 2), x: 0, y: 0, z: 0 };
    const s = Math.sin(Math.hypot(0.3, -0.2) / 2) / Math.hypot(0.3, -0.2);
    const tilt = tiltRad(multiply(about('z', heading), { ...swing, x: 0.3 * s, y: -0.2 * s }));
    expect(tilt.rollRad).toBeCloseTo(0.3, 12);
    expect(tilt.pitchRad).toBeCloseTo(-0.2, 12);
  });

  it('reads level, and a turn about world down alone, as no tilt', () => {
    expect(tiltRad({ w: 1, x: 0, y: 0, z: 0 })).toEqual({ rollRad: 0, pitchRad: 0 });
    expect(tiltRad(about('z', 2))).toEqual({ rollRad: 0, pitchRad: 0 });
  });

  it('reads q and -q alike, upside down too', () => {
    const q = multiply(about('z', 1), about('x', 0.4));
    const tilt = tiltRad({ w: -q.w, x: -q.x, y: -q.y, z: -q.z });
    expect(tilt.rollRad).toBeCloseTo(0.4, 12);
    expect(tilt.pitchRad).toBeCloseTo(0, 12);

    // Within the 1e-6 of upside down where the heading is taken as it comes.
    const flipped = { w: -1e-8, x: 0.6, y: 0.8, z: 0 };
    expect(tiltRad(flipped)).toEqual(tiltRad({ w: 1e-8, x: -0.6, y: -0.8, z: 0 }));
  });

  it('reads upside down as a half turn, whatever the heading had been', () => {
    expect(tiltRad(about('x', Math.PI)).rollRad).toBeCloseTo(Math.PI, 12);
    expect(tiltRad({ w: 0, x: 0, y: 1, z: 0 })).toEqual({ rollRad: 0, pitchRad: Math.PI });
    const flipped = tiltRad(multiply(about('z', 0.7), about('y', Math.PI)));
    expect(Math.hypot(flipped.rollRad, flipped.pitchRad)).toBeCloseTo(Math.PI, 6);
  });
});

describe('tiltErrorRad', () => {
  it.each(HEADINGS)('is the angle between the tilt and the target, built on the attitude heading %s', (heading) => {
    const attitude = multiply(about('z', heading), about('x', 0.3));
    expect(tiltErrorRad(attitude, { rollRad: 0.3, pitchRad: 0 })).toBeCloseTo(0, 7);
    expect(tiltErrorRad(attitude, { rollRad: 0.1, pitchRad: 0 })).toBeCloseTo(0.2, 12);
    expect(tiltErrorRad(attitude, { rollRad: 0.3, pitchRad: 0.4 })).toBeGreaterThan(0.39);
    expect(tiltErrorRad(multiply(about('z', heading), about('y', 120 * DEG)), { rollRad: 0, pitchRad: 0 })).toBeCloseTo(120 * DEG, 12);
  });

  it('is at most a half turn, the short way round', () => {
    expect(tiltErrorRad(about('x', Math.PI), { rollRad: 0, pitchRad: 0 })).toBeCloseTo(Math.PI, 12);
    expect(tiltErrorRad({ w: 0, x: 1, y: 0, z: 0 }, { rollRad: 0, pitchRad: 0 })).toBe(Math.PI);
    expect(tiltErrorRad(about('x', 0.9 * Math.PI), { rollRad: -0.9 * Math.PI, pitchRad: 0 })).toBeCloseTo(0.2 * Math.PI, 12);
  });
});

describe('angleTarget and angleFlightParams', () => {
  it('leave at 0 all that M3 had not, angle mode and every navigation param', () => {
    expect(angleTarget({ rollRad: 1, pitchRad: 2, yawRateRadS: 3, throttle: 4 })).toEqual({
      rollRad: 1,
      pitchRad: 2,
      yawRateRadS: 3,
      throttle: 4,
      mode: FLIGHT_MODE_ANGLE,
      climbRateMS: 0,
      latitudeRad: 0,
      longitudeRad: 0,
      altitudeM: 0,
      headingRad: 0,
    });
    const pid = { kp: 1, ki: 2, kd: 3, iLimit: 4, outLimit: 5 };
    const estimator = { kp: 1, ki: 2, biasLimitRadS: 3, alignSamples: 4, alignAccelSpreadMS2: 5, alignGyroSpreadRadS: 6, alignTimeoutS: 7 };
    const m3 = { angleKp: 1, tiltRateLimitRadS: 2, rollRate: pid, pitchRate: pid, yawRate: pid, dCutoffHz: 3, attitude: estimator };
    const off = { kp: 0, ki: 0, kd: 0, iLimit: 0, outLimit: 0 };
    expect(angleFlightParams(m3)).toEqual({
      ...m3,
      attitude: { ...estimator, magKp: 0, magMinHorizontalUt: 0, declinationRad: 0, magOffsetUt: { x: 0, y: 0, z: 0 }, magTimeoutS: 0, compensatedKp: 0 },
      position: { horizontalTauS: 0, verticalTauS: 0, gpsTimeoutS: 0, baroTimeoutS: 0, accelerationCutoffHz: 0 },
      navigation: {
        positionKp: 0,
        velocity: off,
        altitudeKp: 0,
        climb: off,
        hoverThrottle: 0,
        minCollective: 0,
        maxSpeedMS: 0,
        maxClimbMS: 0,
        maxDescentMS: 0,
        maxDescentAccelerationMS2: 0,
        maxTiltRad: 0,
        headingKp: 0,
        maxYawRateRadS: 0,
        acceptanceRadiusM: 0,
      },
    });
  });
});

describe('evaluateQuadRun', () => {
  const criteria: QuadCriteria = { settledFromS: 0.01, maxTiltErrorRad: 0.1, maxYawRateErrorRadS: 0.1 };
  const sample = (tS: number): QuadSample => ({
    tS,
    held: false,
    positionM: { x: 0, y: 0, z: 0 },
    velocityMS: { x: 0, y: 0, z: 0 },
    attitude: { w: 1, x: 0, y: 0, z: 0 },
    bodyRateRadS: { x: 0, y: 0, z: 0 },
    thrustN: { motorFrontLeft: 2, motorFrontRight: 2, motorRearRight: 2, motorRearLeft: 2 },
    target: angleTarget({ rollRad: 0, pitchRad: 0, yawRateRadS: 0, throttle: 0.5 }),
    imu: { gyroRadS: { x: 0, y: 0, z: 0 }, accelMS2: { x: 0, y: 0, z: -9.8 } },
    sensors: { magUt: { x: 0, y: 0, z: 0 }, pressurePa: 0, gps: { latitudeRad: 0, longitudeRad: 0, velocityMS: { x: 0, y: 0, z: 0 } }, fresh: 0 },
    output: quadOutput,
  });
  // t = 0 to 0.02 s; settled from the sixth.
  const passing = () => Array.from({ length: 11 }, (_, k) => sample(k * 0.002));
  const withSample = (k: number, change: (s: QuadSample) => QuadSample) => passing().map((s, i) => (i === k ? change(s) : s));
  const verdict = (failures: string[]) => ({ passed: failures.length === 0, failures });

  it('knows every number a sample holds, by its path', () => {
    const leaves = (value: unknown, path: string): [string, unknown][] =>
      typeof value === 'object' && value !== null
        ? Object.entries(value).flatMap(([key, child]) => leaves(child, path ? `${path}.${key}` : key))
        : [[path, value]];
    // Every value distinct, so a getter that reads the wrong field shows.
    let next = 0;
    const numbered = JSON.parse(JSON.stringify(sample(0)), (_, v: unknown) => (typeof v === 'number' ? ++next : v)) as QuadSample;
    const numbers = leaves(numbered, '').filter(([, v]) => typeof v === 'number');
    expect(QUAD_SAMPLE_FIELDS.map(([path, get]) => [path, get(numbered)])).toEqual(numbers);
  });

  it('passes a run that meets every check, wherever it went', () => {
    expect(evaluateQuadRun(passing(), criteria)).toEqual(verdict([]));
    const far = withSample(7, (s) => ({ ...s, positionM: { x: 1e6, y: -1e6, z: 5e3 }, velocityMS: { x: 30, y: 0, z: -9 } }));
    expect(evaluateQuadRun(far, criteria)).toEqual(verdict([]));
  });

  it.each(QUAD_SAMPLE_FIELDS.map(([path]) => path))('fails a run with %s not finite', (path) => {
    const keys = path.split('.');
    const broken = withSample(2, (s) => {
      const copy = structuredClone(s);
      let target = copy as unknown as Record<string, unknown>;
      for (const key of keys.slice(0, -1)) target = target[key] as Record<string, unknown>;
      target[keys.at(-1)!] = Number.NaN;
      return copy;
    });
    expect(evaluateQuadRun(broken, criteria).failures).toContain(`finite values violated at t=${path === 'tS' ? 'NaN' : '0.004'} s`);
  });

  it('fails a run on each other check alone, at the first sample that breaks it', () => {
    const rolled = (rad: number) => (s: QuadSample) => ({ ...s, attitude: about('x', rad) });
    const motor = (value: number) => (s: QuadSample) => ({ ...s, output: { ...s.output, motorRearLeft: value } });
    const flags = (value: number) => (s: QuadSample) => ({ ...s, output: { ...s.output, flags: value } });
    const yawing = (radS: number) => (s: QuadSample) => ({ ...s, bodyRateRadS: { x: 0, y: 0, z: radS } });

    expect(evaluateQuadRun(withSample(3, motor(1.01)), criteria)).toEqual(verdict(['motors in [0, 1] violated at t=0.006 s']));
    expect(evaluateQuadRun(withSample(3, motor(-0.01)), criteria)).toEqual(verdict(['motors in [0, 1] violated at t=0.006 s']));
    expect(evaluateQuadRun(withSample(1, flags(FLIGHT_FLAG_FAILSAFE)), criteria)).toEqual(verdict(['no failsafe violated at t=0.002 s']));
    expect(evaluateQuadRun(withSample(5, flags(FLIGHT_FLAG_UNALIGNED)), criteria)).toEqual(verdict(['aligned when settled violated at t=0.010 s']));
    expect(evaluateQuadRun(withSample(6, rolled(0.11)), criteria)).toEqual(verdict(['settled tilt error violated at t=0.012 s']));
    expect(evaluateQuadRun(withSample(8, yawing(-0.11)), criteria)).toEqual(verdict(['settled yaw rate error violated at t=0.016 s']));
  });

  it('judges alignment, tilt and yaw rate only from settledFromS', () => {
    const early = passing().map((s, k) =>
      k < 5 ? { ...s, attitude: about('x', 1), bodyRateRadS: { x: 0, y: 0, z: 3 }, output: { ...s.output, flags: FLIGHT_FLAG_UNALIGNED } } : s,
    );
    expect(evaluateQuadRun(early, criteria)).toEqual(verdict([]));
  });

  it('judges the tilt on the true heading and the yaw rate against its target', () => {
    const turning = passing().map((s) => ({
      ...s,
      attitude: multiply(about('z', 2), about('y', 0.2)),
      bodyRateRadS: { x: 0, y: 0, z: 1.05 },
      target: { ...s.target, pitchRad: 0.2, yawRateRadS: 1 },
    }));
    expect(evaluateQuadRun(turning, criteria)).toEqual(verdict([]));
  });

  it('fails a run with no sample at or after settledFromS', () => {
    expect(evaluateQuadRun(passing().slice(0, 5), criteria)).toEqual(verdict(['no samples at or after t=0.01 s']));
  });
});
