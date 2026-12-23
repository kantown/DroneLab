import { FLIGHT_FLAG_FAILSAFE, FLIGHT_FLAG_UNALIGNED, FLIGHT_MODE_ALTITUDE, FLIGHT_MODE_ANGLE, FLIGHT_MODE_POSITION } from '@dronelab/flight-wasm';
import { geodeticFromNed, multiply, type Quat } from '@dronelab/physics';
import { describe, expect, it } from 'vitest';

import {
  angleFlightParams,
  angleTarget,
  evaluateQuadRun,
  QUAD_SAMPLE_FIELDS,
  quadFlight,
  tiltErrorRad,
  tiltRad,
  type QuadCriteria,
  type QuadSample,
  type QuadEventAt,
  type QuadWaypoint,
} from '../src/index';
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
    windMS: { x: 0, y: 0, z: 0 },
    contact: false,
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

  describe('navigation checks', () => {
    const origin = { latitudeRad: 0.9, longitudeRad: 0.3, altitudeM: 100 };
    const place = (northM: number, eastM: number) => geodeticFromNed(origin, { x: northM, y: eastM, z: 0 });
    const homed = (s: QuadSample): QuadSample => ({ ...s, output: { ...s.output, homeLatitudeRad: origin.latitudeRad, homeLongitudeRad: origin.longitudeRad } });

    // Started at 0, held 5 m up and 5 m from a POSITION target placed 5 m above the start.
    const holding = (): QuadSample[] =>
      passing().map((s, k) => ({
        ...homed(s),
        positionM: { x: 3, y: -4, z: k === 0 ? 0 : -5 },
        target: { ...s.target, mode: FLIGHT_MODE_POSITION, ...place(0, 0), altitudeM: 5 },
      }));
    const held: QuadCriteria = { ...criteria, maxPositionErrorM: 5.01, maxAltitudeErrorM: 0.01, maxEstimateErrorRad: 0.1, maxClimbMS: 1 };
    const moved = (k: number, change: (s: QuadSample) => QuadSample) => holding().map((s, i) => (i === k ? change(s) : s));

    // In ALTITUDE: climbing for five samples, then holding, 0.2 m above where the hold ends at the
    // seventh.
    const stepped = (climbRateMS: number): QuadSample[] =>
      passing().map((s, k) => {
        const upM = k < 5 ? k / 5 : k === 6 ? 1.2 : k === 7 ? 1.1 : 1;
        return { ...s, positionM: { x: 0, y: 0, z: -Math.sign(climbRateMS) * upM }, target: { ...s.target, mode: FLIGHT_MODE_ALTITUDE, climbRateMS: k < 5 ? climbRateMS : 0 } };
      });

    // Two waypoints from home: 1 m north, then 1 m east of it, reached within 0.5 m. Held at the
    // first sample; the core moves on from the first waypoint at 0.006 s and the estimate reaches
    // the second at 0.012 s, 0.1 m short of it.
    const flight = { ...quadFlight, navigation: { ...quadFlight.navigation, acceptanceRadiusM: 0.5 } };
    const mission: QuadWaypoint[] = [
      { ...place(1, 0), altitudeM: 0 },
      { ...place(1, 1), altitudeM: 0 },
    ];
    const ROUTE = [
      [0, 0],
      [0, 0],
      [0.4, 0],
      [0.8, 0],
      [1, 0.2],
      [1, 0.5],
      [1, 0.9],
      [1, 1],
      [1, 1],
      [1, 1],
      [1, 1],
    ] as const;
    const flying = (route: readonly (readonly [number, number])[] = ROUTE): QuadSample[] =>
      passing().map((s, k) => {
        const [x, y] = route[k]!;
        return { ...homed(s), held: k === 0, output: { ...homed(s).output, positionM: { x, y, z: 0 }, missionIndex: k < 3 ? 0 : 1 } };
      });
    const flown: QuadCriteria = { ...criteria, mission: { maxLegS: 0.0061, maxOvershootM: 0.01 } };
    const along = (k: number, at: readonly [number, number]) => ROUTE.map((p, i) => (i === k ? at : p));
    const indexed = (index: (k: number) => number) => flying().map((s, k) => ({ ...s, output: { ...s.output, missionIndex: index(k) } }));
    const loaded = (tick: number, waypoints: QuadWaypoint[], current: number): QuadEventAt[] => [{ tick, event: { kind: 'mission', waypoints, current } }];

    it('passes runs that meet every navigation check', () => {
      expect(evaluateQuadRun(holding(), held, { origin })).toEqual(verdict([]));
      expect(evaluateQuadRun(stepped(1), { ...criteria, maxAltitudeOvershootM: 0.21 })).toEqual(verdict([]));
      expect(evaluateQuadRun(flying(), flown, { mission, flight })).toEqual(verdict([]));
    });

    it('fails a run on each navigation check alone, at the first sample that breaks it', () => {
      const out = (s: QuadSample) => ({ ...s, positionM: { ...s.positionM, x: 3.1 } });
      const sunk = (s: QuadSample) => ({ ...s, positionM: { ...s.positionM, z: -4.98 } });
      const misjudged = (s: QuadSample) => ({ ...s, output: { ...s.output, attitude: about('y', 0.11) } });
      const climbing = (s: QuadSample) => ({ ...s, velocityMS: { x: 0, y: 0, z: -1.01 } });

      expect(evaluateQuadRun(moved(6, out), held, { origin })).toEqual(verdict(['settled position error violated at t=0.012 s']));
      expect(evaluateQuadRun(moved(7, sunk), held, { origin })).toEqual(verdict(['settled altitude error violated at t=0.014 s']));
      expect(evaluateQuadRun(moved(8, misjudged), held, { origin })).toEqual(verdict(['settled estimate error violated at t=0.016 s']));
      expect(evaluateQuadRun(moved(9, climbing), held, { origin })).toEqual(verdict(['settled climb rate violated at t=0.018 s']));
      expect(evaluateQuadRun(stepped(1), { ...criteria, maxAltitudeOvershootM: 0.19 })).toEqual(verdict(['altitude overshoot violated at t=0.012 s']));

      expect(evaluateQuadRun(indexed((k) => (k === 5 ? 0 : k < 3 ? 0 : 1)), flown, { mission, flight })).toEqual(verdict(['mission order violated at t=0.010 s']));
      expect(evaluateQuadRun(indexed((k) => (k < 3 ? 0 : 2)), flown, { mission, flight })).toEqual(verdict(['mission order violated at t=0.006 s']));
      expect(evaluateQuadRun(flying(), { ...flown, mission: { ...flown.mission!, maxLegS: 0.0059 } }, { mission, flight })).toEqual(
        verdict(['mission leg time violated at t=0.012 s']),
      );
      // A leg runs from the release, judged before settledFromS too.
      expect(evaluateQuadRun(flying(), { ...flown, mission: { ...flown.mission!, maxLegS: 0.0039 } }, { mission, flight })).toEqual(
        verdict(['mission leg time violated at t=0.006 s']),
      );
      expect(evaluateQuadRun(flying(along(4, [1.02, 0.2])), flown, { mission, flight })).toEqual(verdict(['mission overshoot violated at t=0.008 s']));
      const short = ROUTE.map(([x, y]) => [x, Math.min(y, 0.5)] as const);
      expect(evaluateQuadRun(flying(short), { ...flown, mission: { ...flown.mission!, maxLegS: 1 } }, { mission, flight })).toEqual(
        verdict(['mission not completed']),
      );
      // Over the last waypoint but 0.6 m under it, outside the radius.
      const under = flying().map((s) => ({ ...s, output: { ...s.output, positionM: { ...s.output.positionM, z: 0.6 } } }));
      expect(evaluateQuadRun(under, { ...flown, mission: { ...flown.mission!, maxLegS: 1 } }, { mission, flight })).toEqual(verdict(['mission not completed']));
    });

    it('judges the position and altitude only in POSITION and from settledFromS', () => {
      const elsewhere = holding().map((s, k) => (k < 5 ? { ...s, positionM: { x: 50, y: 0, z: 0 } } : s));
      expect(evaluateQuadRun(elsewhere, held, { origin })).toEqual(verdict([]));
      const inAngle = holding().map((s, k): QuadSample => (k > 6 ? { ...s, positionM: { x: 50, y: 0, z: 0 }, target: { ...s.target, mode: FLIGHT_MODE_ANGLE } } : s));
      expect(evaluateQuadRun(inAngle, held, { origin })).toEqual(verdict([]));
    });

    it('measures the altitude above where the run starts', () => {
      const lower = holding().map((s) => ({ ...s, positionM: { ...s.positionM, z: s.positionM.z + 1 } }));
      expect(evaluateQuadRun(lower, held, { origin })).toEqual(verdict([]));
    });

    it('judges the overshoot past where the hold ends, in the direction of the climb before it', () => {
      expect(evaluateQuadRun(stepped(-1), { ...criteria, maxAltitudeOvershootM: 0.19 })).toEqual(verdict(['altitude overshoot violated at t=0.012 s']));
      const below = stepped(1).map((s, k) => (k === 6 ? { ...s, positionM: { x: 0, y: 0, z: -0.5 } } : s));
      expect(evaluateQuadRun(below, { ...criteria, maxAltitudeOvershootM: 0.19 })).toEqual(verdict([]));
      // A hold entered from another mode follows no climb, whatever climb rate the target kept.
      const entered = stepped(1).map((s, k): QuadSample => (k < 5 ? { ...s, target: { ...s.target, mode: FLIGHT_MODE_ANGLE } } : s));
      expect(evaluateQuadRun(entered, { ...criteria, maxAltitudeOvershootM: 0.19 })).toEqual(verdict([]));
    });

    it('judges how far past a waypoint the estimate goes along its leg, not across it', () => {
      expect(evaluateQuadRun(flying(along(4, [1, 0.45])), flown, { mission, flight })).toEqual(verdict([]));
      expect(evaluateQuadRun(flying(along(8, [1.3, 1])), flown, { mission, flight })).toEqual(verdict([]));
      expect(evaluateQuadRun(flying(along(8, [1, 1.02])), flown, { mission, flight })).toEqual(verdict(['mission overshoot violated at t=0.016 s']));
    });

    it('takes the way the next leg leads on for no overshoot, whatever its turn', () => {
      const turned = (north: number, east: number): QuadWaypoint[] => [mission[0]!, { ...place(north, east), altitudeM: 0 }];
      const onto = (north: number, east: number) => ROUTE.map(([x, y], k) => (k < 4 ? ([x, 0] as const) : ([1 + (north - 1) * y, east * y] as const)));
      const long = { ...flown, mission: { ...flown.mission!, maxLegS: 1 } };
      for (const [north, east] of [[2, 0], [2, 1], [2, -1], [1, 1], [0, 1]] as const) {
        expect(evaluateQuadRun(flying(onto(north, east)), long, { mission: turned(north, east), flight }), `to ${north}, ${east}`).toEqual(verdict([]));
      }
      // 0.3 m straight on past a turn of 45 degrees, where the leg has gone 0.15 m that way.
      const wide = onto(2, 1).map((p, k) => (k === 5 ? ([1.3, 0] as const) : p));
      expect(evaluateQuadRun(flying(wide), long, { mission: turned(2, 1), flight })).toEqual(verdict(['mission overshoot violated at t=0.010 s']));
    });

    it('takes a leg loaded mid-run past the last waypoint for no overshoot of it', () => {
      const long = { ...flown, mission: { ...flown.mission!, maxLegS: 1 } };
      const sent = [mission[0]!, { ...place(2, 0.5), altitudeM: 0 }];
      const route = ROUTE.map(([x, y], k) => (k < 6 ? ([x, y] as const) : ([Math.min(1 + (k - 5) * 0.25, 2), 0.5] as const)));
      expect(evaluateQuadRun(flying(route), long, { mission, flight, events: loaded(5, sent, 1) })).toEqual(verdict([]));
    });

    it('still counts the overshoot the quad had when a mission is loaded', () => {
      const wide = ROUTE.map((p, k) => (k === 4 ? ([1.005, 0.2] as const) : k === 5 ? ([1.016, 0.5] as const) : p));
      const violated = verdict(['mission overshoot violated at t=0.010 s']);
      expect(evaluateQuadRun(flying(wide), flown, { mission, flight })).toEqual(violated);
      expect(evaluateQuadRun(flying(wide), flown, { mission, flight, events: loaded(5, [...mission], 1) })).toEqual(violated);
    });

    it('takes no overshoot past a leg shorter than the radius, which has no direction', () => {
      // The second waypoint straight above the first: the estimate climbs to it once over the first.
      const above: QuadWaypoint[] = [mission[0]!, { ...mission[0]!, altitudeM: 0.8 }];
      const climbing = flying(ROUTE.map(([x]) => [x, 0] as const)).map((s, k) => ({
        ...s,
        output: { ...s.output, positionM: { ...s.output.positionM, z: -Math.max(0, (k - 3) * 0.2) } },
      }));
      expect(evaluateQuadRun(climbing, flown, { mission: above, flight })).toEqual(verdict([]));
    });

    it('judges a mission loaded mid-run from its tick, flown from the waypoint it names', () => {
      // The first waypoint removed once reached: the one flown next moves down to index 0.
      const removed = indexed((k) => (k === 3 ? 1 : 0));
      expect(evaluateQuadRun(removed, flown, { mission, flight, events: loaded(4, [mission[1]!], 0) })).toEqual(verdict([]));
      expect(evaluateQuadRun(removed, flown, { mission, flight })).toEqual(verdict(['mission order violated at t=0.008 s']));
      const skipped = indexed((k) => (k < 3 ? 0 : k === 3 ? 1 : 2));
      expect(evaluateQuadRun(skipped, flown, { mission, flight, events: loaded(4, [mission[1]!], 0) })).toEqual(verdict(['mission order violated at t=0.008 s']));

      // The second waypoint moved mid-leg from 0.4 m further: its leg starts again at the edit.
      const before = [mission[0]!, { ...place(1, 1.4), altitudeM: 0 }];
      const quick = { ...flown, mission: { ...flown.mission!, maxLegS: 0.0041 } };
      expect(evaluateQuadRun(flying(), quick, { mission: before, flight, events: loaded(5, [...mission], 1) })).toEqual(verdict([]));
      expect(evaluateQuadRun(flying(), quick, { mission, flight })).toEqual(verdict(['mission leg time violated at t=0.012 s']));

      // The leg loaded runs from where the estimate is, not from the waypoint before it, here moved
      // away: past the second waypoint the estimate strays across that leg, not along it.
      const away = [{ ...place(3, 1), altitudeM: 0 }, mission[1]!];
      const strayed = ROUTE.map((p, k) => (k === 4 ? ([0.8, 0.2] as const) : k === 8 ? ([0.7, 1.02] as const) : p));
      expect(evaluateQuadRun(flying(strayed), flown, { mission, flight, events: loaded(4, away, 1) })).toEqual(verdict([]));
    });

    it('flies the last mission loaded in a tick, as Reset loads an edited one at 0', () => {
      const before = [mission[0]!, { ...place(1, 2), altitudeM: 0 }];
      expect(evaluateQuadRun(flying(), flown, { mission: before, flight, events: loaded(0, [...mission], 0) })).toEqual(verdict([]));
      expect(evaluateQuadRun(flying(), flown, { mission: before, flight }).failures).toContain('mission not completed');
    });

    it('flies on from a mission loaded once the last one is done, and has nothing to fly in an empty one', () => {
      const further = [...mission, { ...place(1, 3), altitudeM: 0 }];
      const long = { ...flown, mission: { ...flown.mission!, maxLegS: 1 } };
      expect(evaluateQuadRun(indexed((k) => (k < 3 ? 0 : k < 8 ? 1 : 2)), long, { mission, flight, events: loaded(8, further, 2) })).toEqual(
        verdict(['mission not completed']),
      );
      expect(evaluateQuadRun(flying(), long, { mission, flight, events: loaded(5, [], 0) })).toEqual(verdict(['mission not completed']));
    });

    it('fails a mission never released, with no leg flown', () => {
      const held = flying().map((s) => ({ ...s, held: true }));
      expect(evaluateQuadRun(held, flown, { mission, flight })).toEqual(verdict(['mission not completed']));
    });

    it('fails a run whose criteria need what the context does not give', () => {
      expect(evaluateQuadRun(holding(), held)).toEqual(verdict(['no origin to place the target from']));
      expect(evaluateQuadRun(flying(), flown, { flight })).toEqual(verdict(['no mission to judge']));
      expect(evaluateQuadRun(flying(), flown, { mission })).toEqual(verdict(['no mission to judge']));
      expect(evaluateQuadRun(moved(8, (s) => ({ ...s, output: { ...s.output, attitude: about('y', 0.11) } })), held)).toEqual(
        verdict(['settled estimate error violated at t=0.016 s', 'no origin to place the target from']),
      );
    });
  });
});
