import { FLIGHT_MODE_ALTITUDE, SENSOR_FRESH_GPS, type FlightParams } from '@dronelab/flight-wasm';
import {
  createWind,
  defaultQuadParams,
  fromBinaryAngle,
  rotateInverse,
  specificForceMS2,
  STANDARD_GRAVITY_MS2,
  stepQuad,
  type QuadMotors,
  type QuadParams,
  type QuadState,
  type WindParams,
} from '@dronelab/physics';
import { createImu, idealImuParams, type ImuParams } from '@dronelab/sim-sensors';
import { describe, expect, it } from 'vitest';

import {
  compareQuadSamples,
  createQuadRecording,
  createQuadSim,
  evaluateQuadRun,
  parseQuadRecording,
  runQuadScenario,
  type QuadEvent,
  type QuadEventAt,
  type QuadScenario,
  type QuadSim,
  type QuadTarget,
} from '../src/index';
import { badEstimatorParams } from './fixtures';
import { coreTarget, imuFrame, navScenario, quadOutput, quadRecordingCore, quadScenario as scenario } from './quad-fixtures';

// The fixture runs ticks 0..10; a core aligned from tick a releases the vehicle at tick a + 2.
const finish = (sim: QuadSim) => {
  while (!sim.done) sim.step();
  return sim;
};
const run = (alignedFrom: number, schedule: QuadEventAt[] = [], s: QuadScenario = scenario) =>
  finish(createQuadSim(s, quadRecordingCore(alignedFrom).core, schedule));
const kick = (x: number, y: number, z: number): QuadEvent => ({ kind: 'kick', deltaBodyRateRadS: { x, y, z } });
const withFlight = (flight: Partial<FlightParams>): QuadEvent => ({ kind: 'params', flight: { ...scenario.flight, ...flight } });
const setpoint = (target: Partial<QuadTarget>): QuadEvent => ({ kind: 'setpoint', target: { ...scenario.target, ...target } });
const noisy: ImuParams = { ...idealImuParams, gyroSigmaRadS: 0.1, accelSigmaMS2: 0.2 };
const zero = { x: 0, y: 0, z: 0 };

const start: QuadState = {
  positionM: scenario.initial.positionM,
  velocityMS: zero,
  attitude: scenario.initial.attitude,
  bodyRateRadS: zero,
  thrustN: { motorFrontLeft: 0, motorFrontRight: 0, motorRearRight: 0, motorRearLeft: 0 },
};
const stateOf = ({ positionM, velocityMS, attitude, bodyRateRadS, thrustN }: QuadState): QuadState => ({
  positionM,
  velocityMS,
  attitude,
  bodyRateRadS,
  thrustN,
});
// One controller tick of four physics steps.
const free = (from: QuadState, motors: QuadMotors) => {
  let state = from;
  for (let i = 0; i < 4; i++) state = stepQuad(state, motors, scenario.vehicle, scenario.physicsDtS);
  return state;
};
const held = (from: QuadState, motors: QuadMotors) => ({ ...from, thrustN: free(from, motors).thrustN });

describe('createQuadSim', () => {
  it('advances one controller tick per step and ends after the tick at durationS', () => {
    const sim = createQuadSim(scenario, quadRecordingCore().core);
    expect([sim.tick, sim.done, sim.samples.length]).toEqual([0, false, 0]);

    const first = sim.step();
    expect(first.tS).toBe(0);
    expect(sim.tick).toBe(1);
    expect(sim.samples).toEqual([first]);

    finish(sim);
    expect(sim.tick).toBe(11);
    expect(sim.samples.map((s) => s.tS)).toEqual([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10].map((k) => k * scenario.controlDtS));
  });

  it('refuses to step or take events once the run is over', () => {
    const sim = run(0);
    expect(() => sim.step()).toThrow(/ended at tick 10/);
    expect(() => sim.apply(kick(0.1, 0, 0))).toThrow(/ended at tick 10/);
    expect(sim.events).toEqual([]);
  });

  it('sets the params, resets the core and loads its mission before its first update, which it gives controlDtS', () => {
    const rec = quadRecordingCore();
    finish(createQuadSim(scenario, rec.core));
    expect(rec.log.slice(0, 4)).toEqual(['setParams', 'reset', 'loadMission', 'update']);
    expect(rec.params()).toEqual(scenario.flight);
    expect(rec.missions).toEqual([{ tick: 0, waypoints: [], current: 0 }]);
    expect(rec.calls.map((c) => c.dt)).toEqual(Array(11).fill(scenario.controlDtS));
  });

  it.each([0, 3, 7])('with the core aligned from tick %i, holds the vehicle until releaseS later and not before', (alignedFrom) => {
    const sim = run(alignedFrom);
    const releaseTick = alignedFrom + 2;
    expect(sim.samples.map((s) => s.held)).toEqual(sim.samples.map((_, k) => k < releaseTick));

    // Held, the body stays at rest where it started while the motors follow their commands; from
    // the release it moves with them, held over each tick.
    let expected = start;
    for (const sample of sim.samples) {
      expect(stateOf(sample)).toEqual(expected);
      expected = sample.held ? held(expected, sample.output) : free(expected, sample.output);
    }
    expect(sim.samples[releaseTick]?.positionM).toEqual(scenario.initial.positionM);
    expect(sim.samples[releaseTick + 1]?.positionM).not.toEqual(scenario.initial.positionM);
    expect(sim.samples[releaseTick + 1]?.bodyRateRadS).not.toEqual(zero);
  });

  it('reports whether the next tick reads the vehicle held', () => {
    const sim = createQuadSim(scenario, quadRecordingCore(1).core);
    const held: boolean[] = [];
    while (!sim.done) {
      held.push(sim.held);
      sim.step();
    }
    expect(held).toEqual([true, true, true, false, false, false, false, false, false, false, false]);
  });

  it('reads the held vehicle as still under gravity, and the free one by its rates and specific force', () => {
    const sim = run(0);
    const imu = createImu(scenario.imu.seed);
    for (const s of sim.samples) {
      const specificForceMS2Held = rotateInverse(s.attitude, { x: 0, y: 0, z: -STANDARD_GRAVITY_MS2 });
      const input = { bodyRateRadS: s.bodyRateRadS, specificForceMS2: s.held ? specificForceMS2Held : specificForceMS2(s, scenario.vehicle) };
      expect(s.imu).toEqual(imu.sense(input, idealImuParams));
    }
    // At the release the body is still at rest, but nothing holds it up any more.
    const released = sim.samples[2]!;
    expect(released.held).toBe(false);
    expect(Math.hypot(released.imu.accelMS2.x, released.imu.accelMS2.y, released.imu.accelMS2.z)).not.toBeCloseTo(STANDARD_GRAVITY_MS2, 1);
  });

  it('never releases a vehicle whose core does not align, which fails the run on the flag', () => {
    const sim = run(Number.POSITIVE_INFINITY);
    expect(sim.samples.every((s) => s.held)).toBe(true);
    let expected = start;
    for (const sample of sim.samples) {
      expect(stateOf(sample)).toEqual(expected);
      expected = held(expected, sample.output);
    }
    expect(evaluateQuadRun(sim.samples, scenario.criteria)).toEqual({ passed: false, failures: ['aligned when settled violated at t=0.010 s'] });
    // Never released, it flies no leg of a mission. The fixture core reports waypoint 19 from the
    // start, out of order for a mission loaded at 0.
    const mission = [{ latitudeRad: 0, longitudeRad: 0, altitudeM: 1 }];
    const flown = { ...scenario.criteria, mission: { maxLegS: 1, maxOvershootM: 1 } };
    expect(evaluateQuadRun(sim.samples, flown, { mission, flight: scenario.flight })).toEqual({
      passed: false,
      failures: ['aligned when settled violated at t=0.010 s', 'mission order violated at t=0.000 s', 'mission not completed'],
    });
  });

  it('kicks the body rates of the released vehicle, which the gyro reads from that tick', () => {
    const plain = run(0);
    const kicked = run(0, [{ tick: 4, event: kick(1, -2, 3) }]);
    expect(kicked.samples.slice(0, 4)).toEqual(plain.samples.slice(0, 4));

    const before = plain.samples[4]!;
    const after = kicked.samples[4]!;
    const w = before.bodyRateRadS;
    expect(after.bodyRateRadS).toEqual({ x: w.x + 1, y: w.y - 2, z: w.z + 3 });
    expect(after.imu.gyroRadS).toEqual(after.bodyRateRadS);
    expect([after.positionM, after.velocityMS, after.attitude]).toEqual([before.positionM, before.velocityMS, before.attitude]);
  });

  it('pushes nothing with a kick while held, though the log keeps it, and lands one at the release tick', () => {
    const plain = run(0);
    const whileHeld = run(0, [
      { tick: 0, event: kick(5, 5, 5) },
      { tick: 1, event: kick(5, 5, 5) },
    ]);
    expect(whileHeld.samples).toEqual(plain.samples);
    expect(whileHeld.events).toEqual([
      { tick: 0, event: kick(5, 5, 5) },
      { tick: 1, event: kick(5, 5, 5) },
    ]);

    const atRelease = run(0, [{ tick: 2, event: kick(5, 5, 5) }]);
    expect(atRelease.samples[2]?.bodyRateRadS).toEqual({ x: 5, y: 5, z: 5 });
  });

  it('gives the core the target of a setpoint event from its tick, and keeps it in each sample', () => {
    const rec = quadRecordingCore();
    const next: QuadTarget = { ...scenario.target, rollRad: -0.2, pitchRad: 0.3, yawRateRadS: -1, throttle: 0.7, mode: FLIGHT_MODE_ALTITUDE, latitudeRad: -0.3 };
    const sim = finish(createQuadSim(scenario, rec.core, [{ tick: 3, event: { kind: 'setpoint', target: next } }]));
    const expected = [...Array<QuadTarget>(3).fill(scenario.target), ...Array<QuadTarget>(8).fill(next)];
    expect(rec.calls.map((c) => c.target)).toEqual(expected.map(coreTarget));
    expect(rec.calls[3]?.target).toMatchObject({ mode: FLIGHT_MODE_ALTITUDE, latitudeBam: Math.round(-0.3 / (Math.PI / 2 ** 31)) });
    expect(sim.samples.map((s) => s.target)).toEqual(expected);
    expect(sim.target).toEqual(next);
  });

  it('hands new params to the core before the next tick and keeps them', () => {
    const rec = quadRecordingCore();
    const sim = createQuadSim(scenario, rec.core);
    sim.step();
    const tuned = withFlight({ angleKp: 9 });
    sim.apply(tuned);
    sim.step();

    expect(rec.log).toEqual(['setParams', 'reset', 'loadMission', 'update', 'setParams', 'update']);
    expect(rec.params()).toEqual(tuned.kind === 'params' && tuned.flight);
    expect(sim.params.angleKp).toBe(9);
  });

  it('without the navigation sensors, gives the core the IMU reading alone, never fresh, and keeps it in its sample', () => {
    const rec = quadRecordingCore();
    const sim = finish(createQuadSim({ ...scenario, imu: { seed: 3, params: noisy } }, rec.core));
    expect(rec.calls.map((c) => c.sensors)).toEqual(sim.samples.map((s) => imuFrame(s.imu)));
    const none = { magUt: zero, pressurePa: 0, gps: { latitudeRad: 0, longitudeRad: 0, velocityMS: zero }, fresh: 0 };
    expect(sim.samples.map((s) => s.sensors)).toEqual(Array(11).fill(none));
  });

  it('keeps the whole core output, home turned into radians', () => {
    const sim = run(0);
    expect(sim.samples.at(-1)?.output).toEqual(quadOutput);
    expect(sim.samples.at(-1)?.output.homeLongitudeRad).toBe(fromBinaryAngle(-987_654_321));
  });

  it('switches IMU params from the tick of an imu event, drawing on from the same stream', () => {
    // The fixture's core ignores its sensors, so the state, and the stream, run the same either way.
    const switched = run(0, [{ tick: 2, event: { kind: 'imu', params: noisy } }]);
    const ideal = run(0);
    const noisyFromStart = run(0, [], { ...scenario, imu: { seed: 0, params: noisy } });
    const readings = (sim: QuadSim) => sim.samples.map((s) => s.imu);

    expect(readings(switched).slice(0, 2)).toEqual(readings(ideal).slice(0, 2));
    expect(readings(switched).slice(2)).toEqual(readings(noisyFromStart).slice(2));
    expect(readings(switched)[2]).not.toEqual(readings(ideal)[2]);
    expect(switched.imuParams).toEqual(noisy);
  });

  it('draws the noise from the scenario seed', () => {
    const noisyRun = (seed: number) => run(0, [], { ...scenario, imu: { seed, params: noisy } }).samples;
    expect(noisyRun(5)).toEqual(noisyRun(5));
    expect(noisyRun(5)).not.toEqual(noisyRun(6));
  });

  it('blows from the tick of a wind event on a scenario without wind, and the run replays to a match', () => {
    const breeze: WindParams = { meanMS: { x: 0, y: 3, z: 0 }, turbulenceSigmaMS: 0, turbulenceTimeS: 1 };
    const windy = run(0, [{ tick: 4, event: { kind: 'wind', params: breeze } }]);
    const still = run(0);
    expect(windy.samples.slice(0, 4)).toEqual(still.samples.slice(0, 4));
    expect(windy.samples.map((s) => s.windMS.y)).toEqual([0, 0, 0, 0, 3, 3, 3, 3, 3, 3, 3]);
    expect(windy.samples[4]!.velocityMS).toEqual(still.samples[4]!.velocityMS);
    // Drag pulls the quad along with the air.
    expect(windy.samples[5]!.velocityMS.y).toBeGreaterThan(still.samples[5]!.velocityMS.y);
    expect(windy.windParams).toEqual(breeze);

    const recording = parseQuadRecording(JSON.parse(JSON.stringify(createQuadRecording(scenario, windy))));
    const replayed = runQuadScenario(recording.scenario, quadRecordingCore(0).core, recording.events);
    expect(compareQuadSamples(recording.samples, replayed)).toEqual({ matches: true });
  });

  it('scales a motor from the tick of a motors event, settling it at that share of its thrust', () => {
    // Long enough for the motors' 40 ms lag to settle; the rear right is commanded at 0.6.
    const long = { ...scenario, durationS: 0.4 };
    const weak = { ...scenario.vehicle.motorThrustScale, motorRearRight: 0.5 };
    const scaled = run(0, [{ tick: 4, event: { kind: 'motors', thrustScale: weak } }], long);
    const plain = run(0, [], long);
    const thrust = (sim: QuadSim, motor: keyof QuadMotors) => sim.samples.map((s) => s.thrustN[motor]);

    expect(thrust(scaled, 'motorRearRight').slice(0, 5)).toEqual(thrust(plain, 'motorRearRight').slice(0, 5));
    expect(thrust(scaled, 'motorRearRight')[5]).toBeLessThan(thrust(plain, 'motorRearRight')[5]!);
    expect(scaled.samples.at(-1)!.thrustN.motorRearRight).toBeCloseTo(0.6 * 6 * 0.5, 3);
    expect(plain.samples.at(-1)!.thrustN.motorRearRight).toBeCloseTo(0.6 * 6 * 0.93, 3);
    for (const motor of ['motorFrontLeft', 'motorFrontRight', 'motorRearLeft'] as const) expect(thrust(scaled, motor)).toEqual(thrust(plain, motor));
    expect(scaled.vehicle.motorThrustScale).toEqual(weak);
  });

  it('fails a drop on its touchdown speed, named with the time of the first sample in contact', () => {
    // Level and without thrust, its feet 0.5 m over the ground when released at tick 2: in a vacuum it
    // would land 0.319 s later at 3.13 m/s, and drag takes a little off.
    const drop: QuadScenario = {
      ...scenario,
      durationS: 0.4,
      initial: { ...scenario.initial, attitude: { w: 1, x: 0, y: 0, z: 0 } },
      vehicle: { ...scenario.vehicle, maxThrustN: 0 },
      ground: { zM: scenario.initial.positionM.z + scenario.vehicle.gearHeightM + 0.5, friction: 0.5, groundEffect: false },
    };
    const { samples } = run(0, [], drop);
    expect(evaluateQuadRun(samples, { ...drop.criteria, maxTouchdownSpeedMS: 1 }).failures).toEqual(['touchdown speed violated at t=0.328 s: 3.03 m/s']);
    expect(evaluateQuadRun(samples, { ...drop.criteria, maxTouchdownSpeedMS: 4 }).failures).toEqual([]);
  });

  it('logs each applied event with its tick, as a frozen copy the caller cannot change afterwards', () => {
    const sim = createQuadSim(scenario, quadRecordingCore().core);
    const push = { kind: 'kick' as const, deltaBodyRateRadS: { x: 0.1, y: 0, z: 0 } };
    const target = { ...scenario.target, rollRad: 0.4 };
    const flight = structuredClone(scenario.flight);
    flight.yawRate.kp = 9;

    sim.apply(push);
    sim.step();
    sim.apply({ kind: 'setpoint', target });
    sim.apply({ kind: 'params', flight });
    push.deltaBodyRateRadS.x = 5;
    target.rollRad = 5;
    flight.yawRate.kp = 1;

    expect(sim.events).toEqual([
      { tick: 0, event: kick(0.1, 0, 0) },
      { tick: 1, event: setpoint({ rollRad: 0.4 }) },
      { tick: 1, event: withFlight({ yawRate: { ...scenario.flight.yawRate, kp: 9 } }) },
    ]);
    expect([sim.target.rollRad, sim.params.yawRate.kp]).toEqual([0.4, 9]);
    const [pushed, set, tuned] = sim.events.map(({ event }) => event);
    const frozen = [
      sim.target,
      sim.params,
      sim.params.rollRate,
      sim.params.pitchRate,
      sim.params.yawRate,
      sim.params.attitude,
      sim.params.attitude.magOffsetUt,
      sim.params.position,
      sim.params.navigation,
      sim.params.navigation.velocity,
      sim.params.navigation.climb,
      sim.imuParams,
      sim.mission,
      ...sim.events,
      pushed,
      pushed?.kind === 'kick' && pushed.deltaBodyRateRadS,
      set,
      set?.kind === 'setpoint' && set.target,
      tuned,
      tuned?.kind === 'params' && tuned.flight,
    ];
    expect(frozen.every(Object.isFrozen)).toBe(true);
    expect(set?.kind === 'setpoint' && set.target).toBe(sim.target);
  });

  it('copies the scenario it starts from, so later edits to it change nothing', () => {
    const source = structuredClone(scenario);
    const sim = createQuadSim(source, quadRecordingCore().core);
    source.target.throttle = 0.9;
    source.flight.rollRate.kp = 9;
    source.vehicle.inertiaKgM2.x = 1;
    source.initial.positionM.x = 9;
    source.initial.attitude.w = -source.initial.attitude.w;
    source.imu.params.gyroBiasRadS.x = 1;
    finish(sim);
    expect(sim.samples).toEqual(run(0).samples);
    expect([sim.params, sim.imuParams]).toEqual([scenario.flight, scenario.imu.params]);
  });

  it('applies a schedule at its ticks, in order, exactly as if applied live', () => {
    const schedule: QuadEventAt[] = [
      { tick: 0, event: setpoint({ yawRateRadS: 1 }) },
      { tick: 3, event: kick(0.2, 0, 0) },
      { tick: 3, event: withFlight({ angleKp: 9 }) },
      { tick: 4, event: { kind: 'imu', params: noisy } },
      { tick: 5, event: kick(0, 0.3, 0) },
    ];
    const rec = quadRecordingCore();
    const scheduled = finish(createQuadSim(scenario, rec.core, schedule));

    const live = createQuadSim(scenario, quadRecordingCore().core);
    for (let tick = 0; !live.done; tick++) {
      schedule.filter((e) => e.tick === tick).forEach((e) => live.apply(e.event));
      live.step();
    }

    expect(scheduled.samples).toEqual(live.samples);
    expect(scheduled.samples).not.toEqual(run(0).samples);
    expect(scheduled.events).toEqual(schedule);
    expect(rec.log.slice(0, 8)).toEqual(['setParams', 'reset', 'loadMission', 'update', 'update', 'update', 'setParams', 'update']);
  });

  it('runs the schedule as checked at creation, whatever the caller does to it afterwards', () => {
    const schedule: QuadEventAt[] = [
      { tick: 3, event: kick(0.1, 0, 0) },
      { tick: 4, event: setpoint({ rollRad: 0.3 }) },
    ];
    const expected = run(0, structuredClone(schedule));

    const sim = createQuadSim(scenario, quadRecordingCore().core, schedule);
    schedule[0] = { tick: 2, event: kick(Number.NaN, 0, 0) };
    schedule.push({ tick: 5, event: kick(1, 1, 1) });
    const second = schedule[1]?.event;
    if (second?.kind === 'setpoint') second.target.rollRad = Number.NaN;
    finish(sim);

    expect(sim.samples).toEqual(expected.samples);
    expect(sim.events).toEqual(expected.events);
  });

  it.each([
    ['not a whole tick', [{ tick: 1.5, event: kick(0, 0, 0) }], /schedule\[0\]\.tick/],
    ['NaN', [{ tick: Number.NaN, event: kick(0, 0, 0) }], /schedule\[0\]\.tick/],
    ['negative', [{ tick: -1, event: kick(0, 0, 0) }], /schedule\[0\]\.tick/],
    ['past the last tick', [{ tick: 11, event: kick(0, 0, 0) }], /schedule\[0\]\.tick must be a whole tick in \[0, 10\]/],
    [
      'out of order',
      [
        { tick: 3, event: kick(0, 0, 0) },
        { tick: 2, event: kick(0, 0, 0) },
      ],
      /schedule\[1\]\.tick must be a whole tick in \[3, 10\]/,
    ],
  ])('rejects a schedule with a tick that is %s, before touching the core', (_, schedule, message) => {
    const rec = quadRecordingCore();
    expect(() => createQuadSim(scenario, rec.core, schedule)).toThrow(message);
    expect(rec.log).toEqual([]);
  });

  const LOOPS = ['rollRate', 'pitchRate', 'yawRate'] as const;
  const PID_KEYS = ['kp', 'ki', 'kd', 'iLimit', 'outLimit'] as const;

  it.each<[string, QuadEvent, RegExp]>([
    ...(['x', 'y', 'z'] as const).map((axis): [string, QuadEvent, RegExp] => [
      `a NaN kick on ${axis}`,
      { kind: 'kick', deltaBodyRateRadS: { ...zero, [axis]: Number.NaN } },
      new RegExp(`\\.deltaBodyRateRadS\\.${axis} must be finite, got NaN$`),
    ]),
    ['an infinite kick', kick(0, Number.NEGATIVE_INFINITY, 0), /\.deltaBodyRateRadS\.y must be finite, got -Infinity$/],
    ...(['rollRad', 'pitchRad', 'yawRateRadS', 'throttle'] as const).map((key): [string, QuadEvent, RegExp] => [
      `a NaN ${key} setpoint`,
      setpoint({ [key]: Number.NaN }),
      new RegExp(`\\.target\\.${key} must be finite as float32, got NaN$`),
    ]),
    ['a throttle setpoint past float32', setpoint({ throttle: 1e39 }), /\.target\.throttle must be finite as float32, got 1e\+39$/],
    ...LOOPS.flatMap((loop) =>
      PID_KEYS.map((key): [string, QuadEvent, RegExp] => [
        `a non-finite ${loop}.${key}`,
        withFlight({ [loop]: { ...scenario.flight[loop], [key]: Number.NaN } }),
        new RegExp(`\\.flight\\.${loop}\\.${key} must be finite as float32, got NaN$`),
      ]),
    ),
    ['a rate kp past float32', withFlight({ pitchRate: { ...scenario.flight.pitchRate, kp: 1e39 } }), /\.flight\.pitchRate\.kp must be finite as float32/],
    ...(['angleKp', 'tiltRateLimitRadS', 'dCutoffHz'] as const).flatMap((key) =>
      [-1, Number.NaN, 1e39].map((value): [string, QuadEvent, RegExp] => [
        `${key} = ${value}`,
        withFlight({ [key]: value }),
        new RegExp(`\\.flight\\.${key} must be >= 0 and finite as float32, got ${String(value).replace('+', '\\+')}$`),
      ]),
    ),
    ...badEstimatorParams.map(([what, attitude, message]): [string, QuadEvent, RegExp] => [
      `an estimator ${what}`,
      withFlight({ attitude: { ...scenario.flight.attitude, ...attitude } }),
      new RegExp(`\\.flight\\.attitude\\.${message.source}`),
    ]),
    ['a negative gyro noise', { kind: 'imu', params: { ...noisy, gyroSigmaRadS: -1 } }, /\.params\.gyroSigmaRadS must be >= 0 and finite as float32/],
    ['an unknown kind', { kind: 'gust' } as unknown as QuadEvent, /: unknown kind gust/],
  ])('rejects %s, live or scheduled, without applying it', (_, event, message) => {
    const rec = quadRecordingCore();
    const sim = createQuadSim(scenario, rec.core);
    expect(() => sim.apply(event)).toThrow(new RegExp(`^event${message.source}`));
    expect(sim.events).toEqual([]);
    expect(rec.log).toEqual(['setParams', 'reset', 'loadMission']);

    expect(() => createQuadSim(scenario, quadRecordingCore().core, [{ tick: 0, event }])).toThrow(new RegExp(`^schedule\\[0\\]\\.event${message.source}`));
  });

  const vehicleErrors: [keyof QuadParams | `inertiaKgM2.${'x' | 'y' | 'z'}`, number, string][] = [
    ['massKg', 0, 'scenario.vehicle.massKg must be > 0 and finite, got 0'],
    ['massKg', Number.POSITIVE_INFINITY, 'scenario.vehicle.massKg must be > 0 and finite, got Infinity'],
    ['inertiaKgM2.x', 0, 'scenario.vehicle.inertiaKgM2.x must be > 0 and finite, got 0'],
    ['inertiaKgM2.y', -0.01, 'scenario.vehicle.inertiaKgM2.y must be > 0 and finite, got -0.01'],
    ['inertiaKgM2.z', Number.NaN, 'scenario.vehicle.inertiaKgM2.z must be > 0 and finite, got NaN'],
    ['motorTimeConstantS', 0, 'scenario.vehicle.motorTimeConstantS must be > 0 and finite, got 0'],
    ['gearHeightM', 0, 'scenario.vehicle.gearHeightM must be > 0 and finite, got 0'],
    ['armM', -0.1, 'scenario.vehicle.armM must be >= 0 and finite, got -0.1'],
    ['maxThrustN', Number.NaN, 'scenario.vehicle.maxThrustN must be >= 0 and finite, got NaN'],
    ['yawTorquePerThrustM', -1, 'scenario.vehicle.yawTorquePerThrustM must be >= 0 and finite, got -1'],
    ['dragKgS', Number.POSITIVE_INFINITY, 'scenario.vehicle.dragKgS must be >= 0 and finite, got Infinity'],
  ];

  it.each(vehicleErrors)('rejects a vehicle with %s = %s before touching the core', (key, value, message) => {
    const vehicle = structuredClone(scenario.vehicle);
    if (key.startsWith('inertiaKgM2.')) vehicle.inertiaKgM2[key.slice(-1) as 'x' | 'y' | 'z'] = value;
    else (vehicle as unknown as Record<string, number>)[key] = value;
    const rec = quadRecordingCore();
    expect(() => createQuadSim({ ...scenario, vehicle }, rec.core)).toThrow(new Error(message));
    expect(rec.log).toEqual([]);
  });

  it.each<[string, Partial<QuadScenario>, string | RegExp]>([
    ['a duration that is not a whole number of ticks', { durationS: 0.021 }, /^scenario\.durationS \/ scenario\.controlDtS must be a whole number/],
    ['a control step that is not a whole number of physics steps', { physicsDtS: 0.0007 }, /^scenario\.controlDtS \/ scenario\.physicsDtS must be a whole number/],
    ['a release of no time', { releaseS: 0 }, 'scenario.releaseS must be > 0, got 0'],
    ['a negative release', { releaseS: -0.002 }, 'scenario.releaseS must be > 0, got -0.002'],
    ['a NaN release', { releaseS: Number.NaN }, 'scenario.releaseS must be > 0, got NaN'],
    ['a release that is not a whole number of ticks', { releaseS: 0.003 }, /^scenario\.releaseS \/ scenario\.controlDtS must be a whole number, got 1\.5/],
    [
      'a NaN initial position',
      { initial: { ...scenario.initial, positionM: { x: 0, y: Number.NaN, z: 0 } } },
      'scenario.initial.positionM.y must be finite, got NaN',
    ],
    [
      'an initial attitude that is no rotation',
      { initial: { ...scenario.initial, attitude: { w: 1, x: 0.1, y: 0, z: 0 } } },
      /^scenario\.initial\.attitude must be a unit quaternion, got a norm of 1\.00498/,
    ],
    [
      'a NaN initial attitude',
      { initial: { ...scenario.initial, attitude: { w: Number.NaN, x: 0, y: 0, z: 0 } } },
      'scenario.initial.attitude must be a unit quaternion, got a norm of NaN',
    ],
    ['a NaN target', { target: { ...scenario.target, yawRateRadS: Number.NaN } }, 'scenario.target.yawRateRadS must be finite as float32, got NaN'],
    [
      'a non-finite rate gain',
      { flight: { ...scenario.flight, yawRate: { ...scenario.flight.yawRate, outLimit: Number.NaN } } },
      'scenario.flight.yawRate.outLimit must be finite as float32, got NaN',
    ],
    ['a negative angle gain', { flight: { ...scenario.flight, angleKp: -1 } }, 'scenario.flight.angleKp must be >= 0 and finite as float32, got -1'],
    [
      'a bad estimator window',
      { flight: { ...scenario.flight, attitude: { ...scenario.flight.attitude, alignSamples: 0 } } },
      /^scenario\.flight\.attitude\.alignSamples must be a whole number/,
    ],
    ['a negative IMU noise', { imu: { seed: 0, params: { ...noisy, accelSigmaMS2: -1 } } }, /^scenario\.imu\.params\.accelSigmaMS2 must be >= 0/],
    ['a fractional seed', { imu: { seed: 1.5, params: noisy } }, /^scenario\.imu\.seed must be a whole number in \[0, 4294967295\], got 1\.5$/],
    [
      'its feet below the ground',
      { ground: { zM: scenario.initial.positionM.z, friction: 0.5, groundEffect: false } },
      /^scenario\.initial puts the frame 0\.\d+ m below scenario\.ground$/,
    ],
    [
      // Its yaw slip, 4 b armM² / I_z, is 13500 1/s.
      'a 30 g vehicle on the ground at 0.5 ms',
      {
        vehicle: {
          ...scenario.vehicle,
          massKg: 0.03,
          inertiaKgM2: { x: 1.5e-5, y: 1.5e-5, z: 3e-5 },
          armM: 0.045,
          gearHeightM: 0.02,
          gearStiffnessNM: 15,
          gearDampingNSM: 0.7,
          propRadiusM: 0.02,
        },
        ground: { zM: 0, friction: 0.5, groundEffect: false },
      },
      "scenario.physicsDtS must be at most 0.0000370 s over the ground, where this vehicle's contact settles, got 0.0005",
    ],
    [
      'the default vehicle on the ground at 1 ms',
      { physicsDtS: 0.001, vehicle: defaultQuadParams, ground: { zM: 0, friction: 0.5, groundEffect: false } },
      "scenario.physicsDtS must be at most 0.000687 s over the ground, where this vehicle's contact settles, got 0.001",
    ],
    [
      'the default vehicle on the ground at 1 ms with a jittered loop',
      {
        physicsDtS: 0.001,
        vehicle: defaultQuadParams,
        ground: { zM: 0, friction: 0.5, groundEffect: false },
        controlJitter: { seed: 0, minS: 0.0018, maxS: 0.0035 },
      },
      "scenario.physicsDtS must be at most 0.000687 s over the ground, where this vehicle's contact settles, got 0.001",
    ],
    [
      'a jitter range without a whole physics step',
      { controlJitter: { seed: 0, minS: 0.0021, maxS: 0.0024 } },
      'scenario.controlJitter must span a whole number of physics steps of 0.0005 s, got 0.0021 to 0.0024 s',
    ],
    ['a jitter of no time', { controlJitter: { seed: 0, minS: 0, maxS: 0.002 } }, 'scenario.controlJitter must have 0 < minS <= maxS, both finite, got 0 and 0.002'],
  ])('rejects a scenario with %s before touching the core', (_, change, message) => {
    const rec = quadRecordingCore();
    expect(() => createQuadSim({ ...scenario, ...change }, rec.core)).toThrow(typeof message === 'string' ? new Error(message) : message);
    expect(rec.log).toEqual([]);
  });

  it('accepts params at their bounds', () => {
    const vehicle: QuadParams = { ...scenario.vehicle, armM: 0, maxThrustN: 0, yawTorquePerThrustM: 0, dragKgS: 0 };
    const flight: FlightParams = { ...scenario.flight, angleKp: 0, tiltRateLimitRadS: 0, dCutoffHz: 0 };
    expect(() => createQuadSim({ ...scenario, vehicle, flight, releaseS: scenario.controlDtS }, quadRecordingCore().core)).not.toThrow();
    const ground = { zM: 0, friction: 0, groundEffect: false };
    expect(() => createQuadSim({ ...scenario, vehicle: defaultQuadParams, ground }, quadRecordingCore().core)).not.toThrow();
    const negativeGains = { ...scenario.flight.rollRate, kp: -1, ki: -1, kd: -1, iLimit: -1, outLimit: -1 };
    expect(() => createQuadSim(scenario, quadRecordingCore().core).apply(withFlight({ rollRate: negativeGains }))).not.toThrow();
  });
});

describe('control-loop jitter', () => {
  const jitter = { seed: 1, minS: 0.0018, maxS: 0.0035 };
  const jittered = (change: Partial<QuadScenario> = {}): QuadScenario => ({ ...scenario, durationS: 0.2, controlJitter: jitter, ...change });
  const stepsOf = (sim: QuadSim) => sim.samples.map((s) => Math.round(s.tS / scenario.physicsDtS));

  it('ticks a seeded whole number of physics steps apart, giving the core the time since its last update', () => {
    const rec = quadRecordingCore();
    const steps = stepsOf(finish(createQuadSim(jittered(), rec.core)));
    const gaps = steps.slice(1).map((n, i) => n - steps[i]!);
    // 1.8 to 3.5 ms on 0.5 ms steps: 4 to 7.
    expect(gaps.every((n) => n >= 4 && n <= 7)).toBe(true);
    expect(new Set(gaps).size).toBeGreaterThan(1);
    expect(steps.at(-1)).toBeGreaterThan(400 - 7);
    expect(steps.at(-1)).toBeLessThanOrEqual(400);
    expect(rec.calls.map((c) => c.dt)).toEqual([scenario.controlDtS, ...gaps.map((n) => n * scenario.physicsDtS)]);
    // Aligned from tick 0, released at the first tick at or after 4 ms.
    expect(finish(createQuadSim(jittered(), quadRecordingCore().core)).samples.findIndex((s) => !s.held)).toBe(steps.findIndex((n) => n >= 8));

    expect(stepsOf(finish(createQuadSim(jittered({ imu: { seed: 5, params: noisy } }), quadRecordingCore().core)))).toEqual(steps);
    expect(stepsOf(finish(createQuadSim(jittered({ controlJitter: { ...jitter, seed: 2 } }), quadRecordingCore().core)))).not.toEqual(steps);
  });

  it('draws the wind once per physics step, however many a tick takes', () => {
    const gusty: WindParams = { meanMS: zero, turbulenceSigmaMS: 2, turbulenceTimeS: 0.05 };
    const sim = finish(createQuadSim(jittered({ wind: { seed: 7, params: gusty } }), quadRecordingCore().core));
    // A tick's sample holds the air over its first physics step.
    const reference = createWind(7);
    let drawn = 0;
    let air = zero;
    const expected = stepsOf(sim).map((step) => {
      for (; drawn <= step; drawn++) air = reference.step(gusty, scenario.physicsDtS);
      return air;
    });
    expect(sim.samples.map((s) => s.windMS)).toEqual(expected);
  });

  it('takes a range whose ends are decimal multiples of the physics step', () => {
    // 0.0029 / 0.0001 is 28.999999999999996.
    const rec = quadRecordingCore();
    finish(createQuadSim(jittered({ physicsDtS: 0.0001, controlJitter: { seed: 0, minS: 0.0029, maxS: 0.0029 } }), rec.core));
    expect(new Set(rec.calls.slice(1).map((c) => c.dt))).toEqual(new Set([29 * 0.0001]));
  });

  it('reads a navigation sensor at the first tick at or after each of its periods', () => {
    const sim = finish(createQuadSim({ ...navScenario, controlJitter: jitter }, quadRecordingCore().core));
    const fixes = sim.samples.filter((s) => s.sensors.fresh & SENSOR_FRESH_GPS).map((s) => s.tS);
    const due = [0, 0.1, 0.2, 0.3, 0.4].flatMap((tS) => sim.samples.find((s) => s.tS >= tS - 1e-12)?.tS ?? []);
    expect(fixes.length).toBeGreaterThanOrEqual(4);
    expect(fixes).toEqual(due);
  });
});
