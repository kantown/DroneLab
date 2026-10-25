import { stepAxis } from '@dronelab/physics';
import { createImu, idealImuParams, type ImuParams } from '@dronelab/sim-sensors';
import { describe, expect, it } from 'vitest';

import type { EstimatorParams } from '@dronelab/flight-wasm';

import { createAxisSim, type AxisEvent, type AxisEventAt, type AxisSim } from '../src/index';
import { fixedOutput, recordingCore, scenario } from './fixtures';

// The fixture runs ticks 0..5: 0.01 s at 0.002 s per tick, including t = durationS.
const kick = (deltaRollRateRadS: number): AxisEvent => ({ kind: 'disturb', deltaRollRateRadS });
const withKp = (kp: number): AxisEvent => ({ kind: 'params', flight: { ...scenario.flight, roll: { ...scenario.flight.roll, kp } } });
const withAttitude = (attitude: Partial<EstimatorParams>): AxisEvent => ({
  kind: 'params',
  flight: { ...scenario.flight, attitude: { ...scenario.flight.attitude, ...attitude } },
});
const badEstimatorParams: [string, Partial<EstimatorParams>, RegExp][] = [
  ['window of 0', { alignSamples: 0 }, /alignSamples must be a whole number in \[1, 4294967295\], got 0$/],
  ['fractional window', { alignSamples: 2.5 }, /alignSamples must be a whole number in \[1, 4294967295\], got 2\.5$/],
  ['window past uint32', { alignSamples: 2 ** 32 }, /alignSamples must be a whole number in \[1, 4294967295\], got 4294967296$/],
  ['NaN window', { alignSamples: Number.NaN }, /alignSamples must be a whole number/],
  ['negative kp', { kp: -1 }, /kp must be >= 0 and finite as float32, got -1$/],
  ['negative ki', { ki: -0.5 }, /ki must be >= 0 and finite as float32, got -0\.5$/],
  ['ki past float32', { ki: 1e39 }, /ki must be >= 0 and finite as float32, got 1e\+39$/],
  ['negative bias limit', { biasLimitRadS: -0.1 }, /biasLimitRadS must be >= 0 and finite as float32/],
  ['negative accel spread', { alignAccelSpreadMS2: -1 }, /alignAccelSpreadMS2 must be >= 0 and finite as float32/],
  ['negative gyro spread', { alignGyroSpreadRadS: -1 }, /alignGyroSpreadRadS must be >= 0 and finite as float32/],
  ['negative timeout', { alignTimeoutS: -1 }, /alignTimeoutS must be >= 0 and finite as float32/],
  ['NaN timeout', { alignTimeoutS: Number.NaN }, /alignTimeoutS must be >= 0 and finite as float32, got NaN$/],
];
const noisy: ImuParams = { ...idealImuParams, gyroSigmaRadS: 0.1, accelSigmaMS2: 0.2 };
const toNoisy: AxisEvent = { kind: 'imu', params: noisy };
const finish = (sim: AxisSim) => {
  while (!sim.done) sim.step();
  return sim;
};

describe('createAxisSim', () => {
  it('advances one controller tick per step and ends after the tick at durationS', () => {
    const sim = createAxisSim(scenario, recordingCore().core);
    expect([sim.tick, sim.done, sim.samples.length]).toEqual([0, false, 0]);

    const first = sim.step();
    expect(first.tS).toBe(0);
    expect(sim.tick).toBe(1);
    expect(sim.samples).toEqual([first]);

    finish(sim);
    expect(sim.tick).toBe(6);
    expect(sim.samples.map((s) => s.tS)).toEqual([0, 1, 2, 3, 4, 5].map((k) => k * scenario.controlDtS));
  });

  it('refuses to step or take events once the run is over', () => {
    const sim = finish(createAxisSim(scenario, recordingCore().core));
    expect(() => sim.step()).toThrow(/ended at tick 5/);
    expect(() => sim.apply(kick(0.1))).toThrow(/ended at tick 5/);
    expect(sim.events).toEqual([]);
  });

  it('kicks the roll rate, which the gyro reads at the next tick, and leaves the angle', () => {
    const rec = recordingCore();
    const sim = createAxisSim(scenario, rec.core);
    sim.step();
    sim.apply(kick(-1));
    const sample = sim.step();

    let held = scenario.initial;
    for (let i = 0; i < 4; i++) held = stepAxis(held, fixedOutput, scenario.axis, scenario.physicsDtS);
    const kicked = { rollRad: held.rollRad, rollRateRadS: held.rollRateRadS - 1 };
    expect(sample).toMatchObject(kicked);
    expect(rec.calls[1]?.sensors.gyroRadS.x).toBe(kicked.rollRateRadS);
  });

  it('gives the controller the IMU reading and nothing else, and keeps it in its sample', () => {
    const params = { ...idealImuParams, gyroBiasRadS: { x: 0.25, y: 0, z: 0 } };
    const rec = recordingCore();
    const sample = createAxisSim({ ...scenario, imu: { seed: 0, params } }, rec.core).step();

    expect(sample.imu).toEqual(createImu(0).read(scenario.initial, params));
    expect(rec.calls[0]?.sensors).toEqual(sample.imu);
    expect(sample).toMatchObject(scenario.initial);
  });

  it('switches IMU params from the tick of an imu event, drawing on from the same stream', () => {
    // The fixture's core ignores its sensors, so the state, and the stream, run the same either way.
    const switched = finish(createAxisSim(scenario, recordingCore().core, [{ tick: 2, event: toNoisy }]));
    const ideal = finish(createAxisSim(scenario, recordingCore().core));
    const noisyFromStart = finish(createAxisSim({ ...scenario, imu: { seed: 0, params: noisy } }, recordingCore().core));
    const readings = (sim: AxisSim) => sim.samples.map((s) => s.imu);

    expect(readings(switched).slice(0, 2)).toEqual(readings(ideal).slice(0, 2));
    expect(readings(switched).slice(2)).toEqual(readings(noisyFromStart).slice(2));
    expect(readings(switched)[2]).not.toEqual(readings(ideal)[2]);
    expect(switched.imuParams).toEqual(noisy);
    expect(switched.params).toEqual(scenario.flight);
  });

  it('draws the noise from the scenario seed', () => {
    const run = (seed: number) => finish(createAxisSim({ ...scenario, imu: { seed, params: noisy } }, recordingCore().core)).samples;
    expect(run(5)).toEqual(run(5));
    expect(run(5)).not.toEqual(run(6));
  });

  it('hands new params to the core before the next tick and keeps them', () => {
    const rec = recordingCore();
    const sim = createAxisSim(scenario, rec.core);
    sim.step();
    const tuned = { ...scenario.flight, roll: { ...scenario.flight.roll, kp: 9 } };
    sim.apply({ kind: 'params', flight: tuned });
    sim.step();

    expect(rec.log).toEqual(['setParams', 'reset', 'update', 'setParams', 'update']);
    expect(rec.params()).toEqual(tuned);
    expect(sim.params).toEqual(tuned);
  });

  it('logs each applied event with its tick, as a copy the caller cannot change afterwards', () => {
    const sim = createAxisSim(scenario, recordingCore().core);
    const disturbance = { kind: 'disturb' as const, deltaRollRateRadS: 0.1 };
    const flight = structuredClone(scenario.flight);
    flight.roll.kp = 9;

    sim.apply(disturbance);
    sim.step();
    sim.step();
    sim.apply({ kind: 'params', flight });
    disturbance.deltaRollRateRadS = 5;
    flight.roll.kp = 1;

    expect(sim.events).toEqual([
      { tick: 0, event: kick(0.1) },
      { tick: 2, event: withKp(9) },
    ]);
    expect(sim.params.roll.kp).toBe(9);
  });

  it('hands out params and logged events frozen, so editing them cannot rewrite what the core ran', () => {
    const sim = createAxisSim(scenario, recordingCore().core);
    expect(() => {
      sim.params.roll.kp = 2;
    }).toThrow(TypeError);
    expect(() => {
      sim.params.attitude.kp = 9;
    }).toThrow(TypeError);
    expect(scenario.flight.roll.kp).toBe(1);

    sim.apply(withKp(9));
    sim.apply(kick(0.1));
    const [params, disturbance] = sim.events;
    const bias = { x: 1, y: 2, z: 3 };
    sim.apply({ kind: 'imu', params: { ...noisy, gyroBiasRadS: bias } });
    bias.x = 9;
    expect(sim.imuParams.gyroBiasRadS).toEqual({ x: 1, y: 2, z: 3 });
    expect([sim.imuParams, sim.imuParams.gyroBiasRadS, sim.imuParams.accelBiasMS2].every(Object.isFrozen)).toBe(true);
    expect(sim.events[2]?.event.kind === 'imu' && sim.events[2].event.params).toBe(sim.imuParams);
    expect(() => {
      sim.params.roll.kp = 2;
    }).toThrow(TypeError);
    expect(() => {
      if (params?.event.kind === 'params') params.event.flight.baseThrottle = 0;
    }).toThrow(TypeError);
    expect(() => {
      if (disturbance) disturbance.tick = 4;
    }).toThrow(TypeError);
    expect(sim.events.slice(0, 2)).toEqual([
      { tick: 0, event: withKp(9) },
      { tick: 0, event: kick(0.1) },
    ]);
  });

  it('hands out the scenario IMU params as a frozen copy', () => {
    const source = structuredClone({ ...scenario, imu: { seed: 0, params: noisy } });
    const sim = createAxisSim(source, recordingCore().core);
    source.imu.params.gyroBiasRadS.x = 4;
    expect(sim.imuParams).toEqual(noisy);
    expect([sim.imuParams, sim.imuParams.gyroBiasRadS, sim.imuParams.accelBiasMS2].every(Object.isFrozen)).toBe(true);
  });

  it('runs the schedule as checked at creation, whatever the caller does to it afterwards', () => {
    const schedule: AxisEventAt[] = [
      { tick: 1, event: kick(0.1) },
      { tick: 3, event: withKp(9) },
    ];
    const expected = finish(createAxisSim(scenario, recordingCore().core, structuredClone(schedule)));

    const sim = createAxisSim(scenario, recordingCore().core, schedule);
    schedule[0] = { tick: 2, event: kick(Number.NaN) };
    schedule.push({ tick: 4, event: kick(1) });
    const second = schedule[1]?.event;
    if (second?.kind === 'params') second.flight.roll.kp = Number.NaN;
    finish(sim);

    expect(sim.samples).toEqual(expected.samples);
    expect(sim.events).toEqual(expected.events);
  });

  it('applies a schedule at its ticks, in order, exactly as if applied live', () => {
    const schedule: AxisEventAt[] = [
      { tick: 0, event: kick(0.1) },
      { tick: 3, event: kick(0.2) },
      { tick: 3, event: withKp(9) },
      { tick: 4, event: toNoisy },
      { tick: 5, event: kick(0.3) },
    ];
    const rec = recordingCore();
    const scheduled = finish(createAxisSim(scenario, rec.core, schedule));

    const live = createAxisSim(scenario, recordingCore().core);
    for (let tick = 0; !live.done; tick++) {
      schedule.filter((e) => e.tick === tick).forEach((e) => live.apply(e.event));
      live.step();
    }

    expect(scheduled.samples).toEqual(live.samples);
    expect(scheduled.samples).not.toEqual(finish(createAxisSim(scenario, recordingCore().core)).samples);
    expect(scheduled.events).toEqual(schedule);
    expect(rec.log.slice(0, 7)).toEqual(['setParams', 'reset', 'update', 'update', 'update', 'setParams', 'update']);
  });

  it.each([
    ['not a whole tick', [{ tick: 1.5, event: kick(0) }], /schedule\[0\]\.tick/],
    ['NaN', [{ tick: Number.NaN, event: kick(0) }], /schedule\[0\]\.tick/],
    ['negative', [{ tick: -1, event: kick(0) }], /schedule\[0\]\.tick/],
    ['past the last tick', [{ tick: 6, event: kick(0) }], /schedule\[0\]\.tick must be a whole tick in \[0, 5\]/],
    [
      'out of order',
      [
        { tick: 3, event: kick(0) },
        { tick: 2, event: kick(0) },
      ],
      /schedule\[1\]\.tick must be a whole tick in \[3, 5\]/,
    ],
  ])('rejects a schedule with a tick that is %s, before touching the core', (_, schedule, message) => {
    const rec = recordingCore();
    expect(() => createAxisSim(scenario, rec.core, schedule)).toThrow(message);
    expect(rec.log).toEqual([]);
  });

  it.each<[string, AxisEvent, RegExp]>([
    ['a NaN kick', kick(Number.NaN), /disturbance must be finite/],
    ['an infinite kick', kick(Number.POSITIVE_INFINITY), /disturbance must be finite/],
    ...(['kp', 'ki', 'kd', 'iLimit', 'outLimit'] as const).map((field): [string, AxisEvent, RegExp] => [
      `a non-finite ${field}`,
      { kind: 'params', flight: { ...scenario.flight, roll: { ...scenario.flight.roll, [field]: Number.NaN } } },
      /flight must be finite/,
    ]),
    ['a non-finite base throttle', { kind: 'params', flight: { ...scenario.flight, baseThrottle: Number.POSITIVE_INFINITY } }, /flight must be finite/],
    ['a kp that overflows float32', { kind: 'params', flight: { ...scenario.flight, roll: { ...scenario.flight.roll, kp: 1e39 } } }, /flight must be finite as float32/],
    ...badEstimatorParams.map(([what, attitude, message]): [string, AxisEvent, RegExp] => [
      `an estimator ${what}`,
      withAttitude(attitude),
      new RegExp(`flight\\.attitude\\.${message.source}`),
    ]),
    ['a negative gyro noise', { kind: 'imu', params: { ...noisy, gyroSigmaRadS: -1 } }, /params\.gyroSigmaRadS must be >= 0 and finite as float32/],
    ['an accel bias past float32', { kind: 'imu', params: { ...noisy, accelBiasMS2: { x: 0, y: 1e39, z: 0 } } }, /params\.accelBiasMS2\.y must be finite as float32/],
    ['an unknown kind', { kind: 'gust' } as unknown as AxisEvent, /unknown kind gust/],
  ])('rejects %s, live or scheduled, without applying it', (_, event, message) => {
    const rec = recordingCore();
    const sim = createAxisSim(scenario, rec.core);
    expect(() => sim.apply(event)).toThrow(message);
    expect(sim.events).toEqual([]);
    expect(rec.log).toEqual(['setParams', 'reset']);

    expect(() => createAxisSim(scenario, recordingCore().core, [{ tick: 0, event }])).toThrow(
      new RegExp(`schedule\\[0\\].*${message.source}`),
    );
  });

  it.each([
    ['a negative noise', { seed: 0, params: { ...noisy, accelSigmaMS2: -1 } }, /^scenario\.imu\.params\.accelSigmaMS2 must be >= 0/],
    ['a non-finite bias', { seed: 0, params: { ...noisy, gyroBiasRadS: { x: 0, y: 0, z: Number.NaN } } }, /^scenario\.imu\.params\.gyroBiasRadS\.z must be finite/],
    ['a fractional seed', { seed: 1.5, params: noisy }, /^scenario\.imu\.seed must be a whole number in \[0, 4294967295\], got 1\.5$/],
  ])('rejects a scenario IMU with %s before touching the core', (_, imu, message) => {
    const rec = recordingCore();
    expect(() => createAxisSim({ ...scenario, imu }, rec.core)).toThrow(message);
    expect(rec.log).toEqual([]);
  });

  it('rejects non-finite scenario params before touching the core', () => {
    const rec = recordingCore();
    const broken = { ...scenario, flight: { ...scenario.flight, roll: { ...scenario.flight.roll, iLimit: Number.NaN } } };
    expect(() => createAxisSim(broken, rec.core)).toThrow(/scenario\.flight must be finite/);
    expect(rec.log).toEqual([]);
  });

  it.each(badEstimatorParams)('rejects a scenario estimator %s before touching the core', (_, attitude, message) => {
    const rec = recordingCore();
    const broken = { ...scenario, flight: { ...scenario.flight, attitude: { ...scenario.flight.attitude, ...attitude } } };
    expect(() => createAxisSim(broken, rec.core)).toThrow(new RegExp(`^scenario\\.flight\\.attitude\\.${message.source}`));
    expect(rec.log).toEqual([]);
  });

  it('accepts estimator params at their bounds', () => {
    const edge: EstimatorParams = {
      kp: 0,
      ki: 0,
      biasLimitRadS: 0,
      alignSamples: 1,
      alignAccelSpreadMS2: 0,
      alignGyroSpreadRadS: 0,
      alignTimeoutS: 0,
    };
    expect(() => createAxisSim({ ...scenario, flight: { ...scenario.flight, attitude: edge } }, recordingCore().core)).not.toThrow();
    expect(() => createAxisSim(scenario, recordingCore().core).apply(withAttitude({ alignSamples: 2 ** 32 - 1 }))).not.toThrow();
  });
});
