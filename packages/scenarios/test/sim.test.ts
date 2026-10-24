import { stepAxis } from '@dronelab/physics';
import { describe, expect, it } from 'vitest';

import { createAxisSim, type AxisEvent, type AxisEventAt, type AxisSim } from '../src/index';
import { fixedOutput, recordingCore, scenario } from './fixtures';

// The fixture runs ticks 0..5: 0.01 s at 0.002 s per tick, including t = durationS.
const kick = (deltaRollRad: number): AxisEvent => ({ kind: 'disturb', deltaRollRad, deltaRollRateRadS: 0 });
const withKp = (kp: number): AxisEvent => ({ kind: 'params', flight: { ...scenario.flight, roll: { ...scenario.flight.roll, kp } } });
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

  it('adds a disturbance to the state the controller reads at the next tick', () => {
    const rec = recordingCore();
    const sim = createAxisSim(scenario, rec.core);
    sim.step();
    sim.apply({ kind: 'disturb', deltaRollRad: 0.2, deltaRollRateRadS: -1 });
    const sample = sim.step();

    let held = scenario.initial;
    for (let i = 0; i < 4; i++) held = stepAxis(held, fixedOutput, scenario.axis, scenario.physicsDtS);
    const disturbed = { rollRad: held.rollRad + 0.2, rollRateRadS: held.rollRateRadS - 1 };
    expect(rec.calls[1]?.sensors).toEqual(disturbed);
    expect(sample).toMatchObject(disturbed);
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
    const disturbance = { kind: 'disturb' as const, deltaRollRad: 0.1, deltaRollRateRadS: 0 };
    const flight = structuredClone(scenario.flight);
    flight.roll.kp = 9;

    sim.apply(disturbance);
    sim.step();
    sim.step();
    sim.apply({ kind: 'params', flight });
    disturbance.deltaRollRad = 5;
    flight.roll.kp = 1;

    expect(sim.events).toEqual([
      { tick: 0, event: kick(0.1) },
      { tick: 2, event: withKp(9) },
    ]);
    expect(sim.params.roll.kp).toBe(9);
  });

  it('applies a schedule at its ticks, in order, exactly as if applied live', () => {
    const schedule: AxisEventAt[] = [
      { tick: 0, event: kick(0.1) },
      { tick: 3, event: kick(0.2) },
      { tick: 3, event: withKp(9) },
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

  it.each([
    ['a non-finite disturbance angle', { kind: 'disturb', deltaRollRad: Number.NaN, deltaRollRateRadS: 0 }, /disturbance must be finite/],
    ['a non-finite disturbance rate', { kind: 'disturb', deltaRollRad: 0, deltaRollRateRadS: Number.POSITIVE_INFINITY }, /disturbance must be finite/],
    ['a non-finite gain', withKp(Number.NaN), /flight must be finite/],
    ['a non-finite base throttle', { kind: 'params', flight: { ...scenario.flight, baseThrottle: Number.POSITIVE_INFINITY } }, /flight must be finite/],
    ['an unknown kind', { kind: 'gust' } as unknown as AxisEvent, /unknown kind gust/],
  ])('rejects %s, live or scheduled, without applying it', (_, event, message) => {
    const rec = recordingCore();
    const sim = createAxisSim(scenario, rec.core);
    expect(() => sim.apply(event as AxisEvent)).toThrow(message);
    expect(sim.events).toEqual([]);
    expect(rec.log).toEqual(['setParams', 'reset']);

    expect(() => createAxisSim(scenario, recordingCore().core, [{ tick: 0, event: event as AxisEvent }])).toThrow(
      new RegExp(`schedule\\[0\\].*${message.source}`),
    );
  });

  it('rejects non-finite scenario params before touching the core', () => {
    const rec = recordingCore();
    const broken = { ...scenario, flight: { ...scenario.flight, roll: { ...scenario.flight.roll, iLimit: Number.NaN } } };
    expect(() => createAxisSim(broken, rec.core)).toThrow(/scenario\.flight must be finite/);
    expect(rec.log).toEqual([]);
  });
});
