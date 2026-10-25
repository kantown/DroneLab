import {
  FLIGHT_MISSION_CAPACITY,
  FLIGHT_MODE_MISSION,
  SENSOR_FRESH_BARO,
  SENSOR_FRESH_GPS,
  SENSOR_FRESH_MAG,
  type FlightMode,
  type FlightParams,
} from '@dronelab/flight-wasm';
import { fromBinaryAngle, toBinaryAngle } from '@dronelab/physics';
import {
  createBarometer,
  createGps,
  createMagnetometer,
  dipoleField,
  hmc5883lMagParams,
  ms5611BaroParams,
  neoM8GpsParams,
  type BaroParams,
  type GpsParams,
  type MagParams,
} from '@dronelab/sim-sensors';
import { describe, expect, it } from 'vitest';

import { createQuadSim, QUAD_SENSOR_RATES_HZ, type QuadEvent, type QuadEventAt, type QuadScenario, type QuadSim, type QuadWaypoint } from '../src/index';
import { navScenario as scenario, quadRecordingCore, quadScenario } from './quad-fixtures';

const finish = (sim: QuadSim) => {
  while (!sim.done) sim.step();
  return sim;
};
const run = (s: QuadScenario = scenario, schedule: QuadEventAt[] = []) => {
  const rec = quadRecordingCore();
  return { ...rec, sim: finish(createQuadSim(s, rec.core, schedule)) };
};
const at = (tick: number, event: QuadEvent): QuadEventAt => ({ tick, event });
const without = (s: QuadScenario, ...keys: ('origin' | 'gps' | 'baro' | 'mag')[]): QuadScenario => {
  const copy = { ...s };
  for (const key of keys) delete copy[key];
  return copy;
};
const SENSORS = ['gps', 'baro', 'mag'] as const;
const origin = scenario.origin!;
const zero = { x: 0, y: 0, z: 0 };
// The fixture core ignores its sensors, so the state, and every stream, run the same whatever they
// read.
const fieldUt = dipoleField(origin.latitudeRad, origin.longitudeRad).fieldUt;
const EVERY = { gps: 50, baro: 10, mag: 5 };
const outage = <P>(params: P, on: boolean) => ({ ...params, outage: on });

describe('the navigation sensors', () => {
  it('read at 10, 50 and 100 Hz, every 50, 10 and 5 ticks at 500 Hz', () => {
    expect(QUAD_SENSOR_RATES_HZ).toEqual({ gps: 10, baro: 50, mag: 100 });
    expect(Object.isFrozen(QUAD_SENSOR_RATES_HZ)).toBe(true);
  });

  it('each read at its rate, which the core sees fresh exactly once, in the tick it is taken', () => {
    const { sim, calls } = run();
    const expected = (tick: number) =>
      (tick % EVERY.mag === 0 ? SENSOR_FRESH_MAG : 0) | (tick % EVERY.baro === 0 ? SENSOR_FRESH_BARO : 0) | (tick % EVERY.gps === 0 ? SENSOR_FRESH_GPS : 0);
    expect(calls.map((c) => c.sensors.fresh)).toEqual(calls.map((_, tick) => expected(tick)));
    expect(sim.samples.map((s) => s.sensors.fresh)).toEqual(calls.map((_, tick) => expected(tick)));
    expect(calls.filter((c) => c.sensors.fresh & SENSOR_FRESH_GPS)).toHaveLength(5);
  });

  it('read the true state, relative to the origin, from their own seeds and params', () => {
    const { sim, calls } = run();
    const gps = createGps(1, origin, 0.1);
    const baro = createBarometer(2);
    const mag = createMagnetometer(3);
    let [fix, pressure, field] = [calls[0]!.sensors.gps, 0, zero];
    for (const [tick, s] of sim.samples.entries()) {
      if (tick % EVERY.gps === 0) fix = gps.sense({ positionM: s.positionM, velocityMS: s.velocityMS }, neoM8GpsParams)!;
      if (tick % EVERY.baro === 0) pressure = baro.sense({ altitudeM: origin.altitudeM - s.positionM.z }, ms5611BaroParams)!.pressurePa;
      if (tick % EVERY.mag === 0) field = mag.sense({ attitude: s.attitude, fieldUt }, hmc5883lMagParams)!.fieldUt;
      // Between readings the core is given the latest again.
      const { magUt, pressurePa, gps: frameFix } = calls[tick]!.sensors;
      expect([magUt, pressurePa, frameFix]).toEqual([field, pressure, fix]);
      expect(s.sensors).toMatchObject({ magUt: field, pressurePa: pressure });
      expect(s.sensors.gps).toEqual({ latitudeRad: fromBinaryAngle(fix.latitudeBam), longitudeRad: fromBinaryAngle(fix.longitudeBam), velocityMS: fix.velocityMS });
    }
    // The run moved, so the readings did too.
    expect(sim.samples.at(-1)?.sensors.pressurePa).not.toBe(sim.samples[0]?.sensors.pressurePa);
    expect(sim.samples.at(-1)?.sensors.gps).not.toEqual(sim.samples[0]?.sensors.gps);
  });

  it.each(['gps', 'baro', 'mag'] as const)('without the %s, never marks it fresh and gives the core zeros for it', (left) => {
    const { calls } = run(without(scenario, left));
    const bit = { gps: SENSOR_FRESH_GPS, baro: SENSOR_FRESH_BARO, mag: SENSOR_FRESH_MAG }[left];
    expect(calls.every((c) => (c.sensors.fresh & bit) === 0)).toBe(true);
    expect(calls.some((c) => c.sensors.fresh !== 0)).toBe(true);
    const values = calls.map(({ sensors }) => ({ gps: sensors.gps, baro: sensors.pressurePa, mag: sensors.magUt })[left]);
    const none = { gps: { latitudeBam: 0, longitudeBam: 0, velocityMS: zero }, baro: 0, mag: zero }[left];
    expect(values.every((v) => JSON.stringify(v) === JSON.stringify(none))).toBe(true);
  });

  it.each(SENSORS)('with the %s in outage from the start, never marks it fresh and gives the core zeros for it', (sensor) => {
    const { calls } = run({ ...scenario, [sensor]: { ...scenario[sensor]!, params: outage(scenario[sensor]!.params, true) } });
    const bit = { gps: SENSOR_FRESH_GPS, baro: SENSOR_FRESH_BARO, mag: SENSOR_FRESH_MAG }[sensor];
    expect(calls.every((c) => (c.sensors.fresh & bit) === 0)).toBe(true);
    const values = calls.map(({ sensors }) => ({ gps: sensors.gps, baro: sensors.pressurePa, mag: sensors.magUt })[sensor]);
    const none = { gps: { latitudeBam: 0, longitudeBam: 0, velocityMS: zero }, baro: 0, mag: zero }[sensor];
    expect(values.every((v) => JSON.stringify(v) === JSON.stringify(none))).toBe(true);
  });

  it('run without an origin when no sensor needs one, mission included', () => {
    expect(run(without(scenario, 'origin', ...SENSORS)).sim.samples).toHaveLength(201);
  });

  it('draw from the scenario seeds', () => {
    const readings = (s: QuadScenario) => run(s).sim.samples.map((sample) => sample.sensors);
    expect(readings(scenario)).toEqual(readings(scenario));
    for (const sensor of ['gps', 'baro', 'mag'] as const) {
      const reseeded = { ...scenario, [sensor]: { ...scenario[sensor]!, seed: 9 } };
      expect(readings(reseeded)).not.toEqual(readings(scenario));
    }
  });
});

describe('a sensor event', () => {
  const unbroken = run();

  it.each<[string, QuadEvent, QuadEvent, number, number, number, keyof typeof EVERY]>([
    ['GPS', { kind: 'gps', params: outage(neoM8GpsParams, true) }, { kind: 'gps', params: neoM8GpsParams }, 30, 120, SENSOR_FRESH_GPS, 'gps'],
    ['barometer', { kind: 'baro', params: outage(ms5611BaroParams, true) }, { kind: 'baro', params: ms5611BaroParams }, 20, 41, SENSOR_FRESH_BARO, 'baro'],
    ['magnetometer', { kind: 'mag', params: outage(hmc5883lMagParams, true) }, { kind: 'mag', params: hmc5883lMagParams }, 13, 27, SENSOR_FRESH_MAG, 'mag'],
  ])('with an outage of the %s stops its readings, which resume as an unbroken run when it ends', (_, off, on, from, to, bit, sensor) => {
    const { sim, calls } = run(scenario, [at(from, off), at(to, on)]);
    const every = EVERY[sensor];
    const due = (tick: number) => tick % every === 0;
    const fresh = calls.map((c, tick) => due(tick) && (c.sensors.fresh & bit) !== 0);
    expect(fresh).toEqual(calls.map((_, tick) => due(tick) && (tick < from || tick >= to)));
    // Meanwhile the core is given the last reading again, not fresh, up to the first reading after.
    const value = (s: (typeof sim.samples)[number]) => [s.sensors.gps, s.sensors.pressurePa, s.sensors.magUt][SENSORS.indexOf(sensor)];
    const [last, resumed] = [Math.floor((from - 1) / every) * every, Math.ceil(to / every) * every];
    for (let tick = from; tick < resumed; tick++) expect(value(sim.samples[tick]!)).toEqual(value(unbroken.sim.samples[last]!));
    expect(sim.samples.slice(resumed).map(value)).toEqual(unbroken.sim.samples.slice(resumed).map(value));
    expect(sim.events).toEqual([at(from, off), at(to, on)]);
  });

  it.each<[keyof typeof EVERY, GpsParams | BaroParams | MagParams]>([
    ['gps', { ...neoM8GpsParams, positionSigmaM: 3 }],
    ['baro', { ...ms5611BaroParams, offsetPa: -40 }],
    ['mag', { ...hmc5883lMagParams, offsetUt: { x: 5, y: -2, z: 1 } }],
  ])('for the %s switches its params from its tick, drawing on from the same stream', (sensor, params) => {
    // Tick 100 reads all three.
    const switched = run(scenario, [at(100, { kind: sensor, params } as QuadEvent)]);
    const throughout = run({ ...scenario, [sensor]: { ...scenario[sensor]!, params } });
    const readings = (r: typeof switched) => r.sim.samples.map((s) => s.sensors);
    expect(readings(switched).slice(0, 100)).toEqual(readings(unbroken).slice(0, 100));
    expect(readings(switched).slice(100)).toEqual(readings(throughout).slice(100));
    expect(readings(switched)[100]).not.toEqual(readings(unbroken)[100]);
    expect(switched.sim[`${sensor}Params`]).toEqual(params);
  });

  it.each<[QuadEvent, string]>([
    [{ kind: 'gps', params: neoM8GpsParams }, 'event.kind is "gps", but the scenario has no GPS'],
    [{ kind: 'baro', params: ms5611BaroParams }, 'event.kind is "baro", but the scenario has no barometer'],
    [{ kind: 'mag', params: hmc5883lMagParams }, 'event.kind is "mag", but the scenario has no magnetometer'],
  ])('is refused for a sensor the scenario has not, or gained only after the start: %j', (event, message) => {
    const source = structuredClone(quadScenario);
    const sim = createQuadSim(source, quadRecordingCore().core);
    Object.assign(source, structuredClone(scenario));
    expect(() => sim.apply(event)).toThrow(new Error(message));
    expect(sim.events).toEqual([]);
    expect([sim.gpsParams, sim.baroParams, sim.magParams]).toEqual([undefined, undefined, undefined]);
    expect(() => createQuadSim(quadScenario, quadRecordingCore().core, [at(0, event)])).toThrow(new Error(message.replace(/^event/, 'schedule[0].event')));
  });

  it.each<[QuadEvent, RegExp]>([
    [{ kind: 'gps', params: { ...neoM8GpsParams, driftTimeS: 0 } }, /^event\.params\.driftTimeS must be > 0/],
    [{ kind: 'gps', params: { ...neoM8GpsParams, outage: 1 as unknown as boolean } }, /^event\.params\.outage must be a boolean, got 1$/],
    [{ kind: 'baro', params: { ...ms5611BaroParams, sigmaPa: -1 } }, /^event\.params\.sigmaPa must be >= 0/],
    [{ kind: 'mag', params: { ...hmc5883lMagParams, offsetUt: { x: 0, y: 0, z: Number.NaN } } }, /^event\.params\.offsetUt\.z must be finite/],
  ])('with bad params is refused, live or scheduled, without applying it: %j', (event, message) => {
    const sim = createQuadSim(scenario, quadRecordingCore().core);
    expect(() => sim.apply(event)).toThrow(message);
    expect(sim.events).toEqual([]);
    expect(() => createQuadSim(scenario, quadRecordingCore().core, [at(0, event)])).toThrow(new RegExp(message.source.replace('^event', '^schedule\\[0\\]\\.event')));
  });

  it.each(SENSORS)('for the %s is logged as a frozen copy, and so are the params the sim holds', (sensor) => {
    const sim = createQuadSim(scenario, quadRecordingCore().core);
    const original = { gps: neoM8GpsParams, baro: ms5611BaroParams, mag: hmc5883lMagParams }[sensor];
    const params = structuredClone(original);
    sim.apply({ kind: sensor, params } as QuadEvent);
    params.outage = true;
    if ('offsetUt' in params) params.offsetUt.x = 9;
    const [{ event }] = sim.events as [QuadEventAt];
    expect(event).toEqual({ kind: sensor, params: original });
    expect({ gps: sim.gpsParams, baro: sim.baroParams, mag: sim.magParams }[sensor]).toEqual(original);
    const held = [sim.gpsParams, sim.baroParams, sim.magParams, sim.magParams?.offsetUt, event, 'params' in event && event.params];
    expect(held.every(Object.isFrozen)).toBe(true);
  });
});

const bam = ({ latitudeRad, longitudeRad, altitudeM }: QuadWaypoint) => ({
  latitudeBam: toBinaryAngle(latitudeRad),
  longitudeBam: toBinaryAngle(longitudeRad),
  altitudeM,
});
const route = (n: number): QuadWaypoint[] => Array.from({ length: n }, (_, i) => ({ latitudeRad: 0.9 + i * 1e-5, longitudeRad: 0.3 - i * 1e-5, altitudeM: 5 + i }));

describe('the mission', () => {
  it("of the scenario loads into the core before the first tick, and a mission event's waypoints and index in its tick", () => {
    const edited = route(3);
    const { sim, missions, log } = run(scenario, [at(7, { kind: 'mission', waypoints: edited, current: 2 })]);
    expect(missions).toEqual([
      { tick: 0, waypoints: scenario.mission!.map(bam), current: 0 },
      { tick: 7, waypoints: edited.map(bam), current: 2 },
    ]);
    const updatesBefore = (n: number) => log.slice(0, log.indexOf('loadMission', n)).filter((l) => l === 'update').length;
    expect(updatesBefore(0)).toBe(0);
    expect(updatesBefore(log.indexOf('loadMission') + 1)).toBe(7);
    expect(sim.mission).toEqual(edited);
  });

  it('is copied and frozen once checked, so later edits by the caller change nothing', () => {
    const waypoints = route(2);
    const sim = createQuadSim({ ...scenario, mission: waypoints }, quadRecordingCore().core);
    waypoints[0]!.altitudeM = 99;
    waypoints.push(route(1)[0]!);
    expect(sim.mission).toEqual(route(2));
    const edit = { kind: 'mission' as const, waypoints: route(1), current: 0 };
    sim.apply(edit);
    edit.waypoints[0]!.latitudeRad = 0;
    expect(sim.mission).toEqual(route(1));
    expect([sim.mission, sim.mission[0], sim.events[0]?.event].every(Object.isFrozen)).toBe(true);
  });

  it('may be empty, and full', () => {
    const { missions } = run({ ...scenario, mission: route(FLIGHT_MISSION_CAPACITY) }, [at(3, { kind: 'mission', waypoints: [], current: 0 })]);
    expect(missions.map((m) => [m.waypoints.length, m.current])).toEqual([
      [FLIGHT_MISSION_CAPACITY, 0],
      [0, 0],
    ]);
  });

  it('at the poles and on any longitude loads', () => {
    const edge = [
      { latitudeRad: Math.PI / 2, longitudeRad: 7, altitudeM: -3 },
      { latitudeRad: -Math.PI / 2, longitudeRad: -100, altitudeM: 3e38 },
    ];
    expect(run({ ...scenario, mission: edge }).missions[0]?.waypoints).toEqual(edge.map(bam));
  });

  it.each<[string, QuadWaypoint[], string]>([
    ['too many waypoints', route(FLIGHT_MISSION_CAPACITY + 1), ` must hold at most ${FLIGHT_MISSION_CAPACITY} waypoints, got ${FLIGHT_MISSION_CAPACITY + 1}`],
    ['a latitude past a pole', [route(1)[0]!, { ...route(1)[0]!, latitudeRad: Math.PI / 2 + 1e-9 }], `[1].latitudeRad must be within ±π/2, got ${Math.PI / 2 + 1e-9}`],
    ['a NaN latitude', [{ ...route(1)[0]!, latitudeRad: Number.NaN }], '[0].latitudeRad must be within ±π/2, got NaN'],
    ['an infinite longitude', [{ ...route(1)[0]!, longitudeRad: Number.POSITIVE_INFINITY }], '[0].longitudeRad must be finite, got Infinity'],
    ['an altitude past float32', [{ ...route(1)[0]!, altitudeM: -1e39 }], '[0].altitudeM must be finite as float32, got -1e+39'],
  ])('with %s is refused, in the scenario or an event, before it reaches the core', (_, waypoints, message) => {
    const rec = quadRecordingCore();
    expect(() => createQuadSim({ ...scenario, mission: waypoints }, rec.core)).toThrow(new Error(`scenario.mission${message}`));
    expect(rec.log).toEqual([]);
    const sim = createQuadSim(scenario, rec.core);
    expect(() => sim.apply({ kind: 'mission', waypoints, current: 0 })).toThrow(new Error(`event.waypoints${message}`));
    expect(rec.missions).toHaveLength(1);
  });

  it.each([
    [3, -1, 'event.current must be a whole number in [0, 2], got -1'],
    [3, 3, 'event.current must be a whole number in [0, 2], got 3'],
    [3, 1.5, 'event.current must be a whole number in [0, 2], got 1.5'],
    [3, Number.NaN, 'event.current must be a whole number in [0, 2], got NaN'],
    [0, 1, 'event.current must be a whole number in [0, 0], got 1'],
  ])('of %i waypoints with current = %s is refused', (n, current, message) => {
    const sim = createQuadSim(scenario, quadRecordingCore().core);
    expect(() => sim.apply({ kind: 'mission', waypoints: route(n), current })).toThrow(new Error(message));
    expect(() => sim.apply({ kind: 'mission', waypoints: route(n), current: Math.max(n - 1, 0) })).not.toThrow();
  });

  it('that the core refuses although the sim checked it stops the sim', () => {
    expect(() => createQuadSim(scenario, quadRecordingCore(0, false).core)).toThrow(new Error('the core refused a mission the sim accepted'));
  });
});

describe('the origin', () => {
  it.each(['gps', 'baro', 'mag'] as const)('is required with the %s', (sensor) => {
    const rec = quadRecordingCore();
    expect(() => createQuadSim({ ...without(scenario, 'origin', ...SENSORS), [sensor]: scenario[sensor] }, rec.core)).toThrow(
      new Error('scenario.origin must be given with a GPS, a barometer or a magnetometer, got nothing'),
    );
    expect(rec.log).toEqual([]);
  });

  it('is checked even with no sensor to read it, and copied', () => {
    expect(() => createQuadSim({ ...without(scenario, ...SENSORS), origin: { ...origin, latitudeRad: 1.5 } }, quadRecordingCore().core)).toThrow(
      /^scenario\.origin\.latitudeRad must be within/,
    );
    const moved = structuredClone(scenario);
    const sim = createQuadSim(moved, quadRecordingCore().core);
    moved.origin!.altitudeM = 0;
    expect(finish(sim).samples).toEqual(run().sim.samples);
  });

  it.each([
    ['latitudeRad', Number.NaN, /^scenario\.origin\.latitudeRad must be within ±1\.48/],
    ['longitudeRad', Number.POSITIVE_INFINITY, /^scenario\.origin\.longitudeRad must be finite, got Infinity$/],
    ['altitudeM', Number.NaN, /^scenario\.origin\.altitudeM must be finite, got NaN$/],
  ])('with %s = %s is refused', (key, value, message) => {
    expect(() => createQuadSim({ ...scenario, origin: { ...origin, [key]: value } }, quadRecordingCore().core)).toThrow(message);
  });
});

describe('a navigation scenario', () => {
  it.each<[keyof typeof EVERY, number]>([
    ['gps', 0.1 / 0.003],
    ['baro', 0.02 / 0.003],
    ['mag', 0.01 / 0.003],
  ])('with a controller step that does not divide the %s period is refused', (sensor, ratio) => {
    const slow = { ...without(scenario, ...SENSORS), controlDtS: 0.003, durationS: 0.3, releaseS: 0.006 };
    expect(() => createQuadSim(slow, quadRecordingCore().core)).not.toThrow();
    expect(() => createQuadSim({ ...slow, [sensor]: scenario[sensor] }, quadRecordingCore().core)).toThrow(
      new Error(`scenario.${sensor} period (1 / ${QUAD_SENSOR_RATES_HZ[sensor]} Hz) / scenario.controlDtS must be a whole number, got ${ratio}`),
    );
  });

  it.each([
    ['gps', { ...neoM8GpsParams, velocitySigmaMS: -1 }, /^scenario\.gps\.params\.velocitySigmaMS must be >= 0/],
    ['baro', { ...ms5611BaroParams, offsetPa: Number.NaN }, /^scenario\.baro\.params\.offsetPa must be finite/],
    ['baro', { ...ms5611BaroParams, outage: undefined as unknown as boolean }, /^scenario\.baro\.params\.outage must be a boolean, got undefined$/],
    ['mag', { ...hmc5883lMagParams, sigmaUt: 1e39 }, /^scenario\.mag\.params\.sigmaUt must be >= 0/],
  ])('with bad %s params is refused before touching the core', (sensor, params, message) => {
    const rec = quadRecordingCore();
    expect(() => createQuadSim({ ...scenario, [sensor]: { seed: 0, params } }, rec.core)).toThrow(message);
    expect(rec.log).toEqual([]);
  });

  it.each(['gps', 'baro', 'mag'] as const)('with a fractional %s seed is refused', (sensor) => {
    expect(() => createQuadSim({ ...scenario, [sensor]: { ...scenario[sensor]!, seed: 1.5 } }, quadRecordingCore().core)).toThrow(
      new Error(`scenario.${sensor}.seed must be a whole number in [0, 4294967295], got 1.5`),
    );
  });
});

const setpoint = (change: Partial<QuadScenario['target']>): QuadEvent => ({ kind: 'setpoint', target: { ...scenario.target, ...change } });
const withFlight = (change: (f: FlightParams) => FlightParams): QuadEvent => ({ kind: 'params', flight: change(structuredClone(scenario.flight)) });

describe('a target', () => {
  it('carries its mode and its navigation fields to the core, latitude and longitude as binary angles', () => {
    const target = { ...scenario.target, mode: FLIGHT_MODE_MISSION, latitudeRad: -Math.PI / 2, longitudeRad: 4, climbRateMS: -1, altitudeM: -2, headingRad: -3 } as const;
    const { calls } = run(quadScenario, [at(4, { kind: 'setpoint', target })]);
    expect(calls[4]?.target).toEqual({
      rollRad: 0.1,
      pitchRad: -0.05,
      yawRateRadS: 0.2,
      throttle: 0.5,
      mode: FLIGHT_MODE_MISSION,
      climbRateMS: -1,
      latitudeBam: -(2 ** 30),
      longitudeBam: toBinaryAngle(4),
      altitudeM: -2,
      headingRad: -3,
    });
  });

  it.each<[string, QuadEvent, RegExp]>([
    ['an unknown mode', setpoint({ mode: 4 as FlightMode }), /\.target\.mode must be 0 \(ANGLE\), 1 \(ALTITUDE\), 2 \(POSITION\) or 3 \(MISSION\), got 4$/],
    ['a fractional mode', setpoint({ mode: 0.5 as FlightMode }), /\.target\.mode must be 0 \(ANGLE\)/],
    ...(['climbRateMS', 'altitudeM', 'headingRad'] as const).map((key): [string, QuadEvent, RegExp] => [
      `a ${key} past float32`,
      setpoint({ [key]: 1e39 }),
      new RegExp(`\\.target\\.${key} must be finite as float32, got 1e\\+39$`),
    ]),
    ['a latitude past a pole', setpoint({ latitudeRad: -2 }), /\.target\.latitudeRad must be within ±π\/2, got -2$/],
    ['a NaN longitude', setpoint({ longitudeRad: Number.NaN }), /\.target\.longitudeRad must be finite, got NaN$/],
    ...(['magKp', 'magMinHorizontalUt', 'magTimeoutS'] as const).map((key): [string, QuadEvent, RegExp] => [
      `a negative ${key}`,
      withFlight((f) => ({ ...f, attitude: { ...f.attitude, [key]: -1 } })),
      new RegExp(`\\.flight\\.attitude\\.${key} must be >= 0 and finite as float32, got -1$`),
    ]),
    ...(['declinationRad', 'compensatedKp'] as const).map((key): [string, QuadEvent, RegExp] => [
      `a ${key} past float32`,
      withFlight((f) => ({ ...f, attitude: { ...f.attitude, [key]: 1e39 } })),
      new RegExp(`\\.flight\\.attitude\\.${key} must be finite as float32, got 1e\\+39$`),
    ]),
    ...(['x', 'y', 'z'] as const).map((axis): [string, QuadEvent, RegExp] => [
      `a NaN hard iron on ${axis}`,
      withFlight((f) => ({ ...f, attitude: { ...f.attitude, magOffsetUt: { ...zero, [axis]: Number.NaN } } })),
      new RegExp(`\\.flight\\.attitude\\.magOffsetUt\\.${axis} must be finite as float32, got NaN$`),
    ]),
    ...(['horizontalTauS', 'verticalTauS', 'gpsTimeoutS', 'baroTimeoutS', 'accelerationCutoffHz'] as const).map((key): [string, QuadEvent, RegExp] => [
      `a negative ${key}`,
      withFlight((f) => ({ ...f, position: { ...f.position, [key]: -1 } })),
      new RegExp(`\\.flight\\.position\\.${key} must be >= 0 and finite as float32, got -1$`),
    ]),
    ...(
      [
        'positionKp',
        'altitudeKp',
        'hoverThrottle',
        'minCollective',
        'maxSpeedMS',
        'maxClimbMS',
        'maxDescentMS',
        'maxDescentAccelerationMS2',
        'maxTiltRad',
        'headingKp',
        'maxYawRateRadS',
        'acceptanceRadiusM',
      ] as const
    ).map((key): [string, QuadEvent, RegExp] => [
      `a negative ${key}`,
      withFlight((f) => ({ ...f, navigation: { ...f.navigation, [key]: -1 } })),
      new RegExp(`\\.flight\\.navigation\\.${key} must be >= 0 and finite as float32, got -1$`),
    ]),
    ...(['velocity', 'climb'] as const).flatMap((loop) =>
      (['kp', 'ki', 'kd', 'iLimit', 'outLimit'] as const).map((key): [string, QuadEvent, RegExp] => [
        `a non-finite ${loop}.${key}`,
        withFlight((f) => ({ ...f, navigation: { ...f.navigation, [loop]: { ...f.navigation[loop], [key]: Number.NaN } } })),
        new RegExp(`\\.flight\\.navigation\\.${loop}\\.${key} must be finite as float32, got NaN$`),
      ]),
    ),
  ])('or params with %s, is refused, live, scheduled or in the scenario', (_, event, message) => {
    const sim = createQuadSim(scenario, quadRecordingCore().core);
    expect(() => sim.apply(event)).toThrow(new RegExp(`^event${message.source}`));
    expect(() => createQuadSim(scenario, quadRecordingCore().core, [at(0, event)])).toThrow(new RegExp(`^schedule\\[0\\]\\.event${message.source}`));
    const inScenario = event.kind === 'setpoint' ? { ...scenario, target: event.target } : { ...scenario, flight: event.kind === 'params' ? event.flight : scenario.flight };
    expect(() => createQuadSim(inScenario, quadRecordingCore().core)).toThrow(new RegExp(`^scenario${message.source}`));
  });

  it('and params at their bounds are taken', () => {
    const sim = createQuadSim(scenario, quadRecordingCore().core);
    expect(() => sim.apply(setpoint({ latitudeRad: Math.PI / 2, longitudeRad: -1e6 }))).not.toThrow();
    expect(() => sim.apply(setpoint({ latitudeRad: -Math.PI / 2 }))).not.toThrow();
    const signed = withFlight((f) => ({
      ...f,
      attitude: { ...f.attitude, magKp: 0, magMinHorizontalUt: 0, magTimeoutS: 0, declinationRad: -3, compensatedKp: -1, magOffsetUt: { x: -50, y: 0, z: 0 } },
      position: { horizontalTauS: 0, verticalTauS: 0, gpsTimeoutS: 0, baroTimeoutS: 0, accelerationCutoffHz: 0 },
      navigation: { ...f.navigation, positionKp: 0, acceptanceRadiusM: 0, velocity: { kp: -1, ki: -1, kd: -1, iLimit: -1, outLimit: -1 } },
    }));
    expect(() => sim.apply(signed)).not.toThrow();
    expect(sim.params).toEqual(signed.kind === 'params' && signed.flight);
  });
});
