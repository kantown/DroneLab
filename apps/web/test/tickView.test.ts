import { FLIGHT_MODE_ANGLE, SIM_TRUTH_FLAG_HELD } from '@dronelab/flight-wasm';
import { fromBinaryAngle, geodeticFromNed, nedFromGeodetic, toBinaryAngle } from '@dronelab/physics';
import { readLog, type Fields, type TickView } from '@dronelab/telemetry';
import { describe, expect, it } from 'vitest';

import { homeOf, runLines, shownOverlays, shownSample } from '../src/map';
import { MISSING_TARGET, quadTarget, tickSamples } from '../src/tickView';
import { DT_S, flightSamples, ORIGIN, tickMessages, tickViews, withoutTruth, writeLog } from './logs';
import { quadSample } from './quad-samples';
import { sampleTickView } from './sampleTickView';

const f32 = Math.fround;

function without<T extends object>(value: T, ...keys: (keyof T)[]): Fields<T> {
  const copy: Partial<T> = { ...value };
  for (const key of keys) delete copy[key];
  return copy as Fields<T>;
}

describe('sampleTickView', () => {
  it('times tick 9 at 18000 µs, where 9 × 0.002 s is 0.018000000000000002 s', () => {
    expect(9 * 0.002).toBe(0.018000000000000002);
    expect(sampleTickView(quadSample(0.018), 9, 0.002).timeUs).toBe(18000);
    expect(sampleTickView(quadSample(0.002), 1, 0.002).timeUs).toBe(2000);
  });

  it('holds truth, sensors, target and output as f32, latitudes and longitudes as binary angles', () => {
    const sample = flightSamples(30)[29]!;
    const view = sampleTickView(sample, 29, DT_S);
    expect(view.tick).toBe(29);
    expect(view.dtS).toBe(f32(DT_S));
    expect(view.truth).toEqual({
      tick: 29,
      positionM: { x: f32(sample.positionM.x), y: f32(sample.positionM.y), z: f32(sample.positionM.z) },
      velocityMS: { x: f32(0.5), y: 25, z: f32(-0.5) },
      attitude: { w: f32(sample.attitude.w), x: f32(sample.attitude.x), y: 0, z: 0 },
      bodyRateRadS: { x: f32(sample.bodyRateRadS.x), y: 0, z: f32(sample.bodyRateRadS.z) },
      thrustFrontLeftN: f32(4.1),
      thrustFrontRightN: f32(4.2),
      thrustRearRightN: f32(4.3),
      thrustRearLeftN: f32(4.4 + 29e-3),
      flags: 0,
    });
    expect(view.sensors?.gyroRadS).toEqual({ x: f32(sample.imu.gyroRadS.x), y: f32(0.2), z: f32(0.3) });
    expect(view.sensors?.accelMS2).toEqual({ x: f32(0.1), y: 0, z: f32(-9.81) });
    expect(view.sensors?.pressurePa).toBe(f32(100_000 - 29));
    expect(view.sensors?.gps.latitudeBam).toBe(toBinaryAngle(sample.sensors.gps.latitudeRad));
    expect(view.sensors?.gps.longitudeBam).toBe(toBinaryAngle(sample.sensors.gps.longitudeRad));
    expect(view.target?.pitchRad).toBe(f32(0.1));
    expect(view.target?.latitudeBam).toBe(toBinaryAngle(sample.target.latitudeRad));
    expect(view.output?.motorFrontLeft).toBe(f32(0.4 + 29e-4));
    expect(view.output?.homeLongitudeBam).toBe(toBinaryAngle(ORIGIN.longitudeRad));
    expect(sampleTickView({ ...sample, held: true }, 29, DT_S).truth?.flags).toBe(SIM_TRUTH_FLAG_HELD);
  });

  it('equals what a log of the run holds, tick by tick', () => {
    const views = tickViews(flightSamples(80));
    const read = readLog(writeLog(tickMessages(views)));
    if (!read.ok) throw new Error(read.reason);
    expect(Array.from({ length: read.model.tickCount }, (_, i) => read.model.tick(i))).toEqual(views);
  });
});

describe('tickSamples', () => {
  const views = tickViews(flightSamples(40));
  const place = { startUs: 0, origin: ORIGIN, truth: false };

  it('gives charts and views the same sample from a tick with truth, timed from the start', () => {
    const view = views[30]!;
    const { chart, scene } = tickSamples(view, { ...place, startUs: 20_000 });
    expect(scene).toBe(chart);
    expect(chart.tS).toBe((view.timeUs - 20_000) / 1e6);
    expect(chart.positionM).toBe(view.truth?.positionM);
    expect(chart.attitude).toBe(view.truth?.attitude);
    expect(chart.thrustN).toEqual({
      motorFrontLeft: view.truth?.thrustFrontLeftN,
      motorFrontRight: view.truth?.thrustFrontRightN,
      motorRearRight: view.truth?.thrustRearRightN,
      motorRearLeft: view.truth?.thrustRearLeftN,
    });
    expect(chart.held).toBe(false);
    expect(tickSamples(views[5]!, place).chart.held).toBe(true);
    expect(chart.contact).toBe(false);
    expect(tickSamples(sampleTickView({ ...flightSamples(31)[30]!, contact: true }, 30, DT_S), place).chart.contact).toBe(true);
    expect(chart.imu).toEqual({ gyroRadS: view.sensors?.gyroRadS, accelMS2: view.sensors?.accelMS2 });
    expect(chart.sensors.gps.latitudeRad).toBe(fromBinaryAngle(view.sensors!.gps.latitudeBam));
    expect(chart.output.homeLatitudeRad).toBe(fromBinaryAngle(view.output!.homeLatitudeBam));
    expect(chart.output.attitude).toBe(view.output?.attitude);
    expect(chart.target).toEqual(quadTarget(view.target!));
  });

  it('draws nothing for missing truth on the charts, and the estimate, placed from home, in the views', () => {
    const view = withoutTruth(views[30]!);
    const { chart, scene } = tickSamples(view, place);
    expect([chart.positionM, chart.velocityMS, chart.bodyRateRadS].flatMap(Object.values).every(Number.isNaN)).toBe(true);
    expect(Object.values(chart.attitude).every(Number.isNaN)).toBe(true);
    expect(Object.values(chart.thrustN).every(Number.isNaN)).toBe(true);
    expect(chart.held).toBe(false);
    expect(chart.output.attitude).toBe(view.output?.attitude);

    const home = { latitudeRad: fromBinaryAngle(view.output!.homeLatitudeBam), longitudeRad: fromBinaryAngle(view.output!.homeLongitudeBam), altitudeM: ORIGIN.altitudeM };
    const placed = nedFromGeodetic(ORIGIN, geodeticFromNed(home, view.output!.positionM));
    expect(scene.positionM).toEqual(placed);
    expect(scene.positionM.z).toBeCloseTo(view.output!.positionM.z, 9);
    expect(scene.attitude).toBe(view.output?.attitude);
    expect(scene.velocityMS).toBe(view.output?.velocityMS);
    expect({ ...scene, positionM: 0, attitude: 0, velocityMS: 0 }).toEqual({ ...chart, positionM: 0, attitude: 0, velocityMS: 0 });
  });

  it('draws nothing in the views either for a tick that lost its truth in a log with truth', () => {
    const view = withoutTruth(views[30]!);
    const { chart, scene } = tickSamples(view, { ...place, truth: true });
    expect(scene).toBe(chart);
    expect(Object.values(scene.positionM).every(Number.isNaN)).toBe(true);
  });

  it('holds a tick without truth before the log’s release marker', () => {
    const view = withoutTruth(views[30]!);
    expect(tickSamples(view, { ...place, releaseTick: 31 }).chart.held).toBe(true);
    expect(tickSamples(view, { ...place, releaseTick: 30 }).chart.held).toBe(false);
  });

  it('places the estimate as the core gives it before home, and without an origin', () => {
    const early = withoutTruth(views[5]!);
    expect(tickSamples(early, place).scene.positionM).toBe(early.output?.positionM);
    const late = withoutTruth(views[30]!);
    expect(tickSamples(late, { startUs: 0, truth: false }).scene.positionM).toBe(late.output?.positionM);
  });

  it('draws nothing for a tick with no frame but its truth, and no home, fix or reading', () => {
    const bare: TickView = { tick: 3, timeUs: 6000 };
    const { chart, scene } = tickSamples(bare, place);
    expect(scene).toBe(chart);
    expect(chart.target).toBe(MISSING_TARGET);
    expect(chart.target.mode).not.toBe(FLIGHT_MODE_ANGLE);
    expect(Object.values(chart.imu.gyroRadS).every(Number.isNaN)).toBe(true);
    expect(chart.sensors).toMatchObject({ pressurePa: 0, fresh: 0 });
    expect(chart.output.flags).toBe(0);
    expect(homeOf(chart.output)).toBeUndefined();
    expect(Number.isNaN(chart.output.motorFrontLeft)).toBe(true);
    expect(Number.isNaN(chart.output.missionIndex)).toBe(true);
  });

  it('draws nothing for each field a log under another contract lacks, and the rest as it has them', () => {
    // Tick 25 has a GPS fix.
    const whole = views[25]!;
    const view: TickView = {
      ...whole,
      target: without(whole.target!, 'latitudeBam'),
      sensors: { ...whole.sensors, gps: { longitudeBam: whole.sensors!.gps.longitudeBam } },
      output: { ...without(whole.output!, 'homeLongitudeBam', 'motorFrontLeft'), attitude: { w: 1 } },
      truth: without(whole.truth!, 'flags', 'positionM'),
    };
    const { chart } = tickSamples(view, { ...place, truth: true, releaseTick: 26 });
    expect(chart.target).toEqual({ ...quadTarget(whole.target!), latitudeRad: NaN });
    const map = { samples: [chart], events: [], origin: ORIGIN, initial: chart, target: chart.target, mission: [] };
    expect(shownOverlays(map, shownSample(map.samples, null)).target).toBeNull();
    expect(chart.output).toEqual({ ...tickSamples(whole, place).chart.output, motorFrontLeft: NaN, homeLongitudeRad: NaN, attitude: { w: 1, x: NaN, y: NaN, z: NaN } });
    expect(homeOf(chart.output)).toBeUndefined();
    expect(chart.sensors.gps).toEqual({ latitudeRad: NaN, longitudeRad: fromBinaryAngle(whole.sensors!.gps.longitudeBam), velocityMS: { x: NaN, y: NaN, z: NaN } });
    expect(runLines([chart], DT_S, ORIGIN).fixes).toEqual([]);
    expect(chart.positionM).toEqual({ x: NaN, y: NaN, z: NaN });
    expect(chart.attitude).toBe(whole.truth!.attitude);
    // Without its flags, truth is held until the release marker.
    expect(chart.held).toBe(true);
    expect(tickSamples(view, { ...place, truth: true, releaseTick: 25 }).chart.held).toBe(false);
  });
});
