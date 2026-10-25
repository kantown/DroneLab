import { multiply } from '@dronelab/physics';
import { angleTarget, type QuadCriteria, type QuadEventAt, type QuadSample } from '@dronelab/scenarios';
import { idealImuParams, type ImuParams } from '@dronelab/sim-sensors';
import { renderToStaticMarkup } from 'react-dom/server';
import { describe, expect, it } from 'vitest';

import { panelContext, quadMarks, QuadChartView, type QuadPanelName } from '../src/QuadCharts';
import { about, quadSample, unaligned } from './quad-samples';

const RAD = Math.PI / 180;
const DURATION_S = 4;
const CONTROL_DT_S = 0.5;
const criteria: QuadCriteria = { settledFromS: 1, maxTiltErrorRad: 2 * RAD, maxYawRateErrorRadS: RAD };

// Halfway through the run: t = 0..2 s of 4 s. Unaligned at tick 0, held to tick 1 and released at
// tick 2; rolled 10 - 2k degrees on a heading of 90 degrees, the estimate a degree short of it.
const samples: QuadSample[] = [0, 1, 2, 3, 4].map((k) => {
  const s = quadSample(k * CONTROL_DT_S, {
    held: k < 2,
    attitude: multiply(about('z', 90), about('x', 10 - 2 * k)),
    bodyRateRadS: { x: 0, y: 0, z: 0.1 * k },
    target: angleTarget({ rollRad: 0, pitchRad: 0, yawRateRadS: 0.2, throttle: 0.5 }),
  });
  return {
    ...s,
    output: {
      ...s.output,
      motorFrontLeft: 0.1 * k,
      motorFrontRight: 0.2,
      motorRearRight: 0.3,
      motorRearLeft: 0.4,
      attitude: multiply(about('z', -30), about('x', 9 - 2 * k)),
    },
  };
});
samples[0] = unaligned(samples[0]!);

const setpoint = (tick: number): QuadEventAt => ({
  tick,
  event: { kind: 'setpoint', target: angleTarget({ rollRad: 0, pitchRad: 0, yawRateRadS: 0.2, throttle: 0.5 }) },
});
const kick = (tick: number): QuadEventAt => ({ tick, event: { kind: 'kick', deltaBodyRateRadS: { x: 1, y: 0, z: 0 } } });

// The plot spans x = 48..584 for t = 0..4 s.
const xAt = (tS: number) => 48 + (536 * tS) / DURATION_S;

interface Options {
  panel?: QuadPanelName;
  hoverS?: number | null;
  events?: QuadEventAt[];
  data?: QuadSample[];
  imu?: ImuParams;
}

const render = ({ panel = 'roll', hoverS = null, events = [], data = samples, imu = idealImuParams }: Options = {}) =>
  renderToStaticMarkup(
    <QuadChartView
      panel={panel}
      samples={data}
      marks={quadMarks(data, events)}
      context={panelContext(imu, events, CONTROL_DT_S)}
      durationS={DURATION_S}
      controlDtS={CONTROL_DT_S}
      criteria={criteria}
      width={600}
      hoverS={hoverS}
      onHover={() => {}}
    />,
  );

const path = (html: string, key: string) => new RegExp(`class="line series-${key}" d="([^"]*)"`).exec(html)?.[1] ?? '';
const points = (d: string) => d.split(/[ML]/).filter(Boolean).length;
const readout = (html: string) =>
  Object.fromEntries([...html.matchAll(/<strong>([^<]*)<\/strong> ([^<]+)<\/div>/g)].map((m) => [m[2], m[1]]));

describe('roll and pitch', () => {
  it('draws the target and the truth through every sample, and the estimate from the alignment', () => {
    const html = render();
    expect(points(path(html, 'quad-target'))).toBe(5);
    expect(points(path(html, 'quad-true'))).toBe(5);
    const estimate = path(html, 'quad-estimate');
    expect(points(estimate)).toBe(4);
    expect(Number(/^M([\d.]+),/.exec(estimate)?.[1])).toBeCloseTo(xAt(0.5), 0);
  });

  it('reads roll and pitch on each attitude’s own heading, in degrees, at the hovered sample', () => {
    expect(readout(render({ hoverS: 0.5 }))).toEqual({ Target: '0.00°', 'True roll': '+8.00°', Estimate: '+7.00°' });
    expect(readout(render({ hoverS: 0 }))).toEqual({ Target: '0.00°', 'True roll': '+10.00°', Estimate: '–' });
    expect(readout(render({ panel: 'pitch', hoverS: 0.5 }))).toEqual({ Target: '0.00°', 'True pitch': '0.00°', Estimate: '0.00°' });
  });

  it('reads a nose-up pitch as pitch, past vertical too', () => {
    const data = [quadSample(0, { attitude: multiply(about('z', 40), about('y', 120)) })];
    expect(readout(render({ panel: 'pitch', hoverS: 0, data }))['True pitch']).toBe('+120.00°');
    expect(readout(render({ panel: 'roll', hoverS: 0, data }))['True roll']).toBe('0.00°');
  });

  it('keeps x on [0, durationS] while the run is in progress, with 0 on the y axis', () => {
    const html = render();
    const lastX = Number(/L([\d.]+),[\d.]+$/.exec(path(html, 'quad-true'))?.[1]);
    expect(lastX).toBeCloseTo(xAt(2), 0);
    expect(html).toContain('>4 s<');
    expect(html).toContain('>0<');
    expect(html).toContain('aria-label="True roll, its target and its estimate over 4 s, in degrees, ');
  });
});

describe('yaw rate', () => {
  it('draws the target and the true body z rate in °/s', () => {
    const html = render({ panel: 'yaw', hoverS: 1.5 });
    expect(points(path(html, 'quad-true'))).toBe(5);
    expect(readout(html)).toEqual({ Target: `+${(0.2 / RAD).toFixed(2)}°/s`, 'True yaw rate': `+${(0.3 / RAD).toFixed(2)}°/s` });
    expect(html).toContain('aria-label="True yaw rate and its target over 4 s, in degrees per second, ');
  });
});

describe('tilt error', () => {
  it('draws the angle between the true tilt and the target, unsigned, in degrees', () => {
    const html = render({ panel: 'tiltError', hoverS: 2 });
    expect(points(path(html, 'quad-error'))).toBe(5);
    expect(readout(html)).toEqual({ 'Tilt error': '2.000°' });
  });

  it('shades the pass band from settledFromS to the end of the run, and keeps it on the y axis', () => {
    const level = samples.map((s) => ({ ...s, attitude: { w: 1, x: 0, y: 0, z: 0 } }));
    const html = render({ panel: 'tiltError', data: level });
    const band = /<rect class="band" x="([\d.]+)" width="([\d.]+)" y="([\d.]+)" height="([\d.]+)"/.exec(html);
    expect(Number(band?.[1])).toBeCloseTo(xAt(1), 6);
    expect(Number(band?.[2])).toBeCloseTo(xAt(4) - xAt(1), 6);
    // The band's top, at 2 degrees, inside the plot's 12..168.
    expect(Number(band?.[3])).toBeGreaterThan(12);
    expect(Number(band?.[3]) + Number(band?.[4])).toBeLessThan(168.01);
    expect(html).toContain('pass band &lt; 2.0° from 1 s');
    expect(render({ panel: 'roll' })).not.toContain('class="band"');

    // Tilt errors of 10 down to 2 degrees, padded to -0.5..10.5 and rounded out to whole degrees, put y
    // at -1..11 degrees over 168..12, the band on 0..2.
    const tall = /<rect class="band" [^>]*y="([\d.]+)" height="([\d.]+)"/.exec(render({ panel: 'tiltError' }));
    expect(Number(tall?.[1])).toBeCloseTo(168 - (156 * 3) / 12, 6);
    expect(Number(tall?.[2])).toBeCloseTo((156 * 2) / 12, 6);
  });
});

describe('motors', () => {
  it('draws the four commands from 0 to 1, unsigned and with no degrees', () => {
    const html = render({ panel: 'motors', hoverS: 2 });
    for (const motor of ['front-left', 'front-right', 'rear-right', 'rear-left']) expect(points(path(html, `motor-${motor}`))).toBe(5);
    expect(readout(html)).toEqual({ 'Front left': '0.400', 'Front right': '0.200', 'Rear right': '0.300', 'Rear left': '0.400' });
    expect(html).not.toContain('°');
    expect(html).toContain('aria-label="Commands of the four motors over 4 s, from 0 to 1, ');
  });
});

describe('altitude', () => {
  it('draws the altitude up from the origin, in metres', () => {
    const data = [0, 1, 2].map((k) => quadSample(k * CONTROL_DT_S, { positionM: { x: 5, y: 5, z: -0.25 * k } }));
    const html = render({ panel: 'altitude', hoverS: 1, data });
    expect(points(path(html, 'quad-true'))).toBe(3);
    expect(readout(html)).toEqual({ Altitude: '+0.50 m' });
    expect(html).toContain('aria-label="Altitude over 4 s, in metres, ');
  });
});

const pidOf = (k: number) => ({ p: 0.01 * k, i: -0.002 * k, d: 0.0005 * k, out: 0 });

describe('rate loops', () => {
  // Each axis apart, so a loop reading another's axis shows.
  const data = [0, 1].map((k) => {
    const s = quadSample(k * CONTROL_DT_S, { imu: { gyroRadS: { x: 0.1 * k, y: 0.2 * k, z: 0.3 * k }, accelMS2: { x: 0, y: 0, z: -9.8 } } });
    return {
      ...s,
      output: {
        ...s.output,
        rateSetpointRadS: { x: 0.05, y: 0.06, z: 0.07 },
        gyroBiasRadS: { x: 0.01, y: 0.02, z: 0.04 },
        rollRatePid: pidOf(1),
        pitchRatePid: pidOf(2),
        yawRatePid: pidOf(3),
      },
    };
  });
  const degS = (rad: number) => `${rad < 0 ? '-' : '+'}${(Math.abs(rad) * 180 / Math.PI).toFixed(2)}°/s`;

  it.each<[QuadPanelName, string, number, number, number]>([
    ['rollLoop', 'roll', 0.05, 0.1, 0.01],
    ['pitchLoop', 'pitch', 0.06, 0.2, 0.02],
    ['yawLoop', 'yaw', 0.07, 0.3, 0.04],
  ])('draws the %s setpoint against the gyro less the bias estimate, in °/s', (panel, loop, setpoint, gyro, bias) => {
    const html = render({ panel, hoverS: 0.5, data });
    expect(points(path(html, 'quad-target'))).toBe(2);
    expect(points(path(html, 'quad-measured'))).toBe(2);
    expect(readout(html)).toEqual({ Setpoint: degS(setpoint), Measured: degS(gyro - bias) });
    expect(html).toContain(`rate setpoint and measured ${loop} rate over 4 s, in degrees per second, `);
  });

  it.each<[QuadPanelName, string, number]>([
    ['rollPid', 'roll', 1],
    ['pitchPid', 'pitch', 2],
    ['yawPid', 'yaw', 3],
  ])('draws the %s terms in motor command units', (panel, loop, k) => {
    const html = render({ panel, hoverS: 0.5, data });
    for (const term of ['p', 'i', 'd']) expect(points(path(html, term))).toBe(2);
    const { p, i, d } = pidOf(k);
    expect(readout(html)).toEqual({ P: `+${p.toFixed(3)}`, I: `-${(-i).toFixed(3)}`, D: `+${d.toFixed(3)}` });
    expect(html).toContain(`aria-label="P, I and D terms of the ${loop} rate loop over 4 s, in motor command units, `);
    expect(html).not.toContain('°');
  });
});

describe('IMU', () => {
  const data = [quadSample(0, { imu: { gyroRadS: { x: 0.1, y: -0.2, z: 0.3 }, accelMS2: { x: 0.5, y: -1.25, z: -9.75 } } })];

  it('draws the gyro on body x, y and z in °/s', () => {
    const html = render({ panel: 'gyro', hoverS: 0, data });
    expect(readout(html)).toEqual({
      'x (forward)': `+${((0.1 * 180) / Math.PI).toFixed(2)}°/s`,
      'y (right)': `-${((0.2 * 180) / Math.PI).toFixed(2)}°/s`,
      'z (down)': `+${((0.3 * 180) / Math.PI).toFixed(2)}°/s`,
    });
    expect(html).toContain('aria-label="Gyro reading on three axes over 4 s, in degrees per second, ');
  });

  it('draws the accelerometer on body x, y and z in m/s²', () => {
    const html = render({ panel: 'accel', hoverS: 0, data });
    expect(readout(html)).toEqual({ 'x (forward)': '+0.50 m/s²', 'y (right)': '-1.25 m/s²', 'z (down)': '-9.75 m/s²' });
    expect(html).toContain('aria-label="Accelerometer reading on three axes over 4 s, in metres per second squared, ');
  });

  it('draws the bias estimate against the true bias, which follows the IMU params in force at each tick', () => {
    const imu = { ...idealImuParams, gyroBiasRadS: { x: 0.01, y: 0, z: 0 } };
    const changed = { ...imu, gyroBiasRadS: { x: 0.03, y: -0.02, z: 0.005 } };
    const events: QuadEventAt[] = [{ tick: 2, event: { kind: 'imu', params: changed } }];
    const data = [0, 1, 2, 3].map((k) => {
      const s = quadSample(k * CONTROL_DT_S);
      return { ...s, output: { ...s.output, gyroBiasRadS: { x: 0.004 * k, y: 0, z: 0 } } };
    });
    const at = (hoverS: number) => readout(render({ panel: 'gyroBias', hoverS, data, imu, events }));
    const deg = (rad: number) => `${rad < 0 ? '-' : '+'}${((Math.abs(rad) * 180) / Math.PI).toFixed(3)}°/s`;
    expect(at(0.5)).toMatchObject({ 'Estimate x': deg(0.004), 'True x': deg(0.01), 'True y': '0.000°/s' });
    expect(at(1)).toMatchObject({ 'Estimate x': deg(0.008), 'True x': deg(0.03), 'True y': deg(-0.02), 'True z': deg(0.005) });
    const html = render({ panel: 'gyroBias', data, imu, events });
    for (const key of ['quad-x', 'quad-true-x', 'quad-y', 'quad-true-y', 'quad-z', 'quad-true-z']) expect(points(path(html, key))).toBe(4);
    // The core has no estimate before it aligns; the truth is there all along.
    const before = readout(render({ panel: 'gyroBias', hoverS: 0, data: [unaligned(data[1]!)], imu, events }));
    expect(before).toMatchObject({ 'Estimate x': '–', 'True x': deg(0.01) });
    expect(html).toContain('aria-label="Gyro bias estimate against the true bias on three axes over 4 s, in degrees per second, ');
  });
});

describe('markers', () => {
  const lines = (html: string, className: string) =>
    [...html.matchAll(new RegExp(`class="${className}" x1="([\\d.]+)" x2="([\\d.]+)"`, 'g'))].map((m) => {
      expect(m[1]).toBe(m[2]);
      return Number(m[1]);
    });

  it.each<QuadPanelName>(['roll', 'pitch', 'yaw', 'tiltError', 'motors', 'altitude', 'rollLoop', 'yawPid', 'gyro', 'gyroBias'])(
    'marks the release, each setpoint change once and each kick that pushed on the %s plot',
    (panel) => {
      const events = [setpoint(1), setpoint(1), kick(1), kick(2), setpoint(4), kick(4)];
      const html = render({ panel, events });
      expect(lines(html, 'release-marker')).toEqual([xAt(1)]);
      expect(lines(html, 'setpoint-marker')).toEqual([xAt(0.5), xAt(2)]);
      // The kick at tick 1 came while held, so it pushed nothing; the one at the release did.
      expect(lines(html, 'kick-marker')).toEqual([xAt(1), xAt(2)]);
      expect(html).toContain('released at t = 1.000 s, with 2 setpoint changes and 2 kicks marked. Arrow keys move the readout.');
    },
  );

  it('marks no release or kick while still held, and counts in the singular', () => {
    const held = samples.map((s) => ({ ...s, held: true }));
    const html = render({ data: held, events: [setpoint(0), kick(2)] });
    expect(lines(html, 'release-marker')).toEqual([]);
    expect(lines(html, 'kick-marker')).toEqual([]);
    expect(html).toContain('not released yet, with 1 setpoint change and 0 kicks marked.');
    expect(render({ events: [kick(2)] })).toContain('with 0 setpoint changes and 1 kick marked.');
  });
});

describe('readout', () => {
  it('shows none without hover', () => {
    expect(render()).not.toContain('tooltip');
  });

  it('shows the hovered time on the side with room, with a dot on every finite series', () => {
    const left = render({ hoverS: 0 });
    expect(left).toContain('t = 0.000 s');
    expect(left).toMatch(/class="tooltip"[^>]*style="left:/);
    // No dot for the estimate before the alignment.
    expect(left.match(/class="dot series-/g)).toHaveLength(2);
    expect(render({ hoverS: 2 })).toMatch(/class="tooltip"[^>]*style="right:/);
    expect(render({ hoverS: 2 }).match(/class="dot series-/g)).toHaveLength(3);
  });

  it('caps the readout at the room on its side of the crosshair, so it never spills past the plot', () => {
    const style = (hoverS: number) => /class="tooltip"[^>]*style="([^"]*)"/.exec(render({ hoverS }))?.[1];
    expect(style(1.5)).toBe(`left:${xAt(1.5) + 12}px;top:12px;max-width:${600 - xAt(1.5) - 12}px`);
    expect(style(2)).toBe(`right:${600 - xAt(2) + 12}px;top:12px;max-width:${xAt(2) - 12}px`);
  });

  it('draws axes and empty paths before the first tick', () => {
    const html = render({ data: [] });
    expect(path(html, 'quad-true')).toBe('');
    expect(html).toContain('>0<');
    expect(html).toContain('not released yet, with 0 setpoint changes and 0 kicks marked.');
  });
});

describe('panelContext', () => {
  it('finds the tick of a sample at a 2 ms controller step even where t / dt falls just short of it', () => {
    const changed = { ...idealImuParams, gyroBiasRadS: { x: 0.03, y: 0, z: 0 } };
    const tick = 2001;
    // The time the sim stamps that tick with, which divides back to a hair under 2001.
    const tS = tick * 0.002;
    expect(tS / 0.002).toBeLessThan(tick);
    const context = panelContext(idealImuParams, [{ tick, event: { kind: 'imu', params: changed } }], 0.002);
    expect(context.trueGyroBiasRadS(tS)).toBe(changed.gyroBiasRadS);
    expect(context.trueGyroBiasRadS((tick - 1) * 0.002)).toBe(idealImuParams.gyroBiasRadS);
  });
});
