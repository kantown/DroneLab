import { multiply } from '@dronelab/physics';
import type { QuadCriteria, QuadEventAt, QuadSample } from '@dronelab/scenarios';
import { renderToStaticMarkup } from 'react-dom/server';
import { describe, expect, it } from 'vitest';

import { quadMarks, QuadChartView, type QuadPanelName } from '../src/QuadCharts';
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
    target: { rollRad: 0, pitchRad: 0, yawRateRadS: 0.2, throttle: 0.5 },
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
  event: { kind: 'setpoint', target: { rollRad: 0, pitchRad: 0, yawRateRadS: 0.2, throttle: 0.5 } },
});
const kick = (tick: number): QuadEventAt => ({ tick, event: { kind: 'kick', deltaBodyRateRadS: { x: 1, y: 0, z: 0 } } });

// The plot spans x = 48..584 for t = 0..4 s.
const xAt = (tS: number) => 48 + (536 * tS) / DURATION_S;

interface Options {
  panel?: QuadPanelName;
  hoverS?: number | null;
  events?: QuadEventAt[];
  data?: QuadSample[];
}

const render = ({ panel = 'roll', hoverS = null, events = [], data = samples }: Options = {}) =>
  renderToStaticMarkup(
    <QuadChartView
      panel={panel}
      samples={data}
      marks={quadMarks(data, events)}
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

    // Tilt errors of 10 down to 2 degrees put y at -1..11 degrees over 168..12, the band on 0..2.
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

describe('markers', () => {
  const lines = (html: string, className: string) =>
    [...html.matchAll(new RegExp(`class="${className}" x1="([\\d.]+)" x2="([\\d.]+)"`, 'g'))].map((m) => {
      expect(m[1]).toBe(m[2]);
      return Number(m[1]);
    });

  it.each<QuadPanelName>(['roll', 'pitch', 'yaw', 'tiltError', 'motors'])(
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
