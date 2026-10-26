// @vitest-environment happy-dom
import {
  FLIGHT_FLAG_NO_ALTITUDE,
  FLIGHT_FLAG_NO_HEADING,
  FLIGHT_FLAG_NO_POSITION,
  FLIGHT_FLAG_UNALIGNED,
  FLIGHT_MODE_ALTITUDE,
  FLIGHT_MODE_ANGLE,
  FLIGHT_MODE_MISSION,
  FLIGHT_MODE_POSITION,
  type FlightMode,
} from '@dronelab/flight-wasm';
import { geodeticFromNed, type Geodetic } from '@dronelab/physics';
import { angleTarget, type QuadCriteria, type QuadEventAt, type QuadSample, type QuadWaypoint } from '@dronelab/scenarios';
import { idealImuParams, isaPressurePa } from '@dronelab/sim-sensors';
import { act, cleanup, fireEvent, render, screen } from '@testing-library/react';
import { renderToStaticMarkup } from 'react-dom/server';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import { panelContext, QuadChartView, QuadCharts, quadMarks, QuadTable, type ChartPlace, type QuadPanelName } from '../src/QuadCharts';
import { about, quadSample } from './quad-samples';

const DURATION_S = 4;
const CONTROL_DT_S = 0.5;
const criteria: QuadCriteria = { settledFromS: 1, maxTiltErrorRad: 0.1, maxYawRateErrorRadS: 0.1 };
const origin: Geodetic = { latitudeRad: 0.9, longitudeRad: 0.3, altitudeM: 100 };
const mission: QuadWaypoint[] = [
  { latitudeRad: 0.9, longitudeRad: 0.3, altitudeM: 5 },
  { latitudeRad: 0.9 + 1e-6, longitudeRad: 0.3, altitudeM: 5 },
];
const place: ChartPlace = { origin, startAltitudeM: 2, mission };
// Emptied at tick 4.
const events: QuadEventAt[] = [{ tick: 4, event: { kind: 'mission', waypoints: [], current: 0 } }];
const at = (positionM: { x: number; y: number }) => geodeticFromNed(origin, { ...positionM, z: 0 });
const fix = at({ x: 1, y: 2 });
const home = at({ x: 1.5, y: 2.5 });
const MODES: FlightMode[] = [FLIGHT_MODE_ANGLE, FLIGHT_MODE_ANGLE, FLIGHT_MODE_ALTITUDE, FLIGHT_MODE_POSITION, FLIGHT_MODE_MISSION];
const FLAGS = [
  FLIGHT_FLAG_UNALIGNED | FLIGHT_FLAG_NO_ALTITUDE | FLIGHT_FLAG_NO_POSITION,
  0,
  0,
  FLIGHT_FLAG_NO_POSITION,
  FLIGHT_FLAG_NO_ALTITUDE | FLIGHT_FLAG_NO_HEADING,
];

// t = 0..2 s of 4. Unaligned at tick 0, so without an altitude or a position yet; the first fix and pressure at tick 1, 1 m north and 2 m east
// of the origin, 102.5 m above sea level; home from tick 2, half a metre north-east of the fix. The
// true heading turns 175° + 4k, through south at tick 2; the estimate's stays at 170°. A mode each
// tick, from ANGLE to MISSION, and the flags the core sets as it loses one estimate after another.
const samples: QuadSample[] = [0, 1, 2, 3, 4].map((k) => {
  const s = quadSample(k * CONTROL_DT_S, {
    held: false,
    positionM: { x: k, y: -k, z: -2 - 0.5 * k },
    velocityMS: { x: k, y: 2 * k, z: -k },
    attitude: about('z', 175 + 4 * k),
    target: { ...angleTarget({ rollRad: 0, pitchRad: 0, yawRateRadS: 0, throttle: 0.5 }), mode: MODES[k]! },
  });
  return {
    ...s,
    sensors: {
      ...s.sensors,
      pressurePa: k === 0 ? 0 : isaPressurePa(102.5),
      gps: k === 0 ? s.sensors.gps : { latitudeRad: fix.latitudeRad, longitudeRad: fix.longitudeRad, velocityMS: { x: 0, y: 0, z: 0 } },
    },
    output: {
      ...s.output,
      flags: FLAGS[k]!,
      attitude: about('z', 170),
      positionM: { x: 0.5, y: -0.5, z: -1 },
      velocityMS: { x: 0.2, y: 0.3, z: -0.4 },
      velocitySetpointMS: { x: 1, y: 2, z: -3 },
      homeLatitudeRad: k >= 2 ? home.latitudeRad : 0,
      homeLongitudeRad: k >= 2 ? home.longitudeRad : 0,
      missionIndex: k >= 2 ? 1 : 0,
    },
  };
});
// Where the estimate is, north and east of the origin: 0.5 m north and west of home.
const estimate = { x: 2, y: 2 };

const context = panelContext(idealImuParams, events, CONTROL_DT_S, place);
const view = (panel: QuadPanelName, hoverS: number | null = null) =>
  renderToStaticMarkup(
    <QuadChartView
      panel={panel}
      samples={samples}
      marks={quadMarks(samples, events)}
      context={context}
      durationS={DURATION_S}
      controlDtS={CONTROL_DT_S}
      criteria={criteria}
      width={600}
      hoverS={hoverS}
      onHover={() => {}}
    />,
  );

const path = (html: string, key: string) => new RegExp(`class="line series-${key}" d="([^"]*)"`).exec(html)?.[1] ?? '';
// How many points each piece of a line has.
const pieces = (d: string) => d.split('M').filter(Boolean).map((piece) => piece.split('L').length);
const readout = (html: string) =>
  Object.fromEntries([...html.matchAll(/<strong>([^<]*)<\/strong> ([^<]+)<\/div>/g)].map((m) => [m[2], m[1]]));
const signed = (v: number) => `${v < 0 ? '-' : '+'}${Math.abs(v).toFixed(2)}`;

describe('position', () => {
  it('draws the truth throughout, the GPS from its first fix and the estimate where the core has home and a position', () => {
    const html = view('positionNorth');
    expect(pieces(path(html, 'quad-true'))).toEqual([5]);
    expect(pieces(path(html, 'quad-sensor'))).toEqual([4]);
    // Home from tick 2, no position at tick 3.
    expect(pieces(path(html, 'quad-estimate'))).toEqual([1, 1]);
    expect(html).toContain('aria-label="True north position, the GPS fix and the estimate over 4 s, in metres, ');
  });

  it('reads each north and east of the origin, in metres', () => {
    expect(readout(view('positionNorth', 1))).toEqual({ 'True north': '+2.00 m', GPS: '+1.00 m', Estimate: `${signed(estimate.x)} m` });
    expect(readout(view('positionEast', 2))).toEqual({ 'True east': '-4.00 m', GPS: '+2.00 m', Estimate: `${signed(estimate.y)} m` });
    expect(readout(view('positionEast', 0))).toEqual({ 'True east': '0.00 m', GPS: '–', Estimate: '–' });
  });

  it('draws a fix on the equator or on the prime meridian, only 0, 0 being no fix', () => {
    for (const [latitudeRad, longitudeRad] of [[0, 0.3], [0.9, 0]] as const) {
      const run = samples.map((s) => ({ ...s, sensors: { ...s.sensors, gps: { ...s.sensors.gps, latitudeRad, longitudeRad } } }));
      const html = renderToStaticMarkup(
        <QuadChartView
          panel="positionNorth"
          samples={run}
          marks={quadMarks(run, events)}
          context={panelContext(idealImuParams, events, CONTROL_DT_S, { ...place, origin: { latitudeRad, longitudeRad, altitudeM: 100 } })}
          durationS={DURATION_S}
          controlDtS={CONTROL_DT_S}
          criteria={criteria}
          width={600}
          hoverS={1}
          onHover={() => {}}
        />,
      );
      expect(pieces(path(html, 'quad-sensor'))).toEqual([5]);
      expect(readout(html).GPS).toMatch(/^[+-]?0\.00 m$/);
    }
  });
});

describe('altitude', () => {
  it('reads the truth, the barometer as a standard altimeter less the origin, and the estimate above the start, in metres', () => {
    expect(readout(view('navAltitude', 1))).toEqual({ 'True altitude': '+3.00 m', Barometer: '+2.50 m', Estimate: '+3.00 m' });
    // Before home: the altitude is from the barometer's reference alone.
    expect(readout(view('navAltitude', 0.5))).toEqual({ 'True altitude': '+2.50 m', Barometer: '+2.50 m', Estimate: '+3.00 m' });
    expect(readout(view('navAltitude', 0))).toEqual({ 'True altitude': '+2.00 m', Barometer: '–', Estimate: '–' });
  });

  it('draws the estimate while the core has an altitude, before home too', () => {
    const html = view('navAltitude');
    expect([pieces(path(html, 'quad-true')), pieces(path(html, 'quad-sensor')), pieces(path(html, 'quad-estimate'))]).toEqual([[5], [4], [3]]);
    expect(html).toContain('aria-label="True altitude, the barometer&#x27;s and the estimate over 4 s, in metres, ');
  });
});

describe('velocity', () => {
  it('draws a horizontal setpoint in POSITION and MISSION, and the estimate while the core has a position', () => {
    const html = view('velocityEast');
    expect(pieces(path(html, 'quad-target'))).toEqual([2]);
    expect(pieces(path(html, 'quad-true'))).toEqual([5]);
    expect(pieces(path(html, 'quad-estimate'))).toEqual([2, 1]);
    expect(readout(view('velocityNorth', 1.5))).toEqual({ Setpoint: '+1.00 m/s', 'True north': '+3.00 m/s', Estimate: '–' });
    expect(readout(view('velocityEast', 2))).toEqual({ Setpoint: '+2.00 m/s', 'True east': '+8.00 m/s', Estimate: '+0.30 m/s' });
    expect(readout(view('velocityNorth', 1))).toEqual({ Setpoint: '–', 'True north': '+2.00 m/s', Estimate: '+0.20 m/s' });
  });

  it('draws a vertical setpoint in every mode but ANGLE, up positive, and the estimate while the core has an altitude', () => {
    const html = view('velocityUp');
    expect(pieces(path(html, 'quad-target'))).toEqual([3]);
    expect(pieces(path(html, 'quad-estimate'))).toEqual([3]);
    expect(readout(view('velocityUp', 1))).toEqual({ Setpoint: '+3.00 m/s', 'True up': '+2.00 m/s', Estimate: '+0.40 m/s' });
    expect(readout(view('velocityUp', 0.5))).toEqual({ Setpoint: '–', 'True up': '+1.00 m/s', Estimate: '+0.40 m/s' });
    expect(view('velocityUp')).toContain('aria-label="Velocity up setpoint, truth and estimate over 4 s, in metres per second, ');
  });
});

describe('heading', () => {
  it('breaks the true heading where it wraps through south, and draws the estimate while the core has one', () => {
    const html = view('heading');
    expect(pieces(path(html, 'quad-true'))).toEqual([2, 3]);
    expect(pieces(path(html, 'quad-estimate'))).toEqual([3]);
  });

  it('reads both from true north, clockwise, within ±180°', () => {
    expect(readout(view('heading', 0.5))).toEqual({ 'True heading': '+179.0°', Estimate: '+170.0°' });
    expect(readout(view('heading', 1.5))).toEqual({ 'True heading': '-173.0°', Estimate: '+170.0°' });
    expect(readout(view('heading', 0))).toEqual({ 'True heading': '+175.0°', Estimate: '–' });
    expect(view('heading')).toContain('aria-label="True heading and its estimate over 4 s, in degrees, ');
  });
});

describe('mission', () => {
  it('counts the waypoint flown next from 1, and none once the mission in force is empty', () => {
    const html = view('mission');
    expect(pieces(path(html, 'quad-true'))).toEqual([4]);
    expect(readout(view('mission', 1))).toEqual({ Waypoint: 'waypoint 2' });
    expect(readout(view('mission', 0))).toEqual({ Waypoint: 'waypoint 1' });
    expect(readout(view('mission', 2))).toEqual({ Waypoint: '–' });
    expect(html).toContain('aria-label="The waypoint flown next over 4 s, ');
  });

  it('counts the scenario’s mission until an event replaces it', () => {
    const none = panelContext(idealImuParams, [], CONTROL_DT_S, { ...place, mission: [] });
    expect(none.navigation?.missionLength(2)).toBe(0);
    const loaded = panelContext(idealImuParams, [{ tick: 2, event: { kind: 'mission', waypoints: mission, current: 0 } }], CONTROL_DT_S, {
      ...place,
      mission: [],
    });
    expect([0.5, 1, 1.5].map((tS) => loaded.navigation?.missionLength(tS))).toEqual([0, 2, 2]);
  });
});

it('has no navigation without a place', () => {
  expect(panelContext(idealImuParams, events, CONTROL_DT_S).navigation).toBeUndefined();
});

describe('in the charts', () => {
  type ResizeCallback = (entries: { contentRect: { width: number } }[]) => void;
  let resize: ResizeCallback | undefined;
  beforeEach(() => {
    vi.stubGlobal(
      'ResizeObserver',
      class {
        constructor(callback: ResizeCallback) {
          resize = callback;
        }
        observe() {}
        disconnect() {}
      },
    );
  });
  afterEach(() => {
    cleanup();
    vi.unstubAllGlobals();
  });

  const charts = (withPlace?: ChartPlace) => (
    <QuadCharts
      samples={samples}
      events={events}
      imu={idealImuParams}
      place={withPlace}
      durationS={DURATION_S}
      controlDtS={CONTROL_DT_S}
      criteria={criteria}
      hoverS={null}
      onHover={() => {}}
    />
  );

  const tabs = () => screen.getAllByRole('tab').map((tab) => [tab.textContent, tab.getAttribute('aria-selected')]);

  it('adds a navigation group for a run with a place, shown first, its altitude chart replacing the one beside the motors', () => {
    render(charts(place));
    act(() => resize?.([{ contentRect: { width: 600 } }]));
    expect(tabs()).toEqual([
      ['Navigation', 'true'],
      ['Attitude', 'false'],
      ['Rate loops', 'false'],
      ['Motors', 'false'],
      ['IMU and estimator', 'false'],
    ]);
    const section = screen.getByRole('tabpanel', { name: 'Navigation' });
    const legends = [...section.querySelectorAll('ul.legend')].map((ul) => [...ul.querySelectorAll('li')].map((li) => li.textContent));
    expect(legends).toEqual([
      ['True north', 'GPS', 'Estimate'],
      ['True east', 'GPS', 'Estimate'],
      ['True altitude', 'Barometer', 'Estimate'],
      ['Setpoint', 'True north', 'Estimate'],
      ['Setpoint', 'True east', 'Estimate'],
      ['Setpoint', 'True up', 'Estimate'],
      ['True heading', 'Estimate'],
    ]);
    expect(section.querySelectorAll('svg')).toHaveLength(8);
    expect(screen.getByRole('img', { name: /^True altitude, the barometer/ })).toBeTruthy();
    fireEvent.click(screen.getByRole('tab', { name: 'Motors' }));
    expect(screen.getAllByRole('img').map((img) => img.getAttribute('aria-label')?.split(' over ')[0])).toEqual(['Commands of the four motors']);
  });

  it('keeps the groups of a run without one, the attitude first', () => {
    render(charts());
    expect(tabs()).toEqual([
      ['Attitude', 'true'],
      ['Rate loops', 'false'],
      ['Motors and altitude', 'false'],
      ['IMU and estimator', 'false'],
    ]);
  });

  it('keeps the group picked for a run that has it too, and goes back to the first for one that does not', () => {
    const view = render(charts());
    fireEvent.click(screen.getByRole('tab', { name: 'Rate loops' }));
    view.rerender(charts(place));
    expect(screen.getByRole('tab', { selected: true }).textContent).toBe('Rate loops');

    fireEvent.click(screen.getByRole('tab', { name: 'Navigation' }));
    view.rerender(charts());
    expect(screen.getByRole('tab', { selected: true }).textContent).toBe('Attitude');
    view.rerender(charts(place));
    expect(screen.getByRole('tab', { selected: true }).textContent).toBe('Navigation');
  });

  const rows = (panel: QuadPanelName) => {
    const { container } = render(<QuadTable panel={panel} samples={samples} context={context} controlDtS={CONTROL_DT_S} />);
    const head = [...container.querySelectorAll('th')].map((th) => th.textContent);
    const body = [...container.querySelectorAll('tbody tr')].map((tr) => [...tr.querySelectorAll('td')].map((td) => td.textContent));
    const summary = container.querySelector('summary')?.textContent;
    cleanup();
    return { summary, head, body };
  };

  it.each<[QuadPanelName, string, string[], string[]]>([
    ['positionNorth', 'Position north', ['True north (m)', 'GPS (m)', 'Estimate (m)'], ['2.0', '+4.00', '+1.00', signed(estimate.x)]],
    ['positionEast', 'Position east', ['True east (m)', 'GPS (m)', 'Estimate (m)'], ['2.0', '-4.00', '+2.00', signed(estimate.y)]],
    ['navAltitude', 'Altitude', ['True altitude (m)', 'Barometer (m)', 'Estimate (m)'], ['2.0', '+4.00', '+2.50', '–']],
    ['velocityNorth', 'Velocity north', ['Setpoint (m/s)', 'True north (m/s)', 'Estimate (m/s)'], ['2.0', '+1.00', '+4.00', '+0.20']],
    ['velocityEast', 'Velocity east', ['Setpoint (m/s)', 'True east (m/s)', 'Estimate (m/s)'], ['2.0', '+2.00', '+8.00', '+0.30']],
    ['velocityUp', 'Velocity up', ['Setpoint (m/s)', 'True up (m/s)', 'Estimate (m/s)'], ['2.0', '+3.00', '+4.00', '–']],
    ['heading', 'Heading', ['True heading (°)', 'Estimate (°)'], ['2.0', '-169.0', '–']],
    ['mission', 'Mission', ['Waypoint'], ['2.0', '–']],
  ])('lists the %s chart in a table with the units in the headers', (panel, title, head, last) => {
    const table = rows(panel);
    expect(table.summary).toBe(`${title} table (every 0.1 s)`);
    expect(table.head).toEqual(['t (s)', ...head]);
    expect(table.body).toHaveLength(5);
    expect(table.body[4]).toEqual(last);
  });
});
