import type { QuadParams } from '@dronelab/physics';
import type { QuadInitial, QuadSample } from '@dronelab/scenarios';
import { useEffect, useMemo, useRef, useState } from 'react';
import { PerspectiveCamera, WebGLRenderer, type Camera, type Scene } from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';

import { formatSigned } from './chart';
import { airText, lastTouchdown } from './environment';
import { headingDeg } from './heading';
import { posed, poseAt, sceneNavigation, shownSample, type MapRun } from './map';
import { createQuadScene, type Pose, type Preset, type QuadScene, type SceneColors, type SceneNavigation } from './scene';
import { SeriesTable } from './QuadCharts';
import './view.css';

const FOV_DEG = 50;

// The part of WebGLRenderer the view uses, so a test can stand in for it without WebGL.
export interface SceneRenderer {
  setPixelRatio(ratio: number): void;
  setSize(width: number, height: number): void;
  render(scene: Scene, camera: Camera): void;
  dispose(): void;
}

export type CreateRenderer = (canvas: HTMLCanvasElement) => SceneRenderer;

function webGlRenderer(canvas: HTMLCanvasElement): SceneRenderer {
  // Asked first, as three asks: without WebGL it logs an error of its own before it throws.
  const context = canvas.getContext('webgl2', { antialias: true, alpha: true });
  if (!context) throw new Error('WebGL 2 is not available');
  return new WebGLRenderer({ canvas, context, antialias: true, alpha: true });
}

// Wide on a desktop, not too short on a phone.
export const viewHeight = (width: number) => Math.min(500, Math.max(240, Math.round((width * 9) / 16)));

const css = (el: Element, name: string, fallback: string) => getComputedStyle(el).getPropertyValue(name).trim() || fallback;

function sceneColors(el: Element): SceneColors {
  return {
    clockwise: css(el, '--quad-slot-1', '#2a78d6'),
    counterClockwise: css(el, '--quad-slot-2', '#eb6834'),
    nose: css(el, '--text-primary', '#0b0b0b'),
    hub: css(el, '--text-muted', '#898781'),
    track: css(el, '--text-secondary', '#52514e'),
    grid: css(el, '--axis', '#c3c2b7'),
    route: css(el, '--text-secondary', '#52514e'),
    target: css(el, '--quad-slot-2', '#eb6834'),
  };
}

const PRESETS: readonly { preset: Preset; label: string }[] = [
  { preset: 'behind', label: 'Behind' },
  { preset: 'above', label: 'Above' },
  { preset: 'side', label: 'Side' },
];

interface Stage {
  view: QuadScene;
  camera: PerspectiveCamera;
  controls: OrbitControls;
  // Places the model, its track and what it navigates to, and keeps the camera on the model as it moves.
  show(pose: Pose, track: readonly QuadSample[], navigation: SceneNavigation | undefined): void;
  frame(preset: Preset): void;
  // Frames the view from behind again at the next draw, once what it shows is placed.
  reframe(): void;
}

export interface QuadViewProps {
  samples: readonly QuadSample[];
  hoverS: number | null;
  controlDtS: number;
  vehicle: QuadParams;
  initial: QuadInitial;
  // World NED: where the scenario's ground lies, if it has one.
  groundZM?: number;
  // For a run with a place: the waypoints, the route and the target are drawn as the map draws them.
  navigation?: Omit<MapRun, 'samples' | 'initial'>;
  createRenderer?: CreateRenderer;
}

export function QuadView({ samples, hoverS, controlDtS, vehicle, initial, groundZM, navigation, createRenderer = webGlRenderer }: QuadViewProps) {
  const container = useRef<HTMLDivElement>(null);
  const canvas = useRef<HTMLCanvasElement>(null);
  const [stage, setStage] = useState<Stage | null>(null);
  const [error, setError] = useState<string | null>(null);
  const gridAltitudeM = groundZM === undefined ? -initial.positionM.z : -groundZM;
  const { armM } = vehicle;

  const at = useMemo(() => shownSample(samples, hoverS), [samples, hoverS]);
  const shown: QuadSample | undefined = samples[at.index];
  const pose: Pose = useMemo(() => poseAt(samples, at.index, initial), [samples, at.index, initial]);

  useEffect(() => {
    const el = container.current;
    if (!canvas.current || !el) return;
    let renderer: SceneRenderer;
    try {
      renderer = createRenderer(canvas.current);
    } catch (e) {
      setError(e instanceof Error ? e.message : String(e));
      return;
    }
    setError(null);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    const view = createQuadScene(armM, gridAltitudeM, sceneColors(el));
    const camera = new PerspectiveCamera(FOV_DEG, 16 / 9, 0.1, 100);
    const controls = new OrbitControls(camera, canvas.current);
    let measured = false;
    let placed = false;
    let framed = false;

    const draw = () => {
      // The container can be measured before the first show, which places the model and its waypoints.
      if (!measured || !placed) return;
      // Framed at the first draw that knows the view's shape, from behind as a pilot would see it.
      if (!framed) {
        controls.target.copy(view.frame(camera, 'behind'));
        framed = true;
      }
      view.clip(camera, controls.target);
      renderer.render(view.scene, camera);
    };
    controls.addEventListener('change', draw);

    const observer = new ResizeObserver(([entry]) => {
      const width = Math.round(entry?.contentRect.width ?? 0);
      // Hidden, as behind another tab: nothing to draw until it shows again.
      measured = width > 0;
      if (!measured) return;
      const height = viewHeight(width);
      renderer.setSize(width, height);
      camera.aspect = width / height;
      camera.updateProjectionMatrix();
      draw();
    });
    observer.observe(el);

    const scheme = window.matchMedia?.('(prefers-color-scheme: dark)');
    const recolor = () => {
      view.recolor(sceneColors(el));
      draw();
    };
    scheme?.addEventListener('change', recolor);

    setStage({
      view,
      camera,
      controls,
      show(next, track, navigation) {
        const before = view.quad.position.clone();
        view.show(next);
        view.setTrack(track.filter(posed).map((s) => s.positionM));
        // A run without navigation after one with it leaves nothing of the last behind.
        view.setNavigation(navigation ?? { waypoints: [], target: null });
        placed = true;
        const moved = view.quad.position.clone().sub(before);
        camera.position.add(moved);
        controls.target.add(moved);
        draw();
      },
      frame(preset) {
        controls.target.copy(view.frame(camera, preset));
        draw();
      },
      reframe() {
        framed = false;
      },
    });

    return () => {
      observer.disconnect();
      scheme?.removeEventListener('change', recolor);
      controls.dispose();
      view.dispose();
      renderer.dispose();
      setStage(null);
    };
  }, [createRenderer, armM, gridAltitudeM]);

  const flown = useMemo(() => navigation && sceneNavigation({ ...navigation, samples, initial }, at), [navigation, samples, initial, at]);

  // Another run, picked or imported, is framed afresh with its waypoints, and again once its own samples
  // come in: the render that changes the run can still hold the last run's, whose track would set how
  // far back the camera stands. A reset or an edit keeps the camera where it was put.
  const framedRun = useRef<{ initial: QuadInitial; mission?: MapRun['mission']; lastSamples: readonly QuadSample[] | null }>({
    initial,
    mission: navigation?.mission,
    lastSamples: null,
  });
  useEffect(() => {
    if (!stage) return;
    const run = framedRun.current;
    if (initial !== run.initial || navigation?.mission !== run.mission) {
      framedRun.current = { initial, mission: navigation?.mission, lastSamples: samples };
      stage.reframe();
    } else if (run.lastSamples && samples !== run.lastSamples) {
      run.lastSamples = null;
      stage.reframe();
    }
    stage.show(pose, samples, flown);
  }, [stage, pose, samples, flown, initial, navigation?.mission]);

  const altitudeM = -pose.positionM.z;
  const readout = shown ? `${at.hovered ? 'Hovered' : 'Latest'}: t = ${shown.tS.toFixed(3)} s` : 'Before the first tick';
  const where =
    shown && !posed(shown)
      ? 'no data'
      : `north ${formatSigned(pose.positionM.x, 2)} m, east ${formatSigned(pose.positionM.y, 2)} m, altitude ${formatSigned(altitudeM, 2)} m, heading ${headingDeg(pose)}°`;
  const touchdown = useMemo(() => lastTouchdown(samples, at.index), [samples, at.index]);
  const surroundings = shown && [
    airText(shown.windMS),
    groundZM !== undefined || shown.contact ? (shown.contact ? 'on the ground' : 'in the air') : null,
    touchdown && `last touchdown ${touchdown.speedMS.toFixed(2)} m/s at ${touchdown.tS.toFixed(2)} s`,
  ].filter((part) => part).join(', ');

  return (
    <div className="quad-view">
      <p className="pid-caption">
        The quad at the latest sample, or at the time a chart is hovered, over a grid {groundZM === undefined ? 'at its start altitude' : 'on the ground'}
      </p>
      <ul className="legend pid-legend">
        <li>
          <span className="key view-clockwise" />
          Clockwise prop
        </li>
        <li>
          <span className="key view-counter-clockwise" />
          Counter-clockwise prop
        </li>
        <li>
          <span className="key view-nose" />
          Nose
        </li>
        <li>
          <span className="key view-track" />
          Track
        </li>
        {navigation && (
          <>
            <li>
              <span className="key view-route" />
              Waypoints and route
            </li>
            <li>
              <span className="key view-target" />
              Target
            </li>
          </>
        )}
      </ul>
      <div ref={container} className="view-stage">
        <canvas ref={canvas} role="img" aria-label={`The quad in 3D. ${readout}: ${where}.`} hidden={error !== null} />
        {error && <p className="subtitle">The 3D view needs WebGL: {error}.</p>}
      </div>
      <div className="view-tools">
        {/* Not a live region: during a run it would announce every frame. */}
        <p className="view-readout">
          {readout} · {where}
          {surroundings && ` · ${surroundings}`}
        </p>
        <div className="presets" role="group" aria-label="Camera">
          {PRESETS.map(({ preset, label }) => (
            <button key={preset} type="button" disabled={!stage} onClick={() => stage?.frame(preset)}>
              {label}
            </button>
          ))}
        </div>
      </div>
      <PositionTable samples={samples} controlDtS={controlDtS} />
    </div>
  );
}

const POSITION = [
  { key: 'north', label: 'North', value: (s: QuadSample) => s.positionM.x },
  { key: 'east', label: 'East', value: (s: QuadSample) => s.positionM.y },
  { key: 'down', label: 'Down', value: (s: QuadSample) => s.positionM.z },
];

const positionCell = (v: number) => formatSigned(v, 2);

export function PositionTable({ samples, controlDtS }: { samples: readonly QuadSample[]; controlDtS: number }) {
  return <SeriesTable title="Position" series={POSITION} unit="m" cell={positionCell} samples={samples} controlDtS={controlDtS} />;
}
