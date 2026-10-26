import { createFlightCore, type FlightCore } from '@dronelab/flight-wasm';
import wasmUrl from '@dronelab/flight-wasm/wasm/flight_core.wasm?url';
import { hoverCommand } from '@dronelab/physics';
import {
  evaluateAxisRun,
  evaluateQuadRun,
  quadRollRecovery,
  tiltRad,
  type ImportedAxisRecording,
  type QuadRecording,
  type QuadScenario,
  type QuadVerdict,
  type Tilt,
} from '@dronelab/scenarios';
import { lazy, Suspense, useEffect, useMemo, useState } from 'react';

import { AxisRunCharts, AxisRunSubtitle } from './AxisRunView';
import { formatDeg } from './chart';
import { ImuPanel, keepTunedImu } from './ImuPanel';
import { KickControl } from './KickControl';
import { QuadCharts } from './QuadCharts';
import { isAxisRecording } from './recordingFile';
import { RecordingPanel } from './RecordingPanel';
import { SetpointPanel } from './SetpointPanel';
import { RunProgress, Timeline } from './Timeline';
import { keepTunedGains, TuningPanel } from './TuningPanel';
import { useQuadSim } from './useQuadSim';
import { useReplay } from './useReplay';
import { useTimeline } from './useTimeline';
import { ViewBoundary } from './ViewBoundary';

const DEG = 180 / Math.PI;

// three.js and MapLibre are most of the bundle; split off, the run and its charts do not wait for them.
const QuadView = lazy(() => import('./QuadView').then((module) => ({ default: module.QuadView })));
const MapView = lazy(() => import('./MapView').then((module) => ({ default: module.MapView })));

async function loadFlightCore(): Promise<FlightCore> {
  const response = await fetch(wasmUrl);
  if (!response.ok) throw new Error(`flight_core.wasm: HTTP ${response.status}`);
  return createFlightCore(await response.arrayBuffer());
}

const capitalized = (name: string) => name.charAt(0).toUpperCase() + name.slice(1);
const tiltText = ({ rollRad, pitchRad }: Tilt) => `roll ${formatDeg(rollRad * DEG)}, pitch ${formatDeg(pitchRad * DEG)}`;

function QuadSubtitle({ scenario }: { scenario: QuadScenario }) {
  const { criteria } = scenario;
  return (
    <p className="subtitle">
      {tiltText(tiltRad(scenario.initial.attitude))} → {tiltText(scenario.target)}, pass when the tilt error &lt;{' '}
      {formatDeg(criteria.maxTiltErrorRad * DEG, 1)} and the yaw rate error &lt; {formatDeg(criteria.maxYawRateErrorRadS * DEG, 1)}/s for t ∈ [
      {criteria.settledFromS}, {scenario.durationS}] s. Held still until {scenario.releaseS} s after the core aligns.
    </p>
  );
}

function Verdict({ verdict }: { verdict: QuadVerdict }) {
  return (
    <p className="verdict">
      <span className={verdict.passed ? 'icon good' : 'icon critical'} aria-hidden="true">
        {verdict.passed ? '✓' : '✗'}
      </span>
      {verdict.passed ? 'Pass' : `Fail: ${verdict.failures.join('; ')}`}
    </p>
  );
}

export function App({ scenario: initialScenario = quadRollRecovery }: { scenario?: QuadScenario }) {
  const [core, setCore] = useState<FlightCore | null>(null);
  const [loadError, setLoadError] = useState<string | null>(null);
  const [replay, setReplay] = useState<QuadRecording | null>(null);
  // A single-axis file is only viewed, over the live run or a replay: the page shows its recorded run,
  // and the one underneath waits paused until the file is closed, its tools hidden but keeping what
  // was typed in them.
  const [viewed, setViewed] = useState<ImportedAxisRecording | null>(null);
  const [hoverS, setHoverS] = useState<number | null>(null);
  const scenario = replay?.scenario ?? initialScenario;

  useEffect(() => {
    loadFlightCore().then(setCore, (e: unknown) => setLoadError(String(e)));
  }, []);

  const { live, error: simError } = useQuadSim(scenario, core);
  const replayCheck = useReplay(live, replay);
  const error = loadError ?? simError;
  // During a replay Reset plays the recording again; otherwise it keeps any retune and IMU change.
  const timeline = useTimeline(
    viewed ? null : live,
    scenario.controlDtS,
    (from) => replay?.events ?? [...keepTunedGains(from, scenario.flight), ...keepTunedImu(from, scenario.imu.params)],
  );

  const finished = live?.done ? live : null;
  const verdict = useMemo(() => finished && evaluateQuadRun(finished.samples, scenario.criteria), [finished, scenario.criteria]);
  const viewedVerdict = useMemo(() => viewed && evaluateAxisRun(viewed.samples, viewed.scenario.criteria), [viewed]);
  const shown = viewed?.scenario ?? scenario;

  return (
    <main>
      <h1>DroneLab</h1>
      <section className="card">
        <header>
          <h2>{capitalized(shown.name)}</h2>
          {viewed ? <AxisRunSubtitle recording={viewed} /> : <QuadSubtitle scenario={scenario} />}
        </header>

        {error && <p className="verdict">{error}</p>}
        {!live && !error && <p className="subtitle">Loading flight core…</p>}

        {live && (
          <>
            {viewedVerdict ? (
              <Verdict verdict={viewedVerdict} />
            ) : verdict ? (
              <Verdict verdict={verdict} />
            ) : (
              <RunProgress playing={timeline.playing} tick={live.tick} controlDtS={scenario.controlDtS} durationS={scenario.durationS} />
            )}
            <Timeline
              controls={timeline}
              tick={viewed?.samples.length ?? live.tick}
              done={live.done}
              controlDtS={shown.controlDtS}
              durationS={shown.durationS}
              disabled={viewed !== null}
            />
            <div hidden={viewed !== null}>
              <KickControl live={live} />
              <SetpointPanel
                live={live}
                defaults={scenario.target}
                hoverThrottle={hoverCommand(scenario.vehicle)}
                replaying={replay !== null}
              />
              <ViewBoundary name="3D view">
                <Suspense fallback={<p className="subtitle">Loading the 3D view…</p>}>
                  <QuadView
                    samples={live.samples}
                    hoverS={hoverS}
                    controlDtS={scenario.controlDtS}
                    vehicle={scenario.vehicle}
                    initial={scenario.initial}
                  />
                </Suspense>
              </ViewBoundary>
              {scenario.origin ? (
                <ViewBoundary name="map">
                  <Suspense fallback={<p className="subtitle">Loading the map…</p>}>
                    <MapView
                      samples={live.samples}
                      events={live.events}
                      hoverS={hoverS}
                      controlDtS={scenario.controlDtS}
                      origin={scenario.origin}
                      initial={scenario.initial}
                      target={scenario.target}
                      mission={scenario.mission}
                    />
                  </Suspense>
                </ViewBoundary>
              ) : (
                <p className="subtitle">This run has no location, so there is no map: its scenario sets no origin.</p>
              )}
              <QuadCharts
                samples={live.samples}
                events={live.events}
                imu={scenario.imu.params}
                durationS={scenario.durationS}
                controlDtS={scenario.controlDtS}
                criteria={scenario.criteria}
                hoverS={hoverS}
                onHover={setHoverS}
              />
              <TuningPanel live={live} defaults={scenario.flight} replaying={replay !== null} />
              <ImuPanel live={live} defaults={scenario.imu.params} replaying={replay !== null} />
            </div>
            {viewed && <AxisRunCharts recording={viewed} />}
          </>
        )}
      </section>
      {live && (
        <RecordingPanel
          scenario={scenario}
          live={live}
          imported={viewed ?? replay}
          check={replayCheck}
          onImport={(recording) => {
            if (isAxisRecording(recording)) {
              setViewed(recording);
            } else {
              setViewed(null);
              setReplay(recording);
              timeline.play();
            }
          }}
          onClose={() => (viewed ? setViewed(null) : setReplay(null))}
        />
      )}
    </main>
  );
}
