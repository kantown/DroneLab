import { createFlightCore, type FlightCore } from '@dronelab/flight-wasm';
import wasmUrl from '@dronelab/flight-wasm/wasm/flight_core.wasm?url';
import { hoverCommand } from '@dronelab/physics';
import {
  evaluateAxisRun,
  evaluateQuadRun,
  quadAltitudeStep,
  quadAltitudeStepSchedule,
  quadCompassOutage,
  quadCompassOutageSchedule,
  quadFastLeg,
  quadGpsOutage,
  quadGpsOutageSchedule,
  quadLongGpsOutage,
  quadLongGpsOutageSchedule,
  quadPositionHold,
  quadRollRecovery,
  quadSquareMission,
  quadUncalibratedCompass,
  relocateQuadScenario,
  tiltRad,
  type ImportedAxisRecording,
  type QuadCriteria,
  type QuadEventAt,
  type QuadRecording,
  type QuadScenario,
  type QuadVerdict,
  type QuadWaypoint,
  type Tilt,
} from '@dronelab/scenarios';
import { lazy, Suspense, useEffect, useId, useMemo, useState } from 'react';

import { AxisRunCharts, AxisRunSubtitle } from './AxisRunView';
import { formatDeg } from './chart';
import { ImuPanel, keepTunedImu } from './ImuPanel';
import { KickControl } from './KickControl';
import { keepMission } from './map';
import { QuadCharts } from './QuadCharts';
import { isAxisRecording } from './recordingFile';
import { RecordingPanel } from './RecordingPanel';
import { keepTunedSensors, SensorPanel } from './SensorPanel';
import { SetpointPanel } from './SetpointPanel';
import { RunProgress, Timeline } from './Timeline';
import { keepTunedGains, TuningPanel } from './TuningPanel';
import { useQuadSim } from './useQuadSim';
import { useReplay } from './useReplay';
import { useTimeline } from './useTimeline';
import { ViewBoundary } from './ViewBoundary';
import './run-tools.css';

const DEG = 180 / Math.PI;

// three.js and MapLibre are most of the bundle; split off, the run and its charts do not wait for them.
const QuadView = lazy(() => import('./QuadView').then((module) => ({ default: module.QuadView })));
const MapView = lazy(() => import('./MapView').then((module) => ({ default: module.MapView })));

async function loadFlightCore(): Promise<FlightCore> {
  const response = await fetch(wasmUrl);
  if (!response.ok) throw new Error(`flight_core.wasm: HTTP ${response.status}`);
  return createFlightCore(await response.arrayBuffer());
}

const NO_WAYPOINTS: readonly QuadWaypoint[] = [];
const NO_EVENTS: readonly QuadEventAt[] = [];

// A scenario and the events it plays, such as an outage.
interface Choice {
  scenario: QuadScenario;
  schedule: readonly QuadEventAt[];
}
const BUILT_IN: readonly Choice[] = [
  { scenario: quadRollRecovery, schedule: NO_EVENTS },
  { scenario: quadPositionHold, schedule: NO_EVENTS },
  { scenario: quadAltitudeStep, schedule: quadAltitudeStepSchedule },
  { scenario: quadSquareMission, schedule: NO_EVENTS },
  { scenario: quadGpsOutage, schedule: quadGpsOutageSchedule },
  { scenario: quadCompassOutage, schedule: quadCompassOutageSchedule },
  { scenario: quadLongGpsOutage, schedule: quadLongGpsOutageSchedule },
  { scenario: quadUncalibratedCompass, schedule: NO_EVENTS },
  { scenario: quadFastLeg, schedule: NO_EVENTS },
];

const capitalized = (name: string) => name.charAt(0).toUpperCase() + name.slice(1);
const tiltText = ({ rollRad, pitchRad }: Tilt) => `roll ${formatDeg(rollRad * DEG)}, pitch ${formatDeg(pitchRad * DEG)}`;

// Each check the criteria set, as the subtitle words it.
function criteriaClauses(criteria: QuadCriteria): string[] {
  const optional = (limit: number | undefined, clause: (limit: number) => string) => (limit === undefined ? [] : [clause(limit)]);
  return [
    `the tilt error < ${formatDeg(criteria.maxTiltErrorRad * DEG, 1)}`,
    `the yaw rate error < ${formatDeg(criteria.maxYawRateErrorRadS * DEG, 1)}/s`,
    ...optional(criteria.maxPositionErrorM, (m) => `the position error < ${m.toFixed(1)} m`),
    ...optional(criteria.maxAltitudeErrorM, (m) => `the altitude error < ${m.toFixed(2)} m`),
    ...optional(criteria.maxEstimateErrorRad, (rad) => `the tilt estimate error < ${formatDeg(rad * DEG, 2)}`),
    ...optional(criteria.maxClimbMS, (ms) => `the climb rate < ${ms.toFixed(1)} m/s`),
    ...optional(criteria.maxAltitudeOvershootM, (m) => `the altitude overshoot < ${m.toFixed(2)} m`),
  ];
}

function QuadSubtitle({ scenario }: { scenario: QuadScenario }) {
  const { criteria } = scenario;
  const clauses = criteriaClauses(criteria);
  return (
    <p className="subtitle">
      {tiltText(tiltRad(scenario.initial.attitude))} → {tiltText(scenario.target)}, pass when {clauses.slice(0, -1).join(', ')} and {clauses.at(-1)} for t
      ∈ [{criteria.settledFromS}, {scenario.durationS}] s
      {criteria.mission &&
        `, with each waypoint reached in turn, every leg within ${criteria.mission.maxLegS} s and no more than ${criteria.mission.maxOvershootM} m past its waypoint`}
      . Held still until {scenario.releaseS} s after the core aligns.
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

// The built-in scenarios, after the one the page was given if it is not one of them.
function ScenarioPicker({ given, chosen, disabled, onChoose }: { given: Choice; chosen: Choice; disabled: boolean; onChoose(choice: Choice): void }) {
  const id = useId();
  const choices = BUILT_IN.includes(given) ? BUILT_IN : [given, ...BUILT_IN];
  return (
    <div className="scenario-picker">
      <label htmlFor={id}>Scenario</label>
      <select id={id} value={choices.indexOf(chosen)} disabled={disabled} onChange={(e) => onChoose(choices[Number(e.target.value)]!)}>
        {choices.map((choice, i) => (
          <option key={i} value={i}>
            {capitalized(choice.scenario.name)}
          </option>
        ))}
      </select>
    </div>
  );
}

// A built-in scenario given without a schedule plays its own.
export function App({ scenario: given = quadRollRecovery, schedule: givenSchedule }: { scenario?: QuadScenario; schedule?: readonly QuadEventAt[] }) {
  const [core, setCore] = useState<FlightCore | null>(null);
  const [loadError, setLoadError] = useState<string | null>(null);
  const [replay, setReplay] = useState<QuadRecording | null>(null);
  // A single-axis file is only viewed, over the live run or a replay: the page shows its recorded run,
  // and the one underneath waits paused until the file is closed, its tools hidden but keeping what
  // was typed in them.
  const [viewed, setViewed] = useState<ImportedAxisRecording | null>(null);
  const [hoverS, setHoverS] = useState<number | null>(null);
  const givenChoice = useMemo(() => {
    const builtIn = BUILT_IN.find((choice) => choice.scenario === given);
    return builtIn && !givenSchedule ? builtIn : { scenario: given, schedule: givenSchedule ?? NO_EVENTS };
  }, [given, givenSchedule]);
  const [chosen, setChosen] = useState(givenChoice);
  // The chosen scenario started at a place picked on the map, its schedule the same.
  const [moved, setMoved] = useState<QuadScenario | null>(null);
  const scenario = replay?.scenario ?? moved ?? chosen.scenario;
  // A replay plays its recorded events, the scenario's schedule among them.
  const schedule = replay ? NO_EVENTS : chosen.schedule;

  useEffect(() => {
    loadFlightCore().then(setCore, (e: unknown) => setLoadError(String(e)));
  }, []);

  const { live, error: simError } = useQuadSim(scenario, core, schedule);
  const replayCheck = useReplay(live, replay);
  const error = loadError ?? simError;
  // During a replay Reset plays the recording again; otherwise it keeps any retune, IMU and sensor
  // change and the mission as edited.
  const timeline = useTimeline(
    viewed ? null : live,
    scenario.controlDtS,
    (from) =>
      replay?.events ?? [
        ...keepTunedGains(from, scenario.flight),
        ...keepTunedImu(from, scenario.imu.params),
        ...keepTunedSensors(from, scenario, schedule),
        ...keepMission(from, scenario.mission ?? []),
        ...schedule,
      ],
  );
  const { origin, mission = NO_WAYPOINTS, target } = scenario;
  const startAltitudeM = -scenario.initial.positionM.z;
  const events = live?.events ?? NO_EVENTS;
  // Stable while the run adds no events, so the views do not redraw what they drew from them.
  const navigation = useMemo(() => origin && { events, origin, target, mission }, [events, origin, target, mission]);
  const place = useMemo(() => origin && { origin, startAltitudeM, mission }, [origin, startAltitudeM, mission]);

  const finished = live?.done ? live : null;
  const verdict = useMemo(
    () => finished && evaluateQuadRun(finished.samples, scenario.criteria, { origin, mission: finished.mission, flight: finished.params }),
    [finished, scenario.criteria, origin],
  );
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
              <ScenarioPicker
                given={givenChoice}
                chosen={chosen}
                disabled={replay !== null}
                onChoose={(picked) => {
                  setChosen(picked);
                  setMoved(null);
                  timeline.play();
                }}
              />
              <KickControl live={live} />
              <SetpointPanel
                live={live}
                defaults={scenario.target}
                hoverThrottle={hoverCommand(scenario.vehicle)}
                replaying={replay !== null}
                origin={origin}
              />
              <ViewBoundary name="3D view">
                <Suspense fallback={<p className="subtitle">Loading the 3D view…</p>}>
                  <QuadView
                    samples={live.samples}
                    hoverS={hoverS}
                    controlDtS={scenario.controlDtS}
                    vehicle={scenario.vehicle}
                    initial={scenario.initial}
                    navigation={navigation}
                  />
                </Suspense>
              </ViewBoundary>
              {origin ? (
                <ViewBoundary name="map">
                  <Suspense fallback={<p className="subtitle">Loading the map…</p>}>
                    <MapView
                      samples={live.samples}
                      events={live.events}
                      hoverS={hoverS}
                      controlDtS={scenario.controlDtS}
                      origin={origin}
                      initial={scenario.initial}
                      target={target}
                      mission={mission}
                      onApply={live.done || replay ? undefined : live.apply}
                      onStartAt={
                        replay
                          ? undefined
                          : (at) => {
                              setMoved(relocateQuadScenario(scenario, at));
                              timeline.play();
                            }
                      }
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
                place={place}
                durationS={scenario.durationS}
                controlDtS={scenario.controlDtS}
                criteria={scenario.criteria}
                hoverS={hoverS}
                onHover={setHoverS}
              />
              <TuningPanel live={live} defaults={scenario.flight} replaying={replay !== null} />
              <ImuPanel live={live} defaults={scenario.imu.params} replaying={replay !== null} />
              {(scenario.gps || scenario.baro || scenario.mag) && <SensorPanel live={live} scenario={scenario} replaying={replay !== null} />}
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
