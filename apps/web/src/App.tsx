import { createFlightCore, type FlightCore, type FlightParams } from '@dronelab/flight-wasm';
import wasmUrl from '@dronelab/flight-wasm/wasm/flight_core.wasm?url';
import { hoverCommand } from '@dronelab/physics';
import {
  evaluateAxisRun,
  evaluateQuadRun,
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
import { compareRuns, HilCore, type DeviceClock, type DeviceSession, type LogModel, type ReplayResult } from '@dronelab/telemetry';
import { lazy, Suspense, useCallback, useEffect, useId, useMemo, useRef, useState, useSyncExternalStore, type CSSProperties } from 'react';

import { AxisRunCharts, AxisRunSubtitle } from './AxisRunView';
import { BUILT_IN, NO_EVENTS, SQUARE_MISSION, type Choice } from './builtIn';
import { formatDeg } from './chart';
import { placeB, readRunLog, runBOfLog, runBOfReplay, runLogModel, type RunA, type RunB } from './compareRun';
import { ConnectButton, ModeSwitch, StopAll, type Mode } from './hardware/HardwareBar';
import { HardwareView } from './hardware/HardwareView';
import { pageOpener, type BoardOpener } from './hardware/opener';
import { useDevice } from './hardware/useDevice';
import { boardCore, hilRunCore, STOP_ALL_REASON, stm32Unavailable, type CoreChoice } from './hil';
import { CoreSwitch, HilStrip } from './HilStrip';
import { ImuPanel, keepTunedImu } from './ImuPanel';
import { KickControl } from './KickControl';
import { logRunOf, type LogRun } from './logRun';
import { LogRunView } from './LogRunView';
import { keepMission } from './map';
import { keepTunedMotors, MotorsPanel } from './MotorsPanel';
import { nextTask, replayJob, rerunJob, verdictText, wholeParams, type Rerun, type Schedule } from './openLoop';
import { QuadCharts, type ChartCompare } from './QuadCharts';
import { isAxisRecording } from './recordingFile';
import { RecordingPanel } from './RecordingPanel';
import { runLogInput, type RunCore } from './runLog';
import { keepTunedSensors, SensorPanel } from './SensorPanel';
import { SetpointPanel } from './SetpointPanel';
import { Tabs } from './Tabs';
import { periodClock } from './tickClock';
import { LogProgress, RunProgress, Timeline } from './Timeline';
import { gainsApart, keepTunedGains, TuningPanel } from './TuningPanel';
import { useLogPlayback } from './useLogPlayback';
import { useOpenLoop } from './useOpenLoop';
import { useQuadSim, type BoardCore, type SimCore } from './useQuadSim';
import { useReplay } from './useReplay';
import { useTimeline } from './useTimeline';
import { ViewBoundary } from './ViewBoundary';
import { keepTunedWind, WindPanel } from './WindPanel';
import './dashboard.css';
import './run-tools.css';

const DEG = 180 / Math.PI;

// three.js and MapLibre are most of the bundle; split off, the run and its charts do not wait for them.
const QuadView = lazy(() => import('./QuadView').then((module) => ({ default: module.QuadView })));
const MapView = lazy(() => import('./MapView').then((module) => ({ default: module.MapView })));

async function loadWasm(): Promise<ArrayBuffer> {
  const response = await fetch(wasmUrl);
  if (!response.ok) throw new Error(`flight_core.wasm: HTTP ${response.status}`);
  return response.arrayBuffer();
}

const REPLAY = 'the replay through this core';
const LIVE_RETUNE = 'The run has ended; Reset starts over with these gains, and a replay or re-run compared as B flies them from its start.';
const REPLAY_RETUNE = 'The run has ended; Reset replays the recording, and a replay or re-run compared as B flies these gains from its start.';
const LOG_RETUNE = 'A log’s gains fly nothing here: a replay compared as B flies these from its start.';

const NO_WAYPOINTS: readonly QuadWaypoint[] = [];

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
        `, with each waypoint reached in turn, every leg within ${criteria.mission.maxLegS} s and overshooting its waypoint by no more than ${criteria.mission.maxOvershootM} m`}
      . Held still until {scenario.releaseS} s after the core aligns.
    </p>
  );
}

// A pass at a glance; a fail with its reasons a click away, as they run long.
function Verdict({ verdict }: { verdict: QuadVerdict }) {
  if (verdict.passed) {
    return (
      <p className="verdict-chip">
        <span className="icon good" aria-hidden="true">
          ✓
        </span>
        Pass
      </p>
    );
  }
  return (
    <details
      className="verdict-chip verdict-fail"
      onKeyDown={(e) => {
        if (e.key === 'Escape') e.currentTarget.open = false;
      }}
    >
      <summary>
        <span className="icon critical" aria-hidden="true">
          ✗
        </span>
        Fail
      </summary>
      <ul className="verdict-reasons">
        {verdict.failures.map((failure, i) => (
          <li key={i}>{failure}</li>
        ))}
      </ul>
    </details>
  );
}

// The built-in scenarios, after the one the page was given if it is not one of them.
function ScenarioPicker({ given, chosen, disabled, onChoose }: { given: Choice; chosen: Choice; disabled: boolean; onChoose(choice: Choice): void }) {
  const id = useId();
  const choices = BUILT_IN.includes(given) ? BUILT_IN : [given, ...BUILT_IN];
  return (
    <div className="scenario-picker">
      <label htmlFor={id}>
        <span className="bar-label">Scenario</span>
      </label>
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

type View = 'map' | '3d';

// The bar's height, which the view sticks under: the bar takes a second row on a narrow screen.
function useHeight() {
  const [height, setHeight] = useState(0);
  const measure = useCallback((el: HTMLElement | null) => {
    if (!el) return;
    const observer = new ResizeObserver(() => setHeight(el.offsetHeight));
    observer.observe(el);
    return () => observer.disconnect();
  }, []);
  return { height, measure };
}

// Why STM32 cannot be chosen, kept current as the board tells more of itself.
function useStm32Missing(session: DeviceSession | undefined): string | undefined {
  const subscribe = useCallback((changed: () => void) => session?.subscribe(changed) ?? (() => {}), [session]);
  return useSyncExternalStore(subscribe, () => stm32Unavailable(session));
}

// The board's flight-core while STM32 is chosen; one HilCore per session, closed when left.
function useBoardCore(session: DeviceSession | undefined, clock: DeviceClock, on: boolean) {
  const [made, setMade] = useState<{ hil: HilCore; core: BoardCore; run: RunCore } | null>(null);
  useEffect(() => {
    if (!on || !session) return;
    const hil = new HilCore(session, clock);
    setMade({ hil, core: boardCore(session, hil), run: hilRunCore(hil) });
    return () => {
      hil.close();
      setMade(null);
    };
  }, [on, session, clock]);
  return made;
}

// A built-in scenario given without a schedule plays its own. A replay or re-run yields to the page
// between chunks through `nextChunk`.
export function App({
  scenario: given = SQUARE_MISSION.scenario,
  schedule: givenSchedule,
  nextChunk = nextTask,
  boardOpener,
}: {
  scenario?: QuadScenario;
  schedule?: readonly QuadEventAt[];
  nextChunk?: Schedule;
  boardOpener?: BoardOpener;
}) {
  const [core, setCore] = useState<FlightCore | null>(null);
  const wasm = useRef<ArrayBuffer | null>(null);
  const [loadError, setLoadError] = useState<string | null>(null);
  const [replay, setReplay] = useState<QuadRecording | null>(null);
  // A single-axis file is only viewed, over the live run or a replay: the page shows its recorded run,
  // and the one underneath waits paused until the file is closed, its tools hidden but keeping what
  // was typed in them.
  const [viewed, setViewed] = useState<ImportedAxisRecording | null>(null);
  // A log plays over the live run or a replay as a viewed file does, and replaces a viewed file.
  const [log, setLog] = useState<LogRun | null>(null);
  // Drawn dashed over the run shown, A, and compared with it, until it is removed. A B the page made of
  // an A, `of`, goes with that A.
  const [chosenB, setChosenB] = useState<{ b: RunB; of?: unknown } | null>(null);
  const [hoverS, setHoverS] = useState<number | null>(null);
  // Null until a tab is picked: the map for a run with a place, the 3D view for one without.
  const [view, setView] = useState<View | null>(null);
  // Where the map puts its tools, among the other controls.
  const [mapTools, setMapTools] = useState<HTMLDivElement | null>(null);
  const bar = useHeight();
  // The sim stays mounted, hidden, while the Hardware view is shown, so it keeps its state.
  const [mode, setMode] = useState<Mode>('sim');
  const opener = useMemo(() => boardOpener ?? pageOpener(), [boardOpener]);
  const device = useDevice(opener);
  // A new connection starts on WASM: the board it reaches may run other firmware.
  const [chosenCore, setChosenCore] = useState<{ core: CoreChoice; connection: number }>({ core: 'wasm', connection: 0 });
  const onBoard = chosenCore.core === 'stm32' && chosenCore.connection === device.connection;
  const stm32Missing = useStm32Missing(device.session);
  const board = useBoardCore(device.session, device.clock, onBoard);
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
    loadWasm()
      .then(async (bytes) => {
        wasm.current = bytes;
        setCore(await createFlightCore(bytes));
      })
      .catch((e: unknown) => setLoadError(String(e)));
  }, []);
  // A replay or re-run gets an instance of its own, never the live sim's.
  const newCore = useCallback(() => createFlightCore(wasm.current!), []);

  const simCore: SimCore | null = onBoard ? (board?.core ?? null) : core;
  // What a log of the run names as its core.
  const runCore: RunCore | null = onBoard ? (board?.run ?? null) : core;
  const { live, error: simError } = useQuadSim(scenario, simCore, schedule);
  const replayCheck = useReplay(live, replay);
  const playback = useLogPlayback(log);
  const covered = viewed !== null || log !== null;
  const error = loadError ?? simError;
  // The gains Tuning holds once they fly nothing: after the run, or over a log.
  const [retunedRun, setRetunedRun] = useState<FlightParams | null>(null);
  const [retunedLog, setRetunedLog] = useState<FlightParams | null>(null);
  const flying = live !== null && !live.done;
  useEffect(() => {
    if (flying) setRetunedRun(null);
  }, [flying]);
  useEffect(() => setRetunedLog(null), [log]);
  // During a replay Reset plays the recording again; otherwise it keeps any retune, IMU and sensor
  // change and the mission as edited.
  const timeline = useTimeline(
    covered ? null : live,
    scenario.controlDtS,
    (from) =>
      replay?.events ?? [
        ...keepTunedGains(retunedRun ? { ...from, params: retunedRun } : from, scenario.flight),
        ...keepTunedImu(from, scenario.imu.params),
        ...keepTunedSensors(from, scenario, schedule),
        ...keepTunedWind(from, scenario, schedule),
        ...keepTunedMotors(from, scenario, schedule),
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
    () => finished && evaluateQuadRun(finished.samples, scenario.criteria, { origin, mission, flight: finished.params, events: finished.events }),
    [finished, scenario.criteria, origin, mission],
  );
  const viewedVerdict = useMemo(() => viewed && evaluateAxisRun(viewed.samples, viewed.scenario.criteria), [viewed]);

  // A is the log shown, or the finished live run as Export log writes it, so both sides are a log.
  // Built on first use: converting a long run takes a moment that a run never compared or checked
  // should not cost.
  const logA = useMemo(() => {
    if (viewed) return null;
    if (log) return () => log.model;
    const input = finished && runLogInput(scenario, finished, null, runCore);
    if (!input) return null;
    let model: LogModel | undefined;
    return () => (model ??= runLogModel(input));
  }, [viewed, log, finished, scenario, runCore]);
  const compared = chosenB && (chosenB.of === undefined || chosenB.of === logA) ? chosenB.b : null;
  const columnsA = useMemo(() => (compared && logA ? logA().columns : null), [compared, logA]);
  const comparison = useMemo(() => compared && columnsA && compareRuns(columnsA, compared.run.model.columns), [compared, columnsA]);
  // The live run's log starts at its tick 0, its period the header's f32.
  const runA = useMemo<RunA>(
    () =>
      log
        ? { clock: log.clock, startUs: log.startUs, controlDtS: log.controlDtS, ...(log.origin && { origin: log.origin }) }
        : { clock: periodClock(scenario.controlDtS), startUs: 0, controlDtS: Math.fround(scenario.controlDtS), ...(origin && { origin }) },
    [log, scenario.controlDtS, origin],
  );
  const placed = useMemo(() => compared && placeB(compared, runA), [compared, runA]);
  // A log's timeline seeks; the live run's does not, so there the crosshair goes to the divergence.
  const playbackNow = useRef(playback);
  useEffect(() => {
    playbackNow.current = playback;
  });
  const seekTo = useCallback((tick: number, tS: number) => {
    const p = playbackNow.current;
    if (p) p.seekPosition(tick - p.run.clock.firstTick);
    else setHoverS(tS);
  }, []);

  const openLoop = useOpenLoop(logA, nextChunk);
  const logParams = useMemo(() => (log ? wholeParams(scenario.flight, log.model.params[0]?.value) : undefined), [log, scenario.flight]);
  const chooseB = (b: RunB | null) => {
    openLoop.stopB();
    setChosenB(b && { b });
  };
  const madeB = (b: RunB) => setChosenB({ b, of: logA });
  // What Tuning shows, which B flies from its start, named by the gains A flew otherwise.
  const tunedRun = (run: string, model: LogModel) => {
    const flight = log ? (retunedLog ?? logParams) : (retunedRun ?? finished?.params);
    const apart = flight ? gainsApart(flight, model.params.map(({ value }) => value)) : [];
    return { flight, name: apart.length === 0 ? `${run} with A’s gains` : `${run} with ${apart.join(', ')}` };
  };
  const rerun: Rerun | null = !log && finished ? { scenario, events: finished.events } : null;
  const checkReplay = (thenCompare: boolean) => {
    if (!logA) return;
    const done = (result: ReplayResult) => {
      openLoop.checked(result);
      const b = thenCompare && runBOfReplay(result, REPLAY);
      if (b) madeB(b);
    };
    const { check } = openLoop.status;
    if (check) return done(check);
    const model = logA();
    openLoop.run({ what: `Checking ${REPLAY}`, forB: thenCompare, make: async () => replayJob(model, await newCore()), done });
  };
  const comparePinned = () => {
    if (!logA) return;
    const model = logA();
    const { flight, name } = tunedRun('the replay', model);
    openLoop.run({
      what: `Running ${name}`,
      forB: true,
      make: async () => replayJob(model, await newCore(), flight),
      done: (result) => {
        const b = runBOfReplay(result, name);
        if (b) madeB(b);
        else openLoop.fail(verdictText(result, runA.startUs));
      },
    });
  };
  const compareRerun = () => {
    if (!logA || !rerun || !finished) return;
    const { flight = finished.params, name } = tunedRun('a re-run', logA());
    openLoop.run({
      what: `Flying ${name}`,
      forB: true,
      make: async () => rerunJob(rerun, await newCore(), flight),
      done: (bytes) => madeB(runBOfLog({ fileName: name, ...readRunLog(bytes) })),
    });
  };
  const compare = useMemo<ChartCompare | undefined>(
    () =>
      compared && placed
        ? {
            ...placed,
            name: compared.name,
            comparison,
            onSeek: ({ tick, tS }) => seekTo(tick, tS),
          }
        : undefined,
    [compared, placed, comparison, seekTo],
  );
  const mapCompare = useMemo(() => (compared && comparison ? { tracks: comparison.tracks, name: compared.name } : undefined), [compared, comparison]);
  const shown = viewed?.scenario ?? scenario;

  const choose = (picked: Choice) => {
    setChosen(picked);
    setMoved(null);
    timeline.play();
  };
  const replaying = replay !== null;
  // Choosing STM32 starts a run on the board that waits for Arm HIL; leaving it disarms the board.
  const chooseCore = (picked: CoreChoice) => {
    if (picked === chosenCore.core && chosenCore.connection === device.connection) return;
    if (picked === 'wasm') device.session?.disarm();
    else timeline.pause();
    setChosenCore({ core: picked, connection: device.connection });
  };
  const shownCore: CoreChoice = onBoard ? 'stm32' : 'wasm';

  return (
    <>
      <header ref={bar.measure} className="app-bar">
        <div className="app-bar-row">
          <h1>DroneLab</h1>
          <ModeSwitch mode={mode} onChange={setMode} />
          {mode === 'hardware' && <ConnectButton device={device} />}
          {mode === 'sim' && !covered && !replaying && <CoreSwitch core={shownCore} stm32Missing={stm32Missing} onChange={chooseCore} />}
          {mode === 'sim' && live && (
            <>
              <ScenarioPicker given={givenChoice} chosen={chosen} disabled={replaying || covered} onChoose={choose} />
              {playback ? (
                <Timeline
                  controls={playback}
                  tick={0}
                  done={playback.done}
                  controlDtS={playback.run.controlDtS}
                  durationS={playback.run.durationS}
                  scrub={{
                    timeS: playback.timeS,
                    position: playback.position,
                    lastPosition: playback.lastPosition,
                    markers: playback.run.markers,
                    onSeek: playback.seekPosition,
                  }}
                />
              ) : (
                <Timeline
                  controls={timeline}
                  tick={viewed?.samples.length ?? live.tick}
                  done={live.done || live.halted !== undefined}
                  controlDtS={shown.controlDtS}
                  durationS={shown.durationS}
                  disabled={viewed !== null}
                />
              )}
              {playback ? (
                <LogProgress playing={playback.playing} timeS={playback.timeS} durationS={playback.run.durationS} />
              ) : viewedVerdict ? (
                <Verdict verdict={viewedVerdict} />
              ) : verdict ? (
                <Verdict verdict={verdict} />
              ) : (
                <RunProgress playing={timeline.playing} tick={live.tick} controlDtS={scenario.controlDtS} durationS={scenario.durationS} />
              )}
            </>
          )}
          <StopAll device={device} onStop={onBoard && live && !live.done ? () => live.halt(STOP_ALL_REASON) : undefined} />
        </div>
        {mode === 'sim' && onBoard && device.session && (
          <HilStrip
            session={device.session}
            clock={device.clock}
            hil={board?.hil ?? null}
            tick={live?.tick ?? 0}
            controlDtS={scenario.controlDtS}
            halted={live?.halted}
          />
        )}
      </header>
      {mode === 'hardware' && (
        <main className="dashboard">
          <HardwareView device={device} />
        </main>
      )}
      <main className="dashboard" hidden={mode !== 'sim'} style={{ '--bar-height': `${bar.height}px` } as CSSProperties}>
        <header className="run-head">
          <h2>{playback ? playback.run.fileName : capitalized(shown.name)}</h2>
          {playback ? (
            <p className="subtitle">
              A log played back frame by frame, as a link delivers them
              {playback.run.truth ? '.' : ': it has no truth, so the map and the 3D view show the estimate.'}
            </p>
          ) : viewed ? (
            <AxisRunSubtitle recording={viewed} />
          ) : (
            <QuadSubtitle scenario={scenario} />
          )}
        </header>

        {error && <p className="verdict">{error}</p>}
        {live?.halted && (
          <p className="verdict" role="status">
            The run stopped: {live.halted}. Reset starts a new run.
          </p>
        )}
        {!live && !error && <p className="subtitle">Loading flight core…</p>}

        {live && (
          <>
            <div className="run" hidden={covered}>
              <div className="workspace">
                <section className="card views" aria-label="Views">
                  <Tabs<View>
                    label="Views"
                    tabs={[
                      {
                        id: 'map',
                        label: 'Map',
                        keep: true,
                        panel: origin ? (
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
                                toolsIn={mapTools}
                                compare={covered ? undefined : mapCompare}
                              />
                            </Suspense>
                          </ViewBoundary>
                        ) : (
                          <div className="no-map">
                            <p className="subtitle">This run has no location, so there is no map: its scenario sets no origin.</p>
                            {!replaying && (
                              <p className="subtitle">
                                Pick a scenario with a place to fly it over the map, such as{' '}
                                <button type="button" className="link-button" onClick={() => choose(SQUARE_MISSION)}>
                                  {capitalized(SQUARE_MISSION.scenario.name)}
                                </button>
                                .
                              </p>
                            )}
                          </div>
                        ),
                      },
                      {
                        id: '3d',
                        label: '3D',
                        keep: true,
                        panel: (
                          <ViewBoundary name="3D view">
                            <Suspense fallback={<p className="subtitle">Loading the 3D view…</p>}>
                              <QuadView
                                samples={live.samples}
                                hoverS={hoverS}
                                controlDtS={scenario.controlDtS}
                                vehicle={scenario.vehicle}
                                initial={scenario.initial}
                                groundZM={scenario.ground?.zM}
                                navigation={navigation}
                              />
                            </Suspense>
                          </ViewBoundary>
                        ),
                      },
                    ]}
                    selected={view ?? (origin ? 'map' : '3d')}
                    onSelect={setView}
                  />
                </section>
                <aside className="card controls" aria-label="Controls">
                  <SetpointPanel live={live} defaults={scenario.target} hoverThrottle={hoverCommand(scenario.vehicle)} replaying={replaying} origin={origin} />
                  <div ref={setMapTools} className="map-tools-slot" />
                  <KickControl live={live} />
                  <details className="more-controls">
                    <summary>IMU</summary>
                    <ImuPanel live={live} defaults={scenario.imu.params} replaying={replaying} />
                  </details>
                  {(scenario.gps || scenario.baro || scenario.mag) && (
                    <details className="more-controls">
                      <summary>Sensors</summary>
                      <SensorPanel live={live} scenario={scenario} replaying={replaying} />
                    </details>
                  )}
                  <details className="more-controls">
                    <summary>Wind</summary>
                    <WindPanel live={live} scenario={scenario} replaying={replaying} />
                  </details>
                  <details className="more-controls">
                    <summary>Motors</summary>
                    <MotorsPanel live={live} scenario={scenario} replaying={replaying} />
                  </details>
                </aside>
              </div>
              <section className="card charts">
                <QuadCharts
                  samples={live.samples}
                  events={live.events}
                  imu={scenario.imu.params}
                  place={place}
                  durationS={scenario.durationS}
                  controlDtS={scenario.controlDtS}
                  criteria={scenario.criteria}
                  compare={covered ? undefined : compare}
                  hoverS={hoverS}
                  onHover={setHoverS}
                />
              </section>
              <details className="card more-controls tuning-card">
                <summary>Tuning</summary>
                <TuningPanel
                  live={live}
                  defaults={scenario.flight}
                  replaying={replaying}
                  retune={live.done ? { params: retunedRun ?? live.params, onChange: setRetunedRun, hint: replaying ? REPLAY_RETUNE : LIVE_RETUNE } : undefined}
                />
              </details>
            </div>
            {viewed && (
              <section className="card">
                <AxisRunCharts recording={viewed} />
              </section>
            )}
            {playback && (
              <LogRunView playback={playback} vehicle={scenario.vehicle} hoverS={hoverS} onHover={setHoverS} compare={compare} mapCompare={mapCompare} />
            )}
            {playback && logParams && (
              <details className="card more-controls tuning-card">
                <summary>Tuning</summary>
                <TuningPanel live={live} defaults={logParams} retune={{ params: retunedLog ?? logParams, onChange: setRetunedLog, hint: LOG_RETUNE }} />
              </details>
            )}
            <RecordingPanel
              scenario={scenario}
              live={live}
              imported={viewed ?? replay}
              check={replayCheck}
              core={runCore}
              log={log}
              onImportLog={(imported) => {
                setViewed(null);
                setLog(logRunOf(imported));
              }}
              onImport={(recording) => {
                setLog(null);
                if (isAxisRecording(recording)) {
                  setViewed(recording);
                } else {
                  setViewed(null);
                  setReplay(recording);
                  timeline.play();
                }
              }}
              onClose={() => (log ? setLog(null) : viewed ? setViewed(null) : setReplay(null))}
              compared={compared}
              onCompare={chooseB}
              onRemoveCompared={() => chooseB(null)}
              openLoop={
                viewed
                  ? undefined
                  : {
                      status: openLoop.status,
                      startUs: runA.startUs,
                      rerun: rerun !== null,
                      onCheck: () => checkReplay(false),
                      onCompare: (kind) => (kind === 'replay' ? checkReplay(true) : kind === 'pinned' ? comparePinned() : compareRerun()),
                      onJump: (tick) => seekTo(tick, runA.clock.timeS(tick)),
                    }
              }
            />
          </>
        )}
      </main>
    </>
  );
}
