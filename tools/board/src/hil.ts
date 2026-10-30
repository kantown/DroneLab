import type { FlightCore } from '@dronelab/flight-wasm';
import {
  ARM_MODE_HIL_LOCKSTEP,
  ARM_MODE_HIL_REAL_TIME,
  CORE_PLATFORM_STM32,
  ERROR_CONTRACT,
  ERROR_NO_HEARTBEAT,
  ERROR_OUT_OF_RANGE,
  LOG_SOURCE_HIL,
  LOG_SOURCE_SIM,
  MESSAGE_TYPE_ARM,
  type CorePlatform,
  type FlightOutput,
  type HilStatus,
  type HilTick,
  type LogStart,
} from '@dronelab/protocol';
import {
  createQuadSim,
  evaluateQuadRun,
  quadAltitudeStep,
  quadAltitudeStepSchedule,
  quadCompassOutage,
  quadCompassOutageSchedule,
  quadFastLeg,
  quadGpsOutage,
  quadGpsOutageSchedule,
  quadGust,
  quadGustSchedule,
  quadGyroBias,
  quadHover,
  quadImuFreeze,
  quadImuFreezeSchedule,
  quadLongGpsOutage,
  quadLongGpsOutageSchedule,
  quadMotorFailure,
  quadMotorFailureSchedule,
  quadPositionHold,
  quadRollRecovery,
  quadRunToLog,
  quadSquareMission,
  quadTakeoffAndLanding,
  quadTakeoffAndLandingSchedule,
  quadUncalibratedCompass,
  quadWind,
  type QuadEventAt,
  type QuadSample,
  type QuadScenario,
  type QuadSimHalves,
  type QuadVerdict,
} from '@dronelab/scenarios';
import {
  DeviceSession,
  HilCore,
  attitudeAngle,
  compareRuns,
  readLog,
  realTimeOutput,
  replayOpenLoop,
  type DeviceClock,
  type LogModel,
  type ReplayResult,
  type RunComparison,
  type Transport,
} from '@dronelab/telemetry';

import type { SmokeCheck } from './smoke';

const ANSWER_MS = 3000;
const POLL_MS = 20;
// docs/milestones/m7.md, Held against WASM.
const POSITION_BOUND_M = 0.01;
const ATTITUDE_BOUND_RAD = (0.1 * Math.PI) / 180;
// The host's timer while a real-time run catches its physics up with the wall clock.
const PACE_MS = 1;
// docs/milestones/m7.md, Real-time: Criteria.
const COMPUTE_MAX_US = 500;
const STALE_SHARE = 0.05;
const SKIPPED_SHARE = 0.05;
const INPUT_AGE_P99_US = 6000;
const ROUND_TRIP_P99_MS = 15;
const ARM_REFUSALS: Record<number, string> = {
  [ERROR_CONTRACT]: "the board's contract is not this host's",
  [ERROR_NO_HEARTBEAT]: 'no heartbeat in the last 500 ms',
  [ERROR_OUT_OF_RANGE]: 'not a mode it takes: is it the HIL firmware?',
};

export interface HilScenario {
  scenario: QuadScenario;
  schedule: readonly QuadEventAt[];
  // Held to the WASM run at every tick; the others' differences are reported without a bound.
  bounded: boolean;
}

const NO_EVENTS: readonly QuadEventAt[] = [];

export const HIL_SCENARIOS: readonly HilScenario[] = [
  { scenario: quadHover, schedule: NO_EVENTS, bounded: true },
  { scenario: quadRollRecovery, schedule: NO_EVENTS, bounded: true },
  { scenario: quadAltitudeStep, schedule: quadAltitudeStepSchedule, bounded: true },
  { scenario: quadPositionHold, schedule: NO_EVENTS, bounded: false },
  { scenario: quadSquareMission, schedule: NO_EVENTS, bounded: false },
  { scenario: quadGpsOutage, schedule: quadGpsOutageSchedule, bounded: false },
  { scenario: quadCompassOutage, schedule: quadCompassOutageSchedule, bounded: false },
  { scenario: quadFastLeg, schedule: NO_EVENTS, bounded: false },
  { scenario: quadLongGpsOutage, schedule: quadLongGpsOutageSchedule, bounded: false },
  { scenario: quadUncalibratedCompass, schedule: NO_EVENTS, bounded: false },
  // Crashes, turbulence and a weak motor make the two builds' small differences grow.
  { scenario: quadWind, schedule: NO_EVENTS, bounded: false },
  { scenario: quadGust, schedule: quadGustSchedule, bounded: false },
  { scenario: quadTakeoffAndLanding, schedule: quadTakeoffAndLandingSchedule, bounded: false },
  { scenario: quadMotorFailure, schedule: quadMotorFailureSchedule, bounded: false },
  { scenario: quadImuFreeze, schedule: quadImuFreezeSchedule, bounded: false },
  { scenario: quadGyroBias, schedule: NO_EVENTS, bounded: false },
];

// The bench suite: 240 s of flight, the ground and the wind among it. The longer ones run by name.
export const HIL_SUITE: readonly string[] = [
  'hover',
  'roll recovery',
  'altitude step',
  'position hold',
  'square mission',
  'GPS outage',
  'takeoff and landing',
  'gust',
];

// What real-time runs: their verdicts read the truth, the motors and the flags, which HIL_TICK carries.
export const HIL_REAL_TIME: readonly string[] = ['hover', 'roll recovery', 'altitude step'];

export interface HilOptions {
  clock: DeviceClock;
  // Resolves once `ms` have passed on `clock`.
  wait(ms: number): Promise<void>;
  // A fresh in-process core of the page's WASM build, for the reference run and the replay.
  wasmCore(): Promise<FlightCore>;
  // The sim's sources' id, as the page's (apps/web/plugins/simId.ts), for the logs' sessions.
  simId: number;
  // The last HIL build's; without it the board's is shown, not compared.
  firmwareId?: number;
  // Real-time instead of lockstep, for HIL_REAL_TIME's scenarios alone (docs/milestones/m7.md,
  // Real-time).
  realTime?: boolean;
  progress?(step: string): void;
}

export interface HilTiming {
  ticks: number;
  // Undefined when no time passed on the clock.
  ticksPerS?: number;
  // On the host's clock, from sending a tick to its output, or in real-time to the first HIL_TICK
  // that used it.
  roundTripMs: { median: number; p99: number };
  // flight_update on the board, from its statuses during the run.
  computeUs?: { mean: number; max: number };
}

// A real-time run's own figures; the board's counts are its statuses' differences over the run.
export interface HilRealTime {
  // The board's updates.
  updates: number;
  staleTicks: number;
  skippedInputs: number;
  overruns: number;
  // Both ways.
  badCrc: number;
  sequenceGaps: number;
  inputAgeUs: { median: number; p99: number };
  // By tick: the HIL_TICKs that came in it, each input_tick the run's tick of the frame it used.
  hilTicks: HilTick[][];
}

export interface HilRun {
  name: string;
  checks: SmokeCheck[];
  wasm: QuadSample[];
  // As far as the run got.
  hil: QuadSample[];
  // The run as the host recorded it, also of a failed run.
  log?: Uint8Array;
  timing?: HilTiming;
  // WASM as A, the board as B.
  comparison?: RunComparison;
  replay?: ReplayResult;
  // The recorded outputs as A, the replayed ones as B, when the replay diverged.
  replayComparison?: RunComparison;
  realTime?: HilRealTime;
}

export interface HilReport {
  identity: SmokeCheck;
  // The board's header, once it sent one.
  board?: LogStart;
  runs: HilRun[];
}

const hex = (value: number) => `0x${value.toString(16).padStart(8, '0')}`;
const sorted = (values: readonly number[]) => [...values].sort((a, b) => a - b);
const percentile = (values: readonly number[], p: number) => values[Math.min(values.length - 1, Math.ceil(p * values.length) - 1)] ?? NaN;
const mean = (values: readonly number[]) => values.reduce((sum, value) => sum + value, 0) / values.length;
const spread = (values: readonly number[]) => ({ median: percentile(sorted(values), 0.5), p99: percentile(sorted(values), 0.99) });
const percent = (share: number) => `${(share * 100).toFixed(2)} %`;

function verdictText(verdict: QuadVerdict): string {
  return verdict.passed ? 'pass' : `fail (${verdict.failures.join('; ')})`;
}

// Without when: on a board that is not bit for bit, a criterion may fail a little earlier or later.
const failedCriteria = ({ failures }: QuadVerdict) => failures.map((failure) => failure.replace(/ violated at t=\S+ s$/, '')).join('\n');

function modelOf(bytes: Uint8Array): LogModel {
  const read = readLog(bytes);
  if (!read.ok) throw new Error(`the run's own log does not read: ${read.reason}`);
  return read.model;
}

// Each scenario in lockstep or real-time on a HIL board over `transport`, held against the same
// scenario on WASM (docs/milestones/m7.md, Tools). Closes the transport at the end. The board is
// armed only for each run and disarmed after it, however it ends.
export async function hil(transport: Transport, scenarios: readonly HilScenario[], options: HilOptions): Promise<HilReport> {
  const { clock, wait } = options;
  const progress = options.progress ?? (() => {});
  const until = async (done: () => boolean, ms: number) => {
    const endMs = clock.now() + ms;
    while (!done()) {
      if (clock.now() >= endMs) return false;
      await wait(POLL_MS);
    }
    return true;
  };

  const session = new DeviceSession(transport, { clock });
  try {
    session.start();
    progress('waiting for the board');
    if (!(await until(() => session.header !== undefined && session.info !== undefined, ANSWER_MS))) {
      return { identity: { name: 'identity', ok: false, detail: `no header in ${ANSWER_MS / 1000} s (${session.framesReceived} frames): is the HIL firmware flashed, and is this its port?` }, runs: [] };
    }
    const board = session.header!;
    const firmwareId = session.info!.firmwareId ?? 0;
    const faults = [
      board.platform !== CORE_PLATFORM_STM32 && `platform ${board.platform}, not STM32`,
      session.firmware !== 'hil' && 'not the HIL firmware: flash it with pnpm board:flash --hil',
      session.contract !== 'match' && `contract ${hex(board.contractHash)}, not this host's: flash the last build`,
      options.firmwareId !== undefined && firmwareId !== options.firmwareId && `firmware ${hex(firmwareId)}, not the last HIL build's ${hex(options.firmwareId)}: flash it`,
    ].filter((fault) => fault !== false);
    const build = options.firmwareId === undefined ? 'no build to compare' : "the last HIL build's";
    const identity = { name: 'identity', ok: faults.length === 0, detail: faults.join('; ') || `STM32 HIL, contract ${hex(board.contractHash)}, firmware ${hex(firmwareId)} (${build})` };
    if (!identity.ok) return { identity, board, runs: [] };

    const runs: HilRun[] = [];
    for (const entry of scenarios) {
      if (session.linkState === 'closed') break;
      runs.push(await run(session, entry, options, until, progress));
    }
    return { identity, board, runs };
  } finally {
    session.disarm();
    session.close();
  }
}

async function run(
  session: DeviceSession,
  { scenario, schedule, bounded }: HilScenario,
  options: HilOptions,
  until: (done: () => boolean, ms: number) => Promise<boolean>,
  progress: (step: string) => void,
): Promise<HilRun> {
  const { clock, simId, realTime = false } = options;
  const { name } = scenario;
  const checks: SmokeCheck[] = [];
  const check = (checkName: string, ok: boolean, detail: string) => checks.push({ name: checkName, ok, detail });
  const context = { origin: scenario.origin, mission: scenario.mission, flight: scenario.flight, events: schedule };

  // Before arming, as it blocks the event loop and with it the heartbeat timer, which keeps an armed
  // board armed. ARM needs a fresh heartbeat too, and arm() sends one.
  progress(`${name}: on WASM`);
  const wasmCore = await options.wasmCore();
  const reference = createQuadSim(scenario, wasmCore, schedule);
  while (!reference.done) reference.step();
  const wasm = [...reference.samples];
  const wasmLog = quadRunToLog({ scenario, events: reference.events, samples: wasm, coreId: wasmCore.coreId, sourceId: wasmCore.sourceId, platform: wasmCore.platform as CorePlatform, simId, source: LOG_SOURCE_SIM });

  const core = new HilCore(session, clock);
  const roundTripsMs: number[] = [];
  const inputAgesUs: number[] = [];
  const hilTicks: HilTick[][] = [];
  const computes: { meanNs: number; maxNs: number }[] = [];
  let statusSeen = session.hilStatus;
  const stopWatching = session.subscribe(() => {
    const status = session.hilStatus;
    if (status === undefined || status === statusSeen) return;
    // A status's compute times cover the updates since the one before; with none they are 0.
    const updated = (status.updates ?? 0) > (statusSeen?.updates ?? 0);
    statusSeen = status;
    if (updated) computes.push({ meanNs: status.computeMeanNs ?? 0, maxNs: status.computeMaxNs ?? 0 });
  });
  // The counts before the run, for real-time's differences: the board's are since its boot.
  if (realTime) await until(() => session.hilStatus !== undefined, ANSWER_MS);
  const boardBefore = session.hilStatus;
  const hostBefore = { ...session.report };
  let sim: QuadSimHalves | undefined;
  let failure: string | undefined;
  let startedMs = 0;
  let endedMs = 0;
  const failedAt = (tick: number, error: unknown) => `failed at tick ${tick} (${(tick * scenario.controlDtS).toFixed(3)} s): ${error instanceof Error ? error.message : String(error)}`;
  try {
    progress(`${name}: arming`);
    const errorsBefore = session.errors.length;
    session.arm(realTime ? ARM_MODE_HIL_REAL_TIME : ARM_MODE_HIL_LOCKSTEP);
    if (!(await until(() => session.armed, ANSWER_MS))) {
      const refusal = session.errors.slice(errorsBefore).find(({ command }) => command?.type === MESSAGE_TYPE_ARM);
      failure = refusal ? `ARM refused: ${ARM_REFUSALS[refusal.code ?? 0] ?? `error ${refusal.code}`}` : `still disarmed ${ANSWER_MS / 1000} s after ARM`;
    } else {
      progress(`${name}: on the board${realTime ? ' in real-time' : ''}`);
      const live = createQuadSim(scenario, core, schedule);
      sim = live;
      startedMs = clock.now();
      failure = realTime ? await paced(live) : await lockstep(live);
      endedMs = clock.now();
    }
  } finally {
    core.close();
    session.disarm();
  }
  const disarmed = await until(() => !session.armed, ANSWER_MS);
  stopWatching();
  const boardAfter = session.hilStatus;

  const hilSamples = sim ? [...sim.samples] : [];
  const timing: HilTiming | undefined = roundTripsMs.length
    ? {
        ticks: hilSamples.length,
        ...(endedMs > startedMs && { ticksPerS: (hilSamples.length * 1000) / (endedMs - startedMs) }),
        roundTripMs: spread(roundTripsMs),
        ...(computes.length && { computeUs: { mean: mean(computes.map(({ meanNs }) => meanNs)) / 1000, max: Math.max(...computes.map(({ maxNs }) => maxNs)) / 1000 } }),
      }
    : undefined;
  const board = session.header!;
  const log = sim && quadRunToLog({ scenario, events: sim.events, samples: hilSamples, coreId: board.coreId, sourceId: board.sourceId, platform: board.platform, simId, source: LOG_SOURCE_HIL, ...(realTime && { hilTicks }) });

  check('run', failure === undefined, failure ?? `${hilSamples.length} ticks`);
  const result: HilRun = { name, checks, wasm, hil: hilSamples, ...(log && { log }), ...(timing && { timing }) };
  if (failure === undefined && log) {
    const wasmVerdict = evaluateQuadRun(wasm, scenario.criteria, context);
    if (realTime) {
      const hilVerdict = evaluateQuadRun(hilSamples, scenario.criteria, { ...context, realTime });
      check('verdict', hilVerdict.passed, `${verdictText(hilVerdict)}, on WASM ${verdictText(wasmVerdict)}`);
      if (boardBefore && boardAfter) result.realTime = criteria(boardBefore, boardAfter);
    } else {
      const hilVerdict = evaluateQuadRun(hilSamples, scenario.criteria, context);
      const same = failedCriteria(hilVerdict) === failedCriteria(wasmVerdict);
      check('verdict', same, same ? `${verdictText(hilVerdict)}, as on WASM` : `${verdictText(hilVerdict)}, on WASM ${verdictText(wasmVerdict)}`);
    }

    if (bounded && !realTime) {
      let positionM = 0;
      let attitudeRad = 0;
      wasm.forEach((reference, tick) => {
        const sample = hilSamples[tick]!;
        const { x, y, z } = sample.positionM;
        positionM = Math.max(positionM, Math.hypot(x - reference.positionM.x, y - reference.positionM.y, z - reference.positionM.z));
        attitudeRad = Math.max(attitudeRad, attitudeAngle(reference.attitude, sample.attitude));
      });
      check(
        'trajectory',
        positionM <= POSITION_BOUND_M && attitudeRad <= ATTITUDE_BOUND_RAD,
        `position within ${(positionM * 1000).toFixed(2)} mm, attitude within ${((attitudeRad * 180) / Math.PI).toFixed(4)}° of WASM (${POSITION_BOUND_M * 100} cm, 0.1°)`,
      );
    }

    progress(`${name}: comparing`);
    const model = modelOf(log);
    result.comparison = compareRuns(modelOf(wasmLog).columns, model.columns);
    // Open-loop replay refuses a real-time log: its updates are not one per SENSOR_FRAME.
    if (!realTime) {
      const replay = replayOpenLoop(model, await options.wasmCore()).run();
      result.replay = replay;
      const { verdict, expectation } = replay;
      if (verdict.kind === 'divergence' && replay.log) {
        const outputs = [...model.columns.columns.keys()].filter((path) => path.startsWith('output.'));
        result.replayComparison = compareRuns(model.columns, replay.log.columns, outputs);
      }
      const divergence = verdict.kind === 'divergence' && verdict.divergence;
      check(
        'replay',
        verdict.kind === 'match' || (verdict.kind === 'divergence' && expectation !== 'same core'),
        verdict.kind === 'refused'
          ? `refused: ${verdict.reason}`
          : `through WASM (${expectation}): ${verdict.kind} over ${verdict.ticks} ticks` +
              (divergence ? `, first at tick ${divergence.tick} in ${divergence.path}: ${divergence.recorded} recorded, ${divergence.replayed} replayed` : ''),
      );
    }
  }
  check('disarm', disarmed, disarmed ? 'disarmed after the run' : `still armed ${ANSWER_MS / 1000} s after DISARM: power the board off`);
  return result;

  async function lockstep(live: QuadSimHalves): Promise<string | undefined> {
    while (!live.done) {
      const { sensors, target, dtS } = live.sense();
      const sentMs = clock.now();
      let output: FlightOutput;
      try {
        output = await core.update(sensors, target, dtS);
      } catch (error) {
        return failedAt(live.tick, error);
      }
      roundTripsMs.push(clock.now() - sentMs);
      live.advance(output);
    }
    return undefined;
  }

  // Physics on the host's clock: each wake catches it up tick by tick, sending each tick's frame and
  // advancing with the newest HIL_TICK come by then (docs/milestones/m7.md, Real-time).
  async function paced(live: QuadSimHalves): Promise<string | undefined> {
    const tickMs = scenario.controlDtS * 1000;
    // The board names the session's wire tick, which goes on counting from the runs before; the log
    // names the run's.
    let firstWireTick: number | undefined;
    for (;;) {
      const due = Math.floor((clock.now() - startedMs) / tickMs);
      while (!live.done && live.tick <= due) {
        const { sensors, target, dtS } = live.sense();
        try {
          const wireTick = core.stream(sensors, target, dtS);
          firstWireTick ??= wireTick;
        } catch (error) {
          return failedAt(live.tick, error);
        }
        const arrived = core.arrivals();
        hilTicks.push(arrived.map(({ tick }) => ({ ...tick, inputTick: tick.inputTick - firstWireTick! })));
        for (const { tick, roundTripMs } of arrived) {
          inputAgesUs.push(tick.inputAgeUs);
          if (roundTripMs !== undefined) roundTripsMs.push(roundTripMs);
        }
        live.advance(realTimeOutput(core.newest));
      }
      if (live.done) return undefined;
      await options.wait(PACE_MS);
    }
  }

  function criteria(before: Partial<HilStatus>, after: Partial<HilStatus>): HilRealTime {
    const delta = (key: keyof HilStatus) => (after[key] ?? 0) - (before[key] ?? 0);
    const updates = delta('updates');
    const figures: HilRealTime = {
      updates,
      staleTicks: delta('staleTicks'),
      skippedInputs: delta('skippedInputs'),
      overruns: delta('overruns'),
      badCrc: delta('badCrc') + session.report.badCrc - hostBefore.badCrc,
      sequenceGaps: delta('sequenceGaps') + session.report.lostFrames - hostBefore.lostFrames,
      inputAgeUs: spread(inputAgesUs),
      hilTicks,
    };
    const computeMaxUs = timing?.computeUs?.max ?? NaN;
    check('board', figures.overruns === 0 && computeMaxUs <= COMPUTE_MAX_US, `${figures.overruns} loop overruns, flight_update ${computeMaxUs.toFixed(0)} µs at its longest (none, ${COMPUTE_MAX_US} µs)`);
    check('link', figures.badCrc === 0 && figures.sequenceGaps === 0, `${figures.badCrc} CRC errors, ${figures.sequenceGaps} sequence gaps both ways (none)`);
    const share = (count: number) => count / updates;
    check('stale ticks', share(figures.staleTicks) < STALE_SHARE, `${figures.staleTicks} of ${updates}, ${percent(share(figures.staleTicks))} (under ${percent(STALE_SHARE)})`);
    check('skipped', share(figures.skippedInputs) < SKIPPED_SHARE, `${figures.skippedInputs} inputs, ${percent(share(figures.skippedInputs))} of ticks (under ${percent(SKIPPED_SHARE)})`);
    const ageP99Us = figures.inputAgeUs.p99;
    check('input age', ageP99Us < INPUT_AGE_P99_US, `${(ageP99Us / 1000).toFixed(2)} ms p99 (under ${INPUT_AGE_P99_US / 1000} ms)`);
    const roundTripP99Ms = timing?.roundTripMs.p99 ?? NaN;
    check('round trip', roundTripP99Ms < ROUND_TRIP_P99_MS, `${roundTripP99Ms.toFixed(2)} ms p99 (under ${ROUND_TRIP_P99_MS} ms)`);
    return figures;
  }
}
