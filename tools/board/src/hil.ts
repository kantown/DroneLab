import type { FlightCore } from '@dronelab/flight-wasm';
import { ARM_MODE_HIL_LOCKSTEP, CORE_PLATFORM_STM32, ERROR_CONTRACT, ERROR_NO_HEARTBEAT, ERROR_OUT_OF_RANGE, LOG_SOURCE_HIL, LOG_SOURCE_SIM, MESSAGE_TYPE_ARM, type CorePlatform, type FlightOutput, type LogStart } from '@dronelab/protocol';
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
  quadHover,
  quadLongGpsOutage,
  quadLongGpsOutageSchedule,
  quadPositionHold,
  quadRollRecovery,
  quadRunToLog,
  quadSquareMission,
  quadUncalibratedCompass,
  type QuadEventAt,
  type QuadSample,
  type QuadScenario,
  type QuadSimHalves,
  type QuadVerdict,
} from '@dronelab/scenarios';
import { DeviceSession, HilCore, attitudeAngle, compareRuns, readLog, replayOpenLoop, type DeviceClock, type LogModel, type ReplayResult, type RunComparison, type Transport } from '@dronelab/telemetry';

import type { SmokeCheck } from './smoke';

const ANSWER_MS = 3000;
const POLL_MS = 20;
// docs/milestones/m7.md, Held against WASM.
const POSITION_BOUND_M = 0.01;
const ATTITUDE_BOUND_RAD = (0.1 * Math.PI) / 180;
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
];

// The bench suite: 175 s of flight. The longer ones run by name.
export const HIL_SUITE: readonly string[] = ['hover', 'roll recovery', 'altitude step', 'position hold', 'square mission', 'GPS outage'];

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
  progress?(step: string): void;
}

export interface HilTiming {
  ticks: number;
  // Undefined when no time passed on the clock.
  ticksPerS?: number;
  // On the host's clock, from sending a tick to its output.
  roundTripMs: { median: number; p99: number };
  // flight_update on the board, from its statuses during the run.
  computeUs?: { mean: number; max: number };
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

// Each scenario in lockstep on a HIL board over `transport`, held against the same scenario on WASM
// (docs/milestones/m7.md, Tools). Closes the transport at the end. The board is armed only for each
// run and disarmed after it, however it ends.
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
  const { clock, simId } = options;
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
  let sim: QuadSimHalves | undefined;
  let failure: string | undefined;
  let startedMs = 0;
  let endedMs = 0;
  try {
    progress(`${name}: arming`);
    const errorsBefore = session.errors.length;
    session.arm(ARM_MODE_HIL_LOCKSTEP);
    if (!(await until(() => session.armed, ANSWER_MS))) {
      const refusal = session.errors.slice(errorsBefore).find(({ command }) => command?.type === MESSAGE_TYPE_ARM);
      failure = refusal ? `ARM refused: ${ARM_REFUSALS[refusal.code ?? 0] ?? `error ${refusal.code}`}` : `still disarmed ${ANSWER_MS / 1000} s after ARM`;
    } else {
      progress(`${name}: on the board`);
      const live = createQuadSim(scenario, core, schedule);
      sim = live;
      startedMs = clock.now();
      while (!live.done) {
        const { sensors, target, dtS } = live.sense();
        const sentMs = clock.now();
        let output: FlightOutput;
        try {
          output = await core.update(sensors, target, dtS);
        } catch (error) {
          failure = `failed at tick ${live.tick} (${(live.tick * scenario.controlDtS).toFixed(3)} s): ${error instanceof Error ? error.message : String(error)}`;
          break;
        }
        roundTripsMs.push(clock.now() - sentMs);
        live.advance(output);
      }
      endedMs = clock.now();
    }
  } finally {
    stopWatching();
    core.close();
    session.disarm();
  }
  const disarmed = await until(() => !session.armed, ANSWER_MS);

  const hilSamples = sim ? [...sim.samples] : [];
  const timing: HilTiming | undefined = roundTripsMs.length
    ? {
        ticks: roundTripsMs.length,
        ...(endedMs > startedMs && { ticksPerS: (roundTripsMs.length * 1000) / (endedMs - startedMs) }),
        roundTripMs: { median: percentile(sorted(roundTripsMs), 0.5), p99: percentile(sorted(roundTripsMs), 0.99) },
        ...(computes.length && { computeUs: { mean: mean(computes.map(({ meanNs }) => meanNs)) / 1000, max: Math.max(...computes.map(({ maxNs }) => maxNs)) / 1000 } }),
      }
    : undefined;
  const board = session.header!;
  const log = sim && quadRunToLog({ scenario, events: sim.events, samples: hilSamples, coreId: board.coreId, sourceId: board.sourceId, platform: board.platform, simId, source: LOG_SOURCE_HIL });

  check('run', failure === undefined, failure ?? `${hilSamples.length} ticks`);
  const result: HilRun = { name, checks, wasm, hil: hilSamples, ...(log && { log }), ...(timing && { timing }) };
  if (failure === undefined && log) {
    const hilVerdict = evaluateQuadRun(hilSamples, scenario.criteria, context);
    const wasmVerdict = evaluateQuadRun(wasm, scenario.criteria, context);
    const same = failedCriteria(hilVerdict) === failedCriteria(wasmVerdict);
    check('verdict', same, same ? `${verdictText(hilVerdict)}, as on WASM` : `${verdictText(hilVerdict)}, on WASM ${verdictText(wasmVerdict)}`);

    if (bounded) {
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
  check('disarm', disarmed, disarmed ? 'disarmed after the run' : `still armed ${ANSWER_MS / 1000} s after DISARM: power the board off`);
  return result;
}
