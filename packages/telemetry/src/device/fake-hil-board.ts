import {
  ARM_MODE_HIL_LOCKSTEP,
  ARM_MODE_HIL_REAL_TIME,
  BOARD_NUCLEO_F411RE,
  CONTRACT_MESSAGE_TABLE,
  CORE_PLATFORM_STM32,
  DEVICE_CAPABILITY_BUTTON,
  DEVICE_CAPABILITY_HIL,
  DISARM_REASON_BOOT,
  DISARM_REASON_BUTTON,
  DISARM_REASON_HEARTBEAT_LOST,
  DISARM_REASON_HOST,
  DISARM_REASON_WATCHDOG_RESET,
  ERROR_CONTRACT,
  ERROR_NOT_ARMED,
  ERROR_NO_HEARTBEAT,
  ERROR_OUT_OF_RANGE,
  ERROR_SEQUENCE_GAP,
  ERROR_TICK_ORDER,
  ERROR_UNKNOWN_TYPE,
  ERROR_WRONG_LENGTH,
  FLIGHT_MODE_ANGLE,
  FrameParser,
  HIL_FLAG_CONTRACT_MATCH,
  HIL_FLAG_HEARTBEAT_FRESH,
  HIL_FLAG_SEQUENCE_GAP,
  HIL_STATE_DISARMED,
  HIL_STATE_LOCKSTEP,
  HIL_STATE_REAL_TIME,
  LOG_FORMAT_VERSION,
  LOG_SOURCE_HIL,
  MESSAGE_TYPE_ARM,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_DEVICE_INFO,
  MESSAGE_TYPE_DISARM,
  MESSAGE_TYPE_ERROR,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_HEADER_REQUEST,
  MESSAGE_TYPE_HEARTBEAT,
  MESSAGE_TYPE_HIL_STATUS,
  MESSAGE_TYPE_HIL_TICK,
  MESSAGE_TYPE_MISSION_LOAD,
  MESSAGE_TYPE_PARAMS,
  MESSAGE_TYPE_RESET,
  MESSAGE_TYPE_SENSOR_FRAME,
  RESET_CAUSE_POWER,
  RESET_CAUSE_WATCHDOG,
  STRUCT_SIZE,
  checkMessage,
  decodeMessage,
  encodeFrame,
  encodeMessage,
  fnv1a32,
  readFlightParams,
  type ArmMode,
  type ControlTarget,
  type DeviceInfo,
  type DisarmReason,
  type ErrorCode,
  type FlightOutput,
  type FlightParams,
  type Frame,
  type HilStatus,
  type LogStart,
  type Message,
  type ResetCause,
  type SensorFrame,
  type Waypoint,
} from '@dronelab/protocol';
import { createRng, type Rng } from '@dronelab/sim-sensors';

import { DESCRIPTION_BYTES, headerMessages } from '../log/writer';
import type { Transport } from '../transport';
import type { DeviceClock } from './clock';

const STEP_MS = 2;
const STEP_S = Math.fround(STEP_MS / 1000);
const STEPS_PER_S = 1000 / STEP_MS;
const STATUS_STEPS = 50;
const HEADER_STEPS = 5000;
const HEARTBEAT_FRESH_MS = 500;
const COMPUTE_NS = 150_000;
const U32 = 2 ** 32;

// The static FlightParams a board boots with, before any PARAMS.
const BOOT_PARAMS: FlightParams = readFlightParams(new DataView(new ArrayBuffer(STRUCT_SIZE.FlightParams)), 0);

const ZERO_TARGET: ControlTarget = {
  rollRad: 0,
  pitchRad: 0,
  yawRateRadS: 0,
  throttle: 0,
  mode: FLIGHT_MODE_ANGLE,
  climbRateMS: 0,
  latitudeBam: 0,
  longitudeBam: 0,
  altitudeM: 0,
  headingRad: 0,
};

// The flight-core the board runs: the page's and the tests' WASM build answers to it.
export interface HilBoardCore {
  setParams(params: FlightParams): void;
  reset(): void;
  loadMission(waypoints: readonly Waypoint[], current: number): boolean;
  update(sensors: SensorFrame, target: ControlTarget, dt: number): FlightOutput;
  readonly sourceId: number;
}

export interface FakeHilBoardOptions {
  clock: DeviceClock;
  core: HilBoardCore;
  // Gives the board its unique id and ids, and each boot its session id.
  seed?: number;
  answerDelayMs?: number;
  // How much faster the board's clock runs than the host's: 0.01 steps its loop 1 % more often.
  rateError?: number;
}

// Real-time: the newest SENSOR_FRAME, which the loop's steps update with.
interface Input {
  tick: number;
  sensors: SensorFrame;
  atMs: number;
  used: boolean;
}

type Direction = 'in' | 'out';

// The HIL firmware in lockstep and real-time as the host sees it through the protocol
// (docs/milestones/m7.md, Host side), on the caller's clock. It powers on when made. The firmware's
// own rules are tested in C; this answers as it does, around a synchronous core.
export class FakeHilBoard {
  // From a host frame's arrival to the board's answer to it; 0 answers inside the host's send.
  answerDelayMs: number;

  private readonly clock: DeviceClock;
  private readonly core: HilBoardCore;
  private readonly rng: Rng;
  private readonly uniqueId: [number, number, number];
  private readonly coreId: number;
  private readonly firmwareId: number;
  private readonly stops: (() => void)[] = [];
  // Answers still to go out; a restart drops them.
  private readonly answers = new Set<() => void>();
  private parser = new FrameParser();
  private silent = false;
  private refusingMissions = false;
  private dropping = new Set<Direction>();
  private bootCount = 0;

  private bootMs = 0;
  private start!: LogStart;
  private resetCause: ResetCause = RESET_CAUSE_POWER;
  private steps = 0;
  private sequence = 0;
  // 0 when disarmed.
  private mode: ArmMode | 0 = 0;
  private disarmReason: DisarmReason = DISARM_REASON_BOOT;
  private target: ControlTarget = ZERO_TARGET;
  // Undefined after boot and RESET, when any tick may come next.
  private lastTick: number | undefined;
  private updates = 0;
  // Real-time; the last tick received is undefined after boot and RESET too.
  private input: Input | undefined;
  private lastReceived: number | undefined;
  private staleTicks = 0;
  private skippedInputs = 0;
  // Over a status window, in µs.
  private ages: number[] = [];
  private heartbeatMs: number | undefined;
  private heartbeatMatch = false;
  private hostSequence: number | undefined;
  // The first host sequence missing since the gap flag was set; cleared by a RESET in sequence.
  private gapFrom: number | undefined;
  private framesReceived = 0;
  private sequenceGaps = 0;
  private badCrc = 0;
  private skippedBytes = 0;
  private buttonPresses = 0;

  constructor(
    private readonly transport: Transport,
    options: FakeHilBoardOptions,
  ) {
    this.clock = options.clock;
    this.core = options.core;
    this.answerDelayMs = options.answerDelayMs ?? 0;
    this.rng = createRng(options.seed ?? 1);
    this.uniqueId = [this.rng.uint32(), this.rng.uint32(), this.rng.uint32()];
    this.coreId = this.rng.uint32();
    this.firmwareId = this.rng.uint32();
    this.stops.push(
      transport.listen({ onBytes: (bytes) => this.bytes(bytes), onEnd: () => this.close() }),
      this.clock.every(STEP_MS / (1 + (options.rateError ?? 0)), () => this.step()),
    );
    this.restart(RESET_CAUSE_POWER);
  }

  // While silent it runs and hears on, but nothing it sends reaches the wire.
  silence(on: boolean): void {
    this.silent = on;
  }

  // Loses the next frame the host sends (in) or the board sends (out), as a corrupted one would be.
  dropNext(direction: Direction): void {
    this.dropping.add(direction);
  }

  // MISSION_LOAD is refused with ERROR_OUT_OF_RANGE, as the core refuses a mission that does not
  // check.
  refuseMissions(on: boolean): void {
    this.refusingMissions = on;
  }

  // B1: disarms from any state.
  pressButton(): void {
    this.buttonPresses++;
    this.disarm(DISARM_REASON_BUTTON);
  }

  // Boots again, as after a reset of `cause`: a new session, disarmed, the core as at power-on.
  restart(cause: ResetCause): void {
    for (const stop of this.answers) stop();
    this.answers.clear();
    this.bootCount = cause === RESET_CAUSE_POWER ? 1 : this.bootCount + 1;
    this.bootMs = this.clock.now();
    this.resetCause = cause;
    this.steps = 0;
    this.sequence = 0;
    this.mode = 0;
    this.disarmReason = cause === RESET_CAUSE_WATCHDOG ? DISARM_REASON_WATCHDOG_RESET : DISARM_REASON_BOOT;
    this.core.setParams(BOOT_PARAMS);
    this.core.loadMission([], 0);
    this.core.reset();
    this.target = ZERO_TARGET;
    this.lastTick = undefined;
    this.updates = 0;
    this.input = undefined;
    this.lastReceived = undefined;
    this.staleTicks = 0;
    this.skippedInputs = 0;
    this.ages = [];
    this.heartbeatMs = undefined;
    this.heartbeatMatch = false;
    this.hostSequence = undefined;
    this.gapFrom = undefined;
    this.framesReceived = 0;
    this.sequenceGaps = 0;
    this.badCrc = 0;
    this.skippedBytes = 0;
    this.parser = new FrameParser();
    const words = Uint32Array.of(...this.uniqueId, this.bootCount, this.rng.uint32());
    this.start = {
      formatVersion: LOG_FORMAT_VERSION,
      contractHash: fnv1a32(DESCRIPTION_BYTES),
      coreId: this.coreId,
      sourceId: this.core.sourceId,
      sessionId: fnv1a32(new Uint8Array(words.buffer)),
      platform: CORE_PLATFORM_STM32,
      source: LOG_SOURCE_HIL,
      scenarioHash: 0,
      controlDtS: Math.fround(STEP_MS / 1000),
      originLatitudeBam: 0,
      originLongitudeBam: 0,
      originAltitudeM: 0,
      flags: 0,
    };
    this.header();
  }

  close(): void {
    for (const stop of [...this.stops.splice(0), ...this.answers]) stop();
    this.answers.clear();
  }

  private get heartbeatFresh(): boolean {
    return this.heartbeatMs !== undefined && this.clock.now() - this.heartbeatMs <= HEARTBEAT_FRESH_MS;
  }

  // Each frame is answered as soon as it is parsed, not on the loop's tick.
  private bytes(bytes: Uint8Array) {
    this.parser.push(bytes);
    for (let result = this.parser.next(); result; result = this.parser.next()) {
      if (result.kind === 'frame') {
        if (this.dropping.delete('in')) continue;
        this.receive(result.frame);
      } else if (result.kind === 'fault') {
        this.skippedBytes += result.skipped;
        if (result.fault === 'badCrc') this.badCrc++;
      }
    }
  }

  private step() {
    this.steps++;
    if (this.mode !== 0 && !this.heartbeatFresh) this.disarm(DISARM_REASON_HEARTBEAT_LOST);
    if (this.mode === ARM_MODE_HIL_REAL_TIME) this.tick();
    if (this.steps % STATUS_STEPS === 0) this.send({ type: MESSAGE_TYPE_HIL_STATUS, payload: this.status() });
    // A copy would hold a lockstep tick for 110 ms, so while armed one comes only when asked for.
    if (this.steps % HEADER_STEPS === 0 && this.mode === 0) this.header();
  }

  // The board's dt is its own clock's period, which it reads as a whole step however fast it runs.
  private tick() {
    const input = this.input;
    if (!input) return;
    if (input.used) this.staleTicks++;
    input.used = true;
    const inputAgeUs = Math.round((this.clock.now() - input.atMs) * 1000);
    this.ages.push(inputAgeUs);
    const output = this.core.update(input.sensors, this.target, STEP_S);
    this.lastTick = input.tick;
    this.updates++;
    const { motorFrontLeft, motorFrontRight, motorRearRight, motorRearLeft, flags } = output;
    this.send({
      type: MESSAGE_TYPE_HIL_TICK,
      payload: { step: this.steps - 1, inputTick: input.tick, inputAgeUs, dtS: STEP_S, computeNs: COMPUTE_NS, motorFrontLeft, motorFrontRight, motorRearRight, motorRearLeft, flags },
    });
  }

  private receive(frame: Frame) {
    this.framesReceived++;
    const inSequence = this.hostSequence === undefined || frame.sequence === (this.hostSequence + 1) % U32;
    if (!inSequence) {
      this.sequenceGaps++;
      this.gapFrom ??= (this.hostSequence! + 1) % U32;
    }
    this.hostSequence = frame.sequence;
    const verdict = checkMessage(CONTRACT_MESSAGE_TABLE, frame.type, frame.payload.length);
    if (verdict === 'unknown' || verdict === 'reserved') return this.refuse(frame, ERROR_UNKNOWN_TYPE, frame.type);
    if (verdict === 'wrongLength') return this.refuse(frame, ERROR_WRONG_LENGTH, frame.payload.length);
    const message = decodeMessage(frame.type, frame.payload);
    switch (message.type) {
      case MESSAGE_TYPE_HEARTBEAT:
        this.heartbeatMs = this.clock.now();
        this.heartbeatMatch = message.payload.contractHash === this.start.contractHash;
        return;
      case MESSAGE_TYPE_HEADER_REQUEST:
        return this.header();
      case MESSAGE_TYPE_DISARM:
        return this.disarm(DISARM_REASON_HOST);
    }
    if (!this.heartbeatMatch) return this.refuse(frame, ERROR_CONTRACT, this.start.contractHash);
    switch (message.type) {
      case MESSAGE_TYPE_ARM: {
        const { mode } = message.payload;
        const taken = mode === ARM_MODE_HIL_LOCKSTEP || mode === ARM_MODE_HIL_REAL_TIME;
        if (!taken || (this.mode !== 0 && this.mode !== mode)) return this.refuse(frame, ERROR_OUT_OF_RANGE, mode);
        if (this.mode === 0) this.input = undefined;
        if (!this.heartbeatFresh) return this.refuse(frame, ERROR_NO_HEARTBEAT, 0);
        this.mode = mode;
        return;
      }
      case MESSAGE_TYPE_PARAMS:
        return this.core.setParams(message.payload);
      case MESSAGE_TYPE_RESET:
        // One after a gap would forgive the frame lost before it.
        if (inSequence) this.gapFrom = undefined;
        this.core.reset();
        this.target = ZERO_TARGET;
        this.lastTick = undefined;
        this.input = undefined;
        this.lastReceived = undefined;
        return;
      case MESSAGE_TYPE_MISSION_LOAD:
        if (this.refusingMissions || !this.core.loadMission(message.items, message.payload.current)) return this.refuse(frame, ERROR_OUT_OF_RANGE, message.items.length);
        return;
      case MESSAGE_TYPE_CONTROL_TARGET:
        this.target = message.payload;
        return;
      case MESSAGE_TYPE_SENSOR_FRAME: {
        const { tick, dtS, sensors } = message.payload;
        if (this.mode === 0) return this.refuse(frame, ERROR_NOT_ARMED, 0);
        if (this.gapFrom !== undefined) return this.refuse(frame, ERROR_SEQUENCE_GAP, this.gapFrom);
        if (this.mode === ARM_MODE_HIL_REAL_TIME) {
          if (this.lastReceived !== undefined && tick <= this.lastReceived) return this.refuse(frame, ERROR_TICK_ORDER, this.lastReceived);
          if (this.input && !this.input.used) this.skippedInputs++;
          this.input = { tick, sensors, atMs: this.clock.now(), used: false };
          this.lastReceived = tick;
          return;
        }
        if (this.lastTick !== undefined && tick !== (this.lastTick + 1) % U32) return this.refuse(frame, ERROR_TICK_ORDER, this.lastTick);
        const output = this.core.update(sensors, this.target, dtS);
        this.lastTick = tick;
        this.updates++;
        return this.answer({ type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload: { tick, output } });
      }
      default:
        return this.refuse(frame, ERROR_UNKNOWN_TYPE, frame.type);
    }
  }

  private refuse(frame: Frame, code: ErrorCode, detail: number) {
    this.answer({ type: MESSAGE_TYPE_ERROR, payload: { code, sequence: frame.sequence, detail } });
  }

  // Answers keep their order while the delay stays; a shorter one lets a later answer overtake.
  private answer(message: Message) {
    if (this.answerDelayMs <= 0) return this.send(message);
    const stop = this.clock.every(this.answerDelayMs, () => {
      stop();
      this.answers.delete(stop);
      this.send(message);
    });
    this.answers.add(stop);
  }

  private disarm(reason: DisarmReason) {
    if (this.mode === 0) return;
    this.mode = 0;
    this.disarmReason = reason;
  }

  // LOG_START, the description, then DEVICE_INFO, back to back.
  private header() {
    for (const message of headerMessages(this.start, DESCRIPTION_BYTES)) this.send(message);
    this.send({ type: MESSAGE_TYPE_DEVICE_INFO, payload: this.info() });
  }

  private send(message: Message) {
    const frame = encodeFrame(message.type, this.sequence, Math.round((this.clock.now() - this.bootMs) * 1000) % U32, encodeMessage(message));
    this.sequence = (this.sequence + 1) % U32;
    if (this.dropping.delete('out') || this.silent) return;
    this.transport.send(frame);
  }

  private info(): DeviceInfo {
    const [uniqueId0, uniqueId1, uniqueId2] = this.uniqueId;
    return {
      board: BOARD_NUCLEO_F411RE,
      mcuIdCode: 0x10006431,
      uniqueId0,
      uniqueId1,
      uniqueId2,
      flashSizeKb: 512,
      clockHz: 100_000_000,
      firmwareId: this.firmwareId,
      capabilities: DEVICE_CAPABILITY_BUTTON | DEVICE_CAPABILITY_HIL,
      loopRateHz: STEPS_PER_S,
      resetCause: this.resetCause,
      bootCount: this.bootCount,
      servoMinUs: 0,
      servoMaxUs: 0,
      baudRate: 921_600,
    };
  }

  private status(): HilStatus {
    const flags =
      (this.heartbeatFresh ? HIL_FLAG_HEARTBEAT_FRESH : 0) | (this.heartbeatMatch ? HIL_FLAG_CONTRACT_MATCH : 0) | (this.gapFrom !== undefined ? HIL_FLAG_SEQUENCE_GAP : 0);
    const compute = this.updates > 0 ? COMPUTE_NS : 0;
    const ages = this.ages.splice(0);
    return {
      state: this.mode === ARM_MODE_HIL_LOCKSTEP ? HIL_STATE_LOCKSTEP : this.mode === ARM_MODE_HIL_REAL_TIME ? HIL_STATE_REAL_TIME : HIL_STATE_DISARMED,
      disarmReason: this.disarmReason,
      flags,
      uptimeMs: Math.round(this.clock.now() - this.bootMs),
      updates: this.updates,
      lastTick: this.lastTick ?? 0,
      computeMinNs: compute,
      computeMeanNs: compute,
      computeMaxNs: compute,
      loopSteps: this.steps,
      periodMinNs: 1_999_000,
      periodMaxNs: 2_001_000,
      periodMeanNs: 2_000_000,
      busyMaxNs: 200_000,
      overruns: 0,
      staleTicks: this.staleTicks,
      skippedInputs: this.skippedInputs,
      inputAgeMeanUs: ages.length ? Math.floor(ages.reduce((sum, age) => sum + age, 0) / ages.length) : 0,
      inputAgeMaxUs: ages.length ? Math.max(...ages) : 0,
      framesReceived: this.framesReceived,
      badCrc: this.badCrc,
      skippedBytes: this.skippedBytes,
      uartOverruns: 0,
      sequenceGaps: this.sequenceGaps,
      framesDropped: 0,
      buttonPresses: this.buttonPresses,
    };
  }
}
