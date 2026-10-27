import {
  ARM_MODE_BENCH,
  BENCH_STATE_BENCH,
  BENCH_STATE_DISARMED,
  BOARD_NUCLEO_F411RE,
  CONTRACT_MESSAGE_TABLE,
  CORE_PLATFORM_STM32,
  DEVICE_CAPABILITY_BUTTON,
  DEVICE_CAPABILITY_I2C_SCAN,
  DEVICE_CAPABILITY_IMU,
  DEVICE_CAPABILITY_LED,
  DEVICE_CAPABILITY_SERVO,
  DIAG_FLAG_CONTRACT_MATCH,
  DIAG_FLAG_HEARTBEAT_FRESH,
  DIAG_FLAG_IMU_ANSWERING,
  DIAG_FLAG_LED_ON,
  DISARM_REASON_BOOT,
  DISARM_REASON_HEARTBEAT_LOST,
  DISARM_REASON_HOST,
  DISARM_REASON_WATCHDOG_RESET,
  ERROR_CONTRACT,
  ERROR_NOT_ARMED,
  ERROR_NO_HEARTBEAT,
  ERROR_OUT_OF_RANGE,
  ERROR_UNKNOWN_TYPE,
  ERROR_WRONG_LENGTH,
  FrameParser,
  IMU_SAMPLE_FLAG_READ_FAILED,
  LED_MODE_BLINK,
  LED_MODE_ON,
  LOG_FORMAT_VERSION,
  LOG_SOURCE_BENCH,
  MESSAGE_TYPE_ARM,
  MESSAGE_TYPE_DEVICE_INFO,
  MESSAGE_TYPE_DIAG_STATUS,
  MESSAGE_TYPE_DISARM,
  MESSAGE_TYPE_ERROR,
  MESSAGE_TYPE_HEADER_REQUEST,
  MESSAGE_TYPE_HEARTBEAT,
  MESSAGE_TYPE_I2C_SCAN,
  MESSAGE_TYPE_I2C_SCAN_RESULT,
  MESSAGE_TYPE_IMU_SAMPLE,
  MESSAGE_TYPE_IMU_STREAM,
  MESSAGE_TYPE_LED_SET,
  MESSAGE_TYPE_SERVO_SET,
  RESET_CAUSE_POWER,
  RESET_CAUSE_WATCHDOG,
  checkMessage,
  decodeMessage,
  encodeFrame,
  encodeMessage,
  fnv1a32,
  type DeviceInfo,
  type DiagStatus,
  type DisarmReason,
  type ErrorCode,
  type Frame,
  type ImuSample,
  type LedMode,
  type LogStart,
  type Message,
  type ResetCause,
} from '@dronelab/protocol';
import { createRng, type Rng } from '@dronelab/sim-sensors';

import { DESCRIPTION_BYTES, headerMessages } from '../log/writer';
import type { Transport } from '../transport';
import type { DeviceClock } from './clock';

const STEP_MS = 2;
const STEPS_PER_S = 1000 / STEP_MS;
const STATUS_STEPS = 50;
const HEADER_STEPS = 5000;
const HEARTBEAT_FRESH_MS = 500;
const IMU_RATES_HZ = [0, 50, 100, 250, 500];
const SERVO_MIN_US = 1000;
const SERVO_MAX_US = 2000;
const MPU6050 = 0x68;
const G = 9.80665;
const U32 = 2 ** 32;

export interface FakeBoardOptions {
  clock: DeviceClock;
  // Gives the board its unique id and each boot its session id.
  seed?: number;
  // The contract the board runs, as its description; this reader's by default. Its messages must
  // lay out as this reader's do.
  description?: string;
  // The MPU6050 never answers.
  imuDead?: boolean;
  // Stays armed through DISARM and a lost heartbeat, as a broken firmware would.
  neverDisarms?: boolean;
}

// A bench board as the host sees it through the protocol (m6.md, Host side), on the caller's clock.
// It powers on when made. The firmware's own safety is tested in C; this only answers as it does.
export class FakeBoard {
  private readonly clock: DeviceClock;
  private readonly rng: Rng;
  private readonly description: Uint8Array;
  private readonly contractHash: number;
  private readonly uniqueId: [number, number, number];
  private readonly coreId: number;
  private readonly firmwareId: number;
  private readonly stops: (() => void)[] = [];
  private parser = new FrameParser();
  private silent = false;
  private bootCount = 0;

  private bootMs = 0;
  private start!: LogStart;
  private resetCause: ResetCause = RESET_CAUSE_POWER;
  private steps = 0;
  private sequence = 0;
  private armed = false;
  private disarmReason: DisarmReason = DISARM_REASON_BOOT;
  private servoPulseUs = 0;
  private ledMode: LedMode = LED_MODE_BLINK;
  private imuRateHz = 0;
  private heartbeatMs: number | undefined;
  private heartbeatMatch = false;
  private hostSequence: number | undefined;
  private framesReceived = 0;
  private sequenceGaps = 0;
  private badCrc = 0;
  private skippedBytes = 0;

  constructor(
    private readonly transport: Transport,
    private readonly options: FakeBoardOptions,
  ) {
    this.clock = options.clock;
    this.rng = createRng(options.seed ?? 1);
    this.description = options.description === undefined ? DESCRIPTION_BYTES : new TextEncoder().encode(options.description);
    this.contractHash = fnv1a32(this.description);
    this.uniqueId = [this.rng.uint32(), this.rng.uint32(), this.rng.uint32()];
    this.coreId = this.rng.uint32();
    this.firmwareId = this.rng.uint32();
    this.stops.push(
      transport.listen({ onBytes: (bytes) => this.parser.push(bytes), onEnd: () => this.close() }),
      this.clock.every(STEP_MS, () => this.step()),
    );
    this.restart(RESET_CAUSE_POWER);
  }

  // While silent it runs and hears on, but nothing it sends reaches the wire.
  silence(on: boolean): void {
    this.silent = on;
  }

  // Boots again, as after a reset of `cause`: a new session, disarmed.
  restart(cause: ResetCause): void {
    this.bootCount = cause === RESET_CAUSE_POWER ? 1 : this.bootCount + 1;
    this.bootMs = this.clock.now();
    this.resetCause = cause;
    this.steps = 0;
    this.sequence = 0;
    this.armed = false;
    this.disarmReason = cause === RESET_CAUSE_WATCHDOG ? DISARM_REASON_WATCHDOG_RESET : DISARM_REASON_BOOT;
    this.servoPulseUs = 0;
    this.ledMode = LED_MODE_BLINK;
    this.imuRateHz = 0;
    this.heartbeatMs = undefined;
    this.heartbeatMatch = false;
    this.hostSequence = undefined;
    this.framesReceived = 0;
    this.sequenceGaps = 0;
    this.badCrc = 0;
    this.skippedBytes = 0;
    this.parser = new FrameParser();
    const words = Uint32Array.of(...this.uniqueId, this.bootCount, this.rng.uint32());
    this.start = {
      formatVersion: LOG_FORMAT_VERSION,
      contractHash: this.contractHash,
      coreId: this.coreId,
      sourceId: this.coreId,
      sessionId: fnv1a32(new Uint8Array(words.buffer)),
      platform: CORE_PLATFORM_STM32,
      source: LOG_SOURCE_BENCH,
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
    for (const stop of this.stops.splice(0)) stop();
  }

  private get sinceBootMs(): number {
    return this.clock.now() - this.bootMs;
  }

  private get heartbeatFresh(): boolean {
    return this.heartbeatMs !== undefined && this.clock.now() - this.heartbeatMs <= HEARTBEAT_FRESH_MS;
  }

  // The host's frames are read in the step after they come, as the firmware's loop reads them.
  private step() {
    this.steps++;
    for (let result = this.parser.next(); result; result = this.parser.next()) {
      if (result.kind === 'frame') this.receive(result.frame);
      else if (result.kind === 'fault') {
        this.skippedBytes += result.skipped;
        if (result.fault === 'badCrc') this.badCrc++;
      }
    }
    if (this.armed && !this.heartbeatFresh) this.disarm(DISARM_REASON_HEARTBEAT_LOST);
    if (this.imuRateHz > 0 && this.steps % (STEPS_PER_S / this.imuRateHz) === 0) this.send({ type: MESSAGE_TYPE_IMU_SAMPLE, payload: this.imuSample() });
    if (this.steps % STATUS_STEPS === 0) this.send({ type: MESSAGE_TYPE_DIAG_STATUS, payload: this.status() });
    if (this.steps % HEADER_STEPS === 0) this.header();
  }

  private receive(frame: Frame) {
    this.framesReceived++;
    if (this.hostSequence !== undefined && frame.sequence !== (this.hostSequence + 1) % U32) this.sequenceGaps++;
    this.hostSequence = frame.sequence;
    const verdict = checkMessage(CONTRACT_MESSAGE_TABLE, frame.type, frame.payload.length);
    if (verdict === 'unknown' || verdict === 'reserved') return this.refuse(frame, ERROR_UNKNOWN_TYPE, frame.type);
    if (verdict === 'wrongLength') return this.refuse(frame, ERROR_WRONG_LENGTH, frame.payload.length);
    const message = decodeMessage(frame.type, frame.payload);
    switch (message.type) {
      case MESSAGE_TYPE_HEARTBEAT:
        this.heartbeatMs = this.clock.now();
        this.heartbeatMatch = message.payload.contractHash === this.contractHash;
        return;
      case MESSAGE_TYPE_HEADER_REQUEST:
        return this.header();
      case MESSAGE_TYPE_DISARM:
        return this.disarm(DISARM_REASON_HOST);
    }
    if (!this.heartbeatMatch) return this.refuse(frame, ERROR_CONTRACT, this.contractHash);
    switch (message.type) {
      case MESSAGE_TYPE_ARM:
        if (message.payload.mode !== ARM_MODE_BENCH) return this.refuse(frame, ERROR_OUT_OF_RANGE, message.payload.mode);
        if (!this.heartbeatFresh) return this.refuse(frame, ERROR_NO_HEARTBEAT, 0);
        this.armed = true;
        return;
      case MESSAGE_TYPE_SERVO_SET: {
        const { channel, pulseUs } = message.payload;
        if (!this.armed) return this.refuse(frame, ERROR_NOT_ARMED, 0);
        if (channel !== 0) return this.refuse(frame, ERROR_OUT_OF_RANGE, channel);
        if (pulseUs < SERVO_MIN_US || pulseUs > SERVO_MAX_US) return this.refuse(frame, ERROR_OUT_OF_RANGE, pulseUs);
        this.servoPulseUs = pulseUs;
        return;
      }
      case MESSAGE_TYPE_LED_SET:
        if (message.payload.mode > LED_MODE_BLINK) return this.refuse(frame, ERROR_OUT_OF_RANGE, message.payload.mode);
        this.ledMode = message.payload.mode;
        return;
      case MESSAGE_TYPE_IMU_STREAM:
        if (!IMU_RATES_HZ.includes(message.payload.rateHz)) return this.refuse(frame, ERROR_OUT_OF_RANGE, message.payload.rateHz);
        this.imuRateHz = message.payload.rateHz;
        return;
      case MESSAGE_TYPE_I2C_SCAN: {
        const answers = !this.options.imuDead;
        // Address 32k + n is bit n of answered_k.
        const answered3 = answers ? 2 ** (MPU6050 - 96) : 0;
        return this.send({ type: MESSAGE_TYPE_I2C_SCAN_RESULT, payload: { answered0: 0, answered1: 0, answered2: 0, answered3, whoAmI: answers ? MPU6050 : 0xffffffff } });
      }
      default:
        return this.refuse(frame, ERROR_UNKNOWN_TYPE, frame.type);
    }
  }

  private refuse(frame: Frame, code: ErrorCode, detail: number) {
    this.send({ type: MESSAGE_TYPE_ERROR, payload: { code, sequence: frame.sequence, detail } });
  }

  private disarm(reason: DisarmReason) {
    if (this.options.neverDisarms || !this.armed) return;
    this.armed = false;
    this.disarmReason = reason;
    this.servoPulseUs = 0;
  }

  // LOG_START, the description, then DEVICE_INFO, back to back.
  private header() {
    for (const message of headerMessages(this.start, this.description)) this.send(message);
    this.send({ type: MESSAGE_TYPE_DEVICE_INFO, payload: this.info() });
  }

  private send(message: Message) {
    const frame = encodeFrame(message.type, this.sequence, Math.round(this.sinceBootMs * 1000) % U32, encodeMessage(message));
    this.sequence = (this.sequence + 1) % U32;
    if (!this.silent) this.transport.send(frame);
  }

  private info(): DeviceInfo {
    const capabilities = DEVICE_CAPABILITY_LED | DEVICE_CAPABILITY_BUTTON | DEVICE_CAPABILITY_SERVO | DEVICE_CAPABILITY_IMU | DEVICE_CAPABILITY_I2C_SCAN;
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
      capabilities,
      loopRateHz: STEPS_PER_S,
      resetCause: this.resetCause,
      bootCount: this.bootCount,
      servoMinUs: SERVO_MIN_US,
      servoMaxUs: SERVO_MAX_US,
      baudRate: 921_600,
    };
  }

  private status(): DiagStatus {
    const uptimeMs = Math.round(this.sinceBootMs);
    const ledOn = this.ledMode === LED_MODE_ON || (this.ledMode === LED_MODE_BLINK && Math.floor(uptimeMs / 500) % 2 === 0);
    const flags =
      (this.heartbeatFresh ? DIAG_FLAG_HEARTBEAT_FRESH : 0) |
      (this.heartbeatMatch ? DIAG_FLAG_CONTRACT_MATCH : 0) |
      (this.options.imuDead ? 0 : DIAG_FLAG_IMU_ANSWERING) |
      (ledOn ? DIAG_FLAG_LED_ON : 0);
    return {
      state: this.armed ? BENCH_STATE_BENCH : BENCH_STATE_DISARMED,
      disarmReason: this.disarmReason,
      flags,
      uptimeMs,
      loopSteps: this.steps,
      periodMinNs: 1_999_000,
      periodMaxNs: 2_001_000,
      periodMeanNs: 2_000_000,
      busyMaxNs: 450_000,
      overruns: 0,
      framesReceived: this.framesReceived,
      badCrc: this.badCrc,
      skippedBytes: this.skippedBytes,
      uartOverruns: 0,
      sequenceGaps: this.sequenceGaps,
      framesDropped: 0,
      buttonPresses: 0,
      servoPulseUs: this.servoPulseUs,
      // The setup is retried once a second while the chip does not answer.
      i2cErrors: this.options.imuDead ? Math.floor(uptimeMs / 1000) + 1 : 0,
      imuRateHz: this.imuRateHz,
    };
  }

  // At rest, flat: gravity on the chip's z.
  private imuSample(): ImuSample {
    const zero = { x: 0, y: 0, z: 0 };
    if (this.options.imuDead) return { step: this.steps, gyroRadS: zero, accelMS2: zero, temperatureC: 0, flags: IMU_SAMPLE_FLAG_READ_FAILED };
    const noise = (sd: number) => sd * this.rng.normal();
    return {
      step: this.steps,
      gyroRadS: { x: 0.01 + noise(0.002), y: -0.005 + noise(0.002), z: 0.002 + noise(0.002) },
      accelMS2: { x: noise(0.03), y: noise(0.03), z: G + noise(0.03) },
      temperatureC: 27 + noise(0.05),
      flags: 0,
    };
  }
}
