import {
  ARM_MODE_BENCH,
  BENCH_STATE_BENCH,
  CONTRACT_HASH,
  DEVICE_CAPABILITY_HIL,
  HIL_STATE_DISARMED,
  MESSAGE_TYPE_ARM,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_DEVICE_INFO,
  MESSAGE_TYPE_DIAG_STATUS,
  MESSAGE_TYPE_DISARM,
  MESSAGE_TYPE_ERROR,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_HEADER_REQUEST,
  MESSAGE_TYPE_HEARTBEAT,
  MESSAGE_TYPE_HIL_STATUS,
  MESSAGE_TYPE_HIL_TICK,
  MESSAGE_TYPE_I2C_SCAN,
  MESSAGE_TYPE_I2C_SCAN_RESULT,
  MESSAGE_TYPE_IMU_SAMPLE,
  MESSAGE_TYPE_IMU_STREAM,
  MESSAGE_TYPE_LED_SET,
  MESSAGE_TYPE_MISSION_LOAD,
  MESSAGE_TYPE_PARAMS,
  MESSAGE_TYPE_RESET,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SERVO_SET,
  encodeFrame,
  encodeMessage,
  type ArmMode,
  type DeviceInfo,
  type DiagStatus,
  type ErrorReport,
  type HilStatus,
  type HilTick,
  type I2cScanResult,
  type ImuSample,
  type LedMode,
  type LogStart,
  type Message,
  type ResetCause,
  type TickOutput,
} from '@dronelab/protocol';

import { Link, type LinkFrame } from '../link';
import type { Fields, LogMessage } from '../log/contract';
import { hex, type LogReport } from '../log/stream';
import type { Transport } from '../transport';
import { systemClock, type DeviceClock } from './clock';
import { SessionBytes, type SavedSession } from './saved';

export const HEARTBEAT_PERIOD_MS = 200;
// No frame for this long reads as a lost link.
export const LINK_LOST_MS = 1000;
export const SAVE_CAP_BYTES = 64 * 2 ** 20;
// Between two requests for a header copy, which holds the line for some 140 ms.
export const HEADER_RETRY_MS = 1000;

const U32 = 2 ** 32;
// How many of the last frames sent an ERROR can still be matched to.
const SENT_KEPT = 256;
const ERRORS_KEPT = 100;

export type LinkState = 'waiting' | 'live' | 'lost' | 'closed';

// The board's contract against this reader's, once a header has told it.
export type ContractState = 'unknown' | 'match' | 'mismatch';

export interface TimedImuSample {
  // The board's clock, unwrapped.
  timeUs: number;
  sample: Fields<ImuSample>;
}

export interface DeviceError extends Fields<ErrorReport> {
  // The frame sent with the refused sequence, while the session still has it.
  command?: Message;
  atMs: number;
}

export interface DeviceRestart {
  sessionId: number;
  atMs: number;
  // From the new session's DEVICE_INFO, once it comes.
  resetCause?: ResetCause;
}

// Told apart by the capabilities in its DEVICE_INFO.
export type DeviceFirmware = 'diagnostics' | 'hil';

// A flight-core call to a HIL board (docs/milestones/m7.md, Lockstep on the wire).
export type CoreCallMessage = Extract<
  Message,
  { type: typeof MESSAGE_TYPE_PARAMS | typeof MESSAGE_TYPE_RESET | typeof MESSAGE_TYPE_MISSION_LOAD | typeof MESSAGE_TYPE_CONTROL_TARGET | typeof MESSAGE_TYPE_SENSOR_FRAME }
>;

// What a HIL core waits on, as it comes.
export interface DeviceListener {
  onOutput?(output: Fields<TickOutput>): void;
  onHilTick?(tick: Fields<HilTick>, frame: LinkFrame): void;
  onError?(error: DeviceError): void;
  onRestart?(restart: DeviceRestart): void;
}

export interface DeviceSessionOptions {
  clock?: DeviceClock;
  // IMU samples kept; 5 s at 500 Hz by default.
  imuCapacity?: number;
  // Per saved session.
  saveCapBytes?: number;
}

class Ring<T> {
  private readonly items: T[] = [];
  private next = 0;

  constructor(private readonly capacity: number) {
    if (!(Number.isInteger(capacity) && capacity > 0)) throw new Error(`a ring holds a positive whole number of items, got ${capacity}`);
  }

  push(item: T) {
    this.items[this.next] = item;
    this.next = (this.next + 1) % this.capacity;
  }

  // Oldest first.
  toArray(): T[] {
    return this.items.length < this.capacity ? this.items.slice() : [...this.items.slice(this.next), ...this.items.slice(0, this.next)];
  }

  clear() {
    this.items.length = 0;
    this.next = 0;
  }
}

// The host's side of the link to a bench board: what the board reports, the commands it takes, and
// the bytes of each of its sessions to save. It knows nothing of what carries the bytes (MUST 7).
export class DeviceSession {
  info: Fields<DeviceInfo> | undefined;
  status: Fields<DiagStatus> | undefined;
  hilStatus: Fields<HilStatus> | undefined;
  scanResult: Fields<I2cScanResult> | undefined;
  readonly errors: DeviceError[] = [];
  readonly restarts: DeviceRestart[] = [];
  framesSent = 0;
  framesReceived = 0;

  private readonly clock: DeviceClock;
  private readonly link: Link;
  private readonly saved: SessionBytes;
  private readonly imuRing: Ring<TimedImuSample>;
  private readonly sent = new Map<number, Message>();
  private readonly subscribers = new Set<() => void>();
  private readonly listeners = new Set<DeviceListener>();
  private readonly stops: (() => void)[] = [];
  private readonly startMs: number;
  private sequence = 0;
  private nextWireTick = 0;
  // The link's repeats when the board last told its session or was asked to, and when it was last asked.
  private repeatsSeen = 0;
  private headerAskedMs = Number.NEGATIVE_INFINITY;
  private lastFrameMs: number | undefined;
  private started = false;
  private closed = false;
  private shown: LinkState = 'waiting';
  private causeDue: DeviceRestart | undefined;

  constructor(
    private readonly transport: Transport,
    options: DeviceSessionOptions = {},
  ) {
    this.clock = options.clock ?? systemClock;
    this.startMs = this.clock.now();
    this.saved = new SessionBytes(options.saveCapBytes ?? SAVE_CAP_BYTES);
    this.imuRing = new Ring(options.imuCapacity ?? 2500);
    this.link = new Link(transport);
    this.stops.push(
      this.link.listen({
        onMessage: (message, frame) => this.message(message, frame),
        onRestart: (header) => this.restart(header),
        onEnd: () => this.end(),
      }),
      () => this.link.close(),
      // After the link's, so a subscriber hears of the bytes once the link has read them.
      transport.listen({ onBytes: (bytes) => this.bytes(bytes) }),
    );
  }

  // Asks for a header copy, so the board is known within one round trip, and keeps it hearing this
  // host: it disarms when the heartbeat stops.
  start(): void {
    if (this.started || this.closed) return;
    this.started = true;
    this.askHeader();
    this.heartbeat();
    this.stops.push(
      this.clock.every(HEARTBEAT_PERIOD_MS, () => {
        this.heartbeat();
        if (this.linkState !== this.shown) this.notify();
      }),
    );
  }

  close(): void {
    if (this.closed) return;
    this.end();
    this.transport.close();
  }

  // Called after any change; a lost link is noticed within one heartbeat period.
  subscribe(run: () => void): () => void {
    this.subscribers.add(run);
    return () => {
      this.subscribers.delete(run);
    };
  }

  listen(listener: DeviceListener): () => void {
    this.listeners.add(listener);
    return () => {
      this.listeners.delete(listener);
    };
  }

  get linkState(): LinkState {
    if (this.closed) return 'closed';
    if (this.lastFrameMs === undefined) return 'waiting';
    return this.clock.now() - this.lastFrameMs >= LINK_LOST_MS ? 'lost' : 'live';
  }

  // On the session's clock; undefined until the board's first frame.
  get lastFrameAtMs(): number | undefined {
    return this.lastFrameMs;
  }

  get header(): LogStart | undefined {
    return this.link.header;
  }

  get contract(): ContractState {
    const header = this.link.header;
    if (header === undefined) return 'unknown';
    return header.contractHash === CONTRACT_HASH ? 'match' : 'mismatch';
  }

  // Why every command but disarm is refused, or undefined while they are sent.
  get readOnly(): string | undefined {
    const header = this.link.header;
    if (header === undefined) return 'the board has not sent its header yet';
    if (header.contractHash !== CONTRACT_HASH) return `the board's contract ${hex(header.contractHash)} is not this page's ${hex(CONTRACT_HASH)}`;
    return undefined;
  }

  get firmware(): DeviceFirmware | undefined {
    const capabilities = this.info?.capabilities;
    if (capabilities === undefined) return undefined;
    return capabilities & DEVICE_CAPABILITY_HIL ? 'hil' : 'diagnostics';
  }

  get armed(): boolean {
    const hil = this.hilStatus?.state;
    return this.status?.state === BENCH_STATE_BENCH || (hil !== undefined && hil !== HIL_STATE_DISARMED);
  }

  // The link's counts since it started.
  get report(): LogReport {
    return this.link.report;
  }

  // Oldest first.
  imu(): TimedImuSample[] {
    return this.imuRing.toArray();
  }

  // The previous session, if the board restarted, then the current one.
  sessions(): SavedSession[] {
    return this.saved.sessions();
  }

  // The board refuses ARM without a heartbeat in the last 500 ms, and behind a busy event loop the
  // timer's comes late.
  arm(mode: ArmMode = ARM_MODE_BENCH): boolean {
    if (this.readOnly === undefined) this.heartbeat();
    return this.command({ type: MESSAGE_TYPE_ARM, payload: { mode } });
  }

  // Any board takes it, whatever its contract, so it is never refused here.
  disarm(): boolean {
    return this.send({ type: MESSAGE_TYPE_DISARM });
  }

  servo(pulseUs: number): boolean {
    return this.command({ type: MESSAGE_TYPE_SERVO_SET, payload: { channel: 0, pulseUs } });
  }

  led(mode: LedMode): boolean {
    return this.command({ type: MESSAGE_TYPE_LED_SET, payload: { mode } });
  }

  imuRate(rateHz: number): boolean {
    return this.command({ type: MESSAGE_TYPE_IMU_STREAM, payload: { rateHz } });
  }

  scan(): boolean {
    return this.command({ type: MESSAGE_TYPE_I2C_SCAN });
  }

  // The frame's sequence, which an ERROR names, or undefined when it is not sent.
  call(message: CoreCallMessage): number | undefined {
    if (this.readOnly !== undefined) return undefined;
    const sequence = this.post(message);
    if (sequence !== undefined && message.type === MESSAGE_TYPE_SENSOR_FRAME) this.nextWireTick = Math.max(this.nextWireTick, message.payload.tick + 1);
    return sequence;
  }

  // For the next SENSOR_FRAME, whoever sends it. A tick never goes back on a session: its stream,
  // read as a log, drops an output whose tick is lower than the last, and after a RESET the board
  // takes any tick.
  get nextTick(): number {
    return this.nextWireTick;
  }

  // What the session sent with this sequence, while it still has it.
  sentMessage(sequence: number): Message | undefined {
    return this.sent.get(sequence);
  }

  private command(message: Message): boolean {
    return this.readOnly === undefined && this.send(message);
  }

  private heartbeat() {
    this.send({ type: MESSAGE_TYPE_HEARTBEAT, payload: { contractHash: CONTRACT_HASH } });
  }

  private send(message: Message): boolean {
    return this.post(message) !== undefined;
  }

  private post(message: Message): number | undefined {
    if (this.closed) return undefined;
    const sequence = this.sequence;
    const timeUs = Math.round((this.clock.now() - this.startMs) * 1000) % U32;
    const frame = encodeFrame(message.type, sequence, timeUs, encodeMessage(message));
    this.sent.set(sequence, message);
    this.sent.delete((sequence - SENT_KEPT + U32) % U32);
    this.sequence = (sequence + 1) % U32;
    this.framesSent++;
    this.transport.send(frame);
    return sequence;
  }

  private bytes(bytes: Uint8Array) {
    const frames = this.saved.push(bytes);
    if (frames > 0) {
      this.framesReceived += frames;
      this.lastFrameMs = this.clock.now();
    }
    this.checkBoot();
    this.notify();
  }

  // A board's sequence goes back only when it boots again. Its LOG_START says so, but when that
  // frame is lost the link takes the new boot's frames for repeats of the old one's: the page would show
  // the old state, armed or not, until the next periodic header copy, which an armed HIL board never
  // sends.
  private checkBoot() {
    if (!this.started || this.link.report.repeats === this.repeatsSeen || this.clock.now() - this.headerAskedMs < HEADER_RETRY_MS) return;
    this.askHeader();
  }

  private askHeader() {
    this.headerAskedMs = this.clock.now();
    this.repeatsSeen = this.link.report.repeats;
    this.send({ type: MESSAGE_TYPE_HEADER_REQUEST });
  }

  private message(message: LogMessage, frame: LinkFrame) {
    switch (message.type) {
      case MESSAGE_TYPE_DEVICE_INFO:
        this.info = message.payload;
        if (this.causeDue) this.causeDue.resetCause = message.payload.resetCause;
        this.causeDue = undefined;
        break;
      case MESSAGE_TYPE_DIAG_STATUS:
        this.status = message.payload;
        break;
      case MESSAGE_TYPE_HIL_STATUS:
        this.hilStatus = message.payload;
        break;
      case MESSAGE_TYPE_FLIGHT_OUTPUT: {
        const output = message.payload;
        this.each((listener) => listener.onOutput?.(output));
        break;
      }
      case MESSAGE_TYPE_HIL_TICK: {
        const tick = message.payload;
        this.each((listener) => listener.onHilTick?.(tick, frame));
        break;
      }
      case MESSAGE_TYPE_IMU_SAMPLE:
        this.imuRing.push({ timeUs: frame.timeUs, sample: message.payload });
        break;
      case MESSAGE_TYPE_I2C_SCAN_RESULT:
        this.scanResult = message.payload;
        break;
      case MESSAGE_TYPE_ERROR: {
        const { sequence } = message.payload;
        const command = sequence === undefined ? undefined : this.sent.get(sequence);
        const error: DeviceError = { ...message.payload, ...(command && { command }), atMs: this.clock.now() };
        this.errors.push(error);
        if (this.errors.length > ERRORS_KEPT) this.errors.shift();
        this.each((listener) => listener.onError?.(error));
        break;
      }
    }
  }

  // The board booted again: nothing it said before holds, and it boots disarmed.
  private restart(header: LogStart) {
    const restart = { sessionId: header.sessionId, atMs: this.clock.now() };
    this.causeDue = restart;
    this.repeatsSeen = this.link.report.repeats;
    this.restarts.push(restart);
    this.info = undefined;
    this.status = undefined;
    this.hilStatus = undefined;
    this.scanResult = undefined;
    this.imuRing.clear();
    this.each((listener) => listener.onRestart?.(restart));
  }

  private end() {
    if (this.closed) return;
    this.closed = true;
    for (const stop of this.stops.splice(0)) stop();
    this.notify();
  }

  private each(call: (listener: DeviceListener) => void) {
    for (const listener of [...this.listeners]) if (this.listeners.has(listener)) call(listener);
  }

  private notify() {
    this.shown = this.linkState;
    for (const run of [...this.subscribers]) if (this.subscribers.has(run)) run();
  }
}
