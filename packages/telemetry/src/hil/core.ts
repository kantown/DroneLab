import {
  CONTRACT_MESSAGE_TABLE,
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
  HIL_STATE_DISARMED,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_MISSION_LOAD,
  MESSAGE_TYPE_PARAMS,
  MESSAGE_TYPE_RESET,
  MESSAGE_TYPE_SENSOR_FRAME,
  encodeMessage,
  type ControlTarget,
  type FlightOutput,
  type FlightParams,
  type Message,
  type SensorFrame,
  type Waypoint,
} from '@dronelab/protocol';

import type { DeviceClock } from '../device/clock';
import type { CoreCallMessage, DeviceError, DeviceSession } from '../device/session';

// No output for this long fails the update (docs/milestones/m7.md, No retries).
export const OUTPUT_TIMEOUT_MS = 250;
const ROUND_TRIPS_KEPT = 2500;

const ERRORS: Record<number, string> = {
  [ERROR_UNKNOWN_TYPE]: 'a type it does not know',
  [ERROR_WRONG_LENGTH]: 'the wrong length',
  [ERROR_CONTRACT]: 'no heartbeat under its contract',
  [ERROR_NOT_ARMED]: 'not armed',
  [ERROR_OUT_OF_RANGE]: 'out of range',
  [ERROR_NO_HEARTBEAT]: 'no heartbeat in the last 500 ms',
  [ERROR_TICK_ORDER]: 'a tick out of order',
};

const DISARMS: Record<number, string> = {
  [DISARM_REASON_BOOT]: 'boot',
  [DISARM_REASON_HOST]: 'the host',
  [DISARM_REASON_HEARTBEAT_LOST]: 'a lost heartbeat',
  [DISARM_REASON_BUTTON]: 'its button',
  [DISARM_REASON_WATCHDOG_RESET]: 'a watchdog reset',
};

function named(message: Message | undefined, sequence: number): string {
  if (message === undefined) return `the frame of sequence ${sequence}`;
  const name = CONTRACT_MESSAGE_TABLE.get(message.type)?.name.replace(/^MESSAGE_TYPE_/, '') ?? `type ${message.type}`;
  return message.type === MESSAGE_TYPE_SENSOR_FRAME ? `${name} of tick ${message.payload.tick} (sequence ${sequence})` : `${name} (sequence ${sequence})`;
}

interface Pending {
  tick: number;
  sentAtMs: number;
  resolve(output: FlightOutput): void;
  reject(reason: Error): void;
  stopTimer(): void;
}

// flight-core on a HIL board in lockstep, as the sim's AsyncFlightCore (docs/milestones/m7.md, Host
// side). It speaks through a DeviceSession and never sees the transport (MUST 7). The board must be
// armed in lockstep by whoever runs it; this only makes the calls.
export class HilCore {
  // Of the ticks answered, oldest first.
  readonly roundTripsMs: number[] = [];

  private readonly stops: (() => void)[] = [];
  // The frames sent since the last update's output, by identity: an ERROR for one can come back
  // inside the send that carried it, before its sequence is known here.
  private readonly since = new Set<Message>();
  private pending: Pending | undefined;
  // A refusal or a lost frame that came between updates, for the next one.
  private failure: Error | undefined;
  private lastTarget: Uint8Array | undefined;
  // The board rebooted with its params, mission and state wiped: the run cannot go on until reset().
  private restarted = false;
  // The board disarmed since the last reset(): its state no longer matches a continuation of the run.
  private disarmed = false;
  private lostFrames: number;
  private wasArmed = false;

  constructor(
    private readonly session: DeviceSession,
    private readonly clock: DeviceClock,
  ) {
    this.lostFrames = session.report.lostFrames;
    this.stops.push(
      session.listen({
        onOutput: (output) => {
          const pending = this.pending;
          if (pending === undefined || output.tick !== pending.tick || output.output === undefined) return;
          this.roundTripsMs.push(this.clock.now() - pending.sentAtMs);
          if (this.roundTripsMs.length > ROUND_TRIPS_KEPT) this.roundTripsMs.shift();
          this.settle();
          pending.resolve(output.output as FlightOutput);
        },
        onError: (error) => {
          if (error.command && this.since.has(error.command)) this.fail(this.refused(error));
        },
        onRestart: () => {
          this.lastTarget = undefined;
          this.restarted = true;
          this.wasArmed = false;
          if (this.pending) this.fail(new Error('the board restarted'));
        },
      }),
      session.subscribe(() => this.watch()),
    );
  }

  // The board's, from its LOG_START.
  get coreId(): number {
    return this.header().coreId;
  }

  get sourceId(): number {
    return this.header().sourceId;
  }

  get platform(): number {
    return this.header().platform;
  }

  setParams(params: FlightParams): void {
    this.call({ type: MESSAGE_TYPE_PARAMS, payload: params });
  }

  // The board zeroes its target on RESET, so the next update sends it again.
  reset(): void {
    this.lastTarget = undefined;
    this.restarted = false;
    this.disarmed = false;
    this.call({ type: MESSAGE_TYPE_RESET });
  }

  // The sim checks a mission as the core does, so the board's refusal fails the next update instead.
  loadMission(waypoints: readonly Waypoint[], current: number): boolean {
    this.call({ type: MESSAGE_TYPE_MISSION_LOAD, payload: { current }, items: [...waypoints] });
    return true;
  }

  update(sensors: SensorFrame, target: ControlTarget, dt: number): Promise<FlightOutput> {
    if (this.pending) return Promise.reject(new Error('an update is already in flight'));
    if (this.restarted) return Promise.reject(new Error('the board restarted: the run must be reset'));
    if (this.disarmed) return Promise.reject(new Error('the board disarmed: the run must be reset'));
    const failure = this.failure ?? this.closedReason();
    this.failure = undefined;
    if (failure) {
      this.since.clear();
      return Promise.reject(failure);
    }
    const tick = this.session.nextTick;
    const encoded = encodeMessage({ type: MESSAGE_TYPE_CONTROL_TARGET, payload: target });
    const sentTarget = this.lastTarget;
    const changed = sentTarget === undefined || sentTarget.length !== encoded.length || encoded.some((byte, i) => byte !== sentTarget[i]);
    return new Promise<FlightOutput>((resolve, reject) => {
      const stopTimer = this.clock.every(OUTPUT_TIMEOUT_MS, () => this.fail(new Error(`no output for tick ${tick} in ${OUTPUT_TIMEOUT_MS} ms`)));
      const pending = { tick, sentAtMs: this.clock.now(), resolve, reject, stopTimer };
      this.pending = pending;
      this.wasArmed = this.session.armed;
      if (changed) {
        this.lastTarget = encoded;
        this.call({ type: MESSAGE_TYPE_CONTROL_TARGET, payload: target });
        if (this.pending !== pending) return;
      }
      this.call({ type: MESSAGE_TYPE_SENSOR_FRAME, payload: { tick, dtS: dt, sensors } });
    });
  }

  close(): void {
    for (const stop of this.stops.splice(0)) stop();
    this.fail(new Error('the HIL core closed'));
  }

  private header() {
    const header = this.session.header;
    if (header === undefined) throw new Error('the board has not sent its header yet');
    return header;
  }

  private call(message: CoreCallMessage) {
    this.since.add(message);
    if (this.session.call(message) !== undefined) return;
    this.since.delete(message);
    const name = CONTRACT_MESSAGE_TABLE.get(message.type)?.name.replace(/^MESSAGE_TYPE_/, '');
    this.fail(new Error(`${name} was not sent: ${this.closedReason()?.message ?? this.session.readOnly}`));
  }

  private refused(error: DeviceError): Error {
    const sequence = error.sequence ?? 0;
    const frame = named(error.command, sequence);
    if (error.code === ERROR_SEQUENCE_GAP) {
      const lost = error.detail ?? 0;
      return new Error(`the board refused ${frame}: it did not get ${named(this.session.sentMessage(lost), lost)}`);
    }
    const why = (error.code !== undefined && ERRORS[error.code]) || `error ${error.code}`;
    return new Error(`the board refused ${frame}: ${why}`);
  }

  // Silence ends in the timeout; a lost frame, a closed link and a disarm end the update at once. A
  // lost frame may have been an ERROR for a call sent since the last output, so one then fails the
  // next update; with nothing sent it cannot have been. A disarm between updates fails the next.
  private watch() {
    const lost = this.session.report.lostFrames;
    if (lost > this.lostFrames) {
      this.lostFrames = lost;
      if (this.pending || this.since.size > 0) return this.fail(new Error('a frame from the board was lost'));
    }
    const closed = this.pending && this.closedReason();
    if (closed) return this.fail(closed);
    const status = this.session.hilStatus;
    if (this.wasArmed && status?.state === HIL_STATE_DISARMED) {
      this.wasArmed = false;
      this.disarmed = true;
      if (!this.pending) return;
      const reason = status.disarmReason === undefined ? 'an unknown reason' : (DISARMS[status.disarmReason] ?? `reason ${status.disarmReason}`);
      return this.fail(new Error(`the board disarmed, by ${reason}`));
    }
    if (this.session.armed) this.wasArmed = true;
  }

  private closedReason(): Error | undefined {
    return this.session.linkState === 'closed' ? new Error('the link closed') : undefined;
  }

  private fail(reason: Error) {
    const pending = this.pending;
    if (pending === undefined) {
      this.failure ??= reason;
      return;
    }
    this.settle();
    pending.reject(reason);
  }

  private settle() {
    this.pending?.stopTimer();
    this.pending = undefined;
    this.since.clear();
  }
}
