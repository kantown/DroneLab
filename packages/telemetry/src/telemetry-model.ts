import {
  MESSAGE_TYPE_ARM,
  MESSAGE_TYPE_CONTROL_TARGET,
  MESSAGE_TYPE_DISARM,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_MARKER,
  MESSAGE_TYPE_SENSOR_FRAME,
  MESSAGE_TYPE_SIM_TRUTH,
  type ControlTarget,
  type LogStart,
} from '@dronelab/protocol';

import type { Link, LinkFrame } from './link';
import type { Fields, LogMessage } from './log/contract';
import type { LogMarker, TickView } from './log/read';

// The TickViews a link has delivered, as playback and live telemetry show them. A discontinuity
// voids everything after its time, and a restart everything.
export class TelemetryModel {
  private tickList: TickView[] = [];
  private markerList: LogMarker[] = [];
  private targets: { timeUs: number; target: Fields<ControlTarget> }[] = [];
  private readonly stop: () => void;

  constructor(private readonly link: Link) {
    this.stop = link.listen({
      onMessage: (message, frame) => this.message(message, frame),
      // An M5-contract log reserved ARM and DISARM.
      onReserved: (type, _name, frame) => this.arming(type, frame.timeUs),
      onDiscontinuity: (timeUs) => this.truncate(timeUs),
      onRestart: () => this.truncate(-Infinity),
    });
  }

  // The header the link took: a copy that differs from it does not replace it.
  get start(): LogStart | undefined {
    return this.link.header;
  }

  get ticks(): readonly TickView[] {
    return this.tickList;
  }

  get markers(): readonly LogMarker[] {
    return this.markerList;
  }

  close(): void {
    this.stop();
  }

  // A tick frame without its tick never gets past the message layer.
  private message(message: LogMessage, frame: LinkFrame) {
    const { timeUs } = frame;
    switch (message.type) {
      case MESSAGE_TYPE_CONTROL_TARGET:
        this.targets.push({ timeUs, target: message.payload });
        return;
      case MESSAGE_TYPE_MARKER:
        this.markerList.push({ ...message.payload, timeUs });
        return;
      case MESSAGE_TYPE_ARM:
      case MESSAGE_TYPE_DISARM:
        return this.arming(message.type, timeUs);
      case MESSAGE_TYPE_SENSOR_FRAME: {
        const { tick, dtS, sensors } = message.payload;
        Object.assign(this.view(tick!, timeUs), { dtS, sensors });
        return;
      }
      case MESSAGE_TYPE_FLIGHT_OUTPUT:
        this.view(message.payload.tick!, timeUs).output = message.payload.output;
        return;
      case MESSAGE_TYPE_SIM_TRUTH:
        this.view(message.payload.tick!, timeUs).truth = message.payload;
        return;
    }
  }

  private arming(type: number, timeUs: number) {
    if (type === MESSAGE_TYPE_ARM || type === MESSAGE_TYPE_DISARM) this.markerList.push({ timeUs, kind: type === MESSAGE_TYPE_ARM ? 'arm' : 'disarm' });
  }

  // The link has checked the ticks: a tick frame names the last tick or a later one.
  private view(tick: number, timeUs: number): TickView {
    const last = this.tickList.at(-1);
    if (last?.tick === tick) return last;
    const view: TickView = { tick, timeUs };
    const target = this.targets.at(-1)?.target;
    if (target) view.target = target;
    this.tickList.push(view);
    return view;
  }

  private truncate(timeUs: number) {
    const after = <T extends { timeUs: number }>(list: T[]) => {
      let keep = list.length;
      while (keep > 0 && list[keep - 1]!.timeUs > timeUs) keep--;
      list.length = keep;
    };
    after(this.tickList);
    after(this.markerList);
    after(this.targets);
  }
}
