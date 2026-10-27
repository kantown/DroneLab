import {
  CONTRACT_SCHEMA,
  FRAME_SCHEMA_CHUNK_MAX,
  MESSAGE_TYPE_LOG_START,
  MESSAGE_TYPE_SCHEMA,
  encodeFrame,
  encodeMessage,
  type LogStart,
  type Message,
} from '@dronelab/protocol';

import { HEADER_INTERVAL_US } from './stream';

const U32 = 2 ** 32;

export const DESCRIPTION_BYTES = new TextEncoder().encode(CONTRACT_SCHEMA);

// LOG_START, then the description in order, each chunk but the last FRAME_SCHEMA_CHUNK_MAX long.
export function headerMessages(start: LogStart, description: Uint8Array = DESCRIPTION_BYTES): Message[] {
  const messages: Message[] = [{ type: MESSAGE_TYPE_LOG_START, payload: start }];
  for (let offset = 0; offset < description.length; offset += FRAME_SCHEMA_CHUNK_MAX) {
    messages.push({
      type: MESSAGE_TYPE_SCHEMA,
      payload: { offset, totalLength: description.length },
      items: description.subarray(offset, offset + FRAME_SCHEMA_CHUNK_MAX),
    });
  }
  return messages;
}

// Writes the header, then appends frames numbered from 0. A copy of the header goes before the
// first frame at or past each interval mark, and one more at the end, so a damaged header costs only
// its own frames and a receiver joining mid-stream has one within an interval.
export class LogWriter {
  private readonly frames: Uint8Array[] = [];
  private sequence = 0;
  private lastUs = 0;
  private nextCopyUs: number | undefined;
  private bytes: Uint8Array | undefined;

  constructor(
    private readonly start: LogStart,
    private readonly intervalUs = HEADER_INTERVAL_US,
    // Each frame as it is written, header copies included, so a reader can follow the log.
    private readonly onFrame?: (frame: Uint8Array) => void,
  ) {
    if (!(intervalUs > 0 && Number.isFinite(intervalUs))) throw new Error(`the header interval must be positive and finite, got ${intervalUs} µs`);
  }

  // `timeUs` is unwrapped and never decreases; a frame carries it modulo 2^32.
  append(message: Message, timeUs: number): void {
    if (this.bytes) throw new Error('the log is closed');
    if (!(Number.isInteger(timeUs) && timeUs >= this.lastUs)) throw new Error(`frame time ${timeUs} µs must be a whole number, not before ${this.lastUs} µs`);
    if (this.nextCopyUs === undefined) {
      this.header(timeUs);
      this.nextCopyUs = timeUs + this.intervalUs;
    } else if (timeUs >= this.nextCopyUs) {
      this.header(timeUs);
      while (this.nextCopyUs <= timeUs) this.nextCopyUs += this.intervalUs;
    }
    this.write(message, timeUs);
  }

  // Writes the last header copy and returns the log.
  close(): Uint8Array {
    if (!this.bytes) {
      if (this.nextCopyUs === undefined) this.header(this.lastUs);
      this.header(this.lastUs);
      this.bytes = new Uint8Array(this.frames.reduce((n, frame) => n + frame.length, 0));
      let at = 0;
      for (const frame of this.frames) {
        this.bytes.set(frame, at);
        at += frame.length;
      }
    }
    return this.bytes;
  }

  private header(timeUs: number) {
    for (const message of headerMessages(this.start)) this.write(message, timeUs);
  }

  private write(message: Message, timeUs: number) {
    const frame = encodeFrame(message.type, this.sequence, timeUs % U32, encodeMessage(message));
    this.frames.push(frame);
    this.onFrame?.(frame);
    this.sequence = (this.sequence + 1) % U32;
    this.lastUs = timeUs;
  }
}
