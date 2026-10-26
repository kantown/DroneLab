import {
  FRAME_CRC_SIZE,
  FRAME_HEADER_SIZE,
  FRAME_MAX_PAYLOAD,
  FRAME_SYNC_FIRST,
  FRAME_SYNC_SECOND,
  FRAME_VERSION,
  MESSAGES,
  STRUCT_CODECS,
  type Message,
  type MessageLayout,
} from './contract';

// Header offsets: sync pair, version, type, u16 payload length, u32 sequence, u32 timestamp in us.
const VERSION_AT = 2;
const TYPE_AT = 3;
const LENGTH_AT = 4;
const SEQUENCE_AT = 6;
const TIMESTAMP_AT = 10;
const BYTE_ITEM = 'u8';

// The zlib CRC-32 (ISO-HDLC): polynomial 0x04C11DB7 reflected, init and final XOR 0xFFFFFFFF.
const CRC_TABLE = Uint32Array.from({ length: 256 }, (_, n) => {
  let c = n;
  for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1;
  return c;
});

// Incremental: crc32(b, crc32(a)) is the CRC of a then b.
export function crc32(bytes: Uint8Array, crc = 0): number {
  let c = ~crc;
  for (const byte of bytes) c = (CRC_TABLE[(c ^ byte) & 0xff] ?? 0) ^ (c >>> 8);
  return ~c >>> 0;
}

export type MessageTable = ReadonlyMap<number, MessageLayout>;

export function messageTable(rows: readonly MessageLayout[]): MessageTable {
  return new Map(rows.map((row) => [row.type, row]));
}

export const CONTRACT_MESSAGE_TABLE = messageTable(MESSAGES);

export type MessageVerdict = 'ok' | 'wrongLength' | 'unknown' | 'reserved';

// The message layer's check of a frame that passed the frame layer, against the table of the
// stream's own contract.
export function checkMessage(table: MessageTable, type: number, length: number): MessageVerdict {
  const row = table.get(type);
  if (row === undefined) return 'unknown';
  if (row.reserved) return 'reserved';
  const extra = length - row.size;
  if (extra < 0) return 'wrongLength';
  if (row.itemSize === 0) return extra === 0 ? 'ok' : 'wrongLength';
  return extra % row.itemSize === 0 && extra / row.itemSize <= row.maxItems ? 'ok' : 'wrongLength';
}

// The row of this contract's table that takes `length` bytes of `type`: encoding is always under
// the writer's own contract, and decodeMessage reads only that contract.
function ownRow(type: number, length: number): MessageLayout {
  if (length > FRAME_MAX_PAYLOAD) throw new Error(`a payload of ${length} bytes is over FRAME_MAX_PAYLOAD (${FRAME_MAX_PAYLOAD})`);
  const verdict = checkMessage(CONTRACT_MESSAGE_TABLE, type, length);
  const row = CONTRACT_MESSAGE_TABLE.get(type);
  if (verdict === 'unknown' || row === undefined) throw new Error(`message type ${type}: not in the contract`);
  if (verdict === 'reserved') throw new Error(`${row.name}: reserved, so nothing encodes or decodes it`);
  if (verdict === 'wrongLength') throw new Error(`${row.name}: ${length} bytes is the wrong length`);
  return row;
}

function checkU32(value: number, what: string) {
  if (!(Number.isInteger(value) && value >= 0 && value <= 0xffffffff)) throw new Error(`${what} must be a whole number in [0, 2^32), got ${value}`);
}

export function encodeFrame(type: number, sequence: number, timestampUs: number, payload: Uint8Array): Uint8Array {
  ownRow(type, payload.length);
  checkU32(sequence, 'sequence');
  checkU32(timestampUs, 'timestampUs');
  const end = FRAME_HEADER_SIZE + payload.length;
  const frame = new Uint8Array(end + FRAME_CRC_SIZE);
  const view = new DataView(frame.buffer);
  frame.set([FRAME_SYNC_FIRST, FRAME_SYNC_SECOND, FRAME_VERSION, type]);
  view.setUint16(LENGTH_AT, payload.length, true);
  view.setUint32(SEQUENCE_AT, sequence, true);
  view.setUint32(TIMESTAMP_AT, timestampUs, true);
  frame.set(payload, FRAME_HEADER_SIZE);
  view.setUint32(end, crc32(frame.subarray(VERSION_AT, end)), true);
  return frame;
}

interface StructCodec {
  write(view: DataView, ptr: number, value: never): void;
  read(view: DataView, ptr: number): unknown;
}

function structCodec(name: string): StructCodec {
  const codec = (STRUCT_CODECS as Record<string, StructCodec | undefined>)[name];
  if (codec === undefined) throw new Error(`no codec for struct ${name}`);
  return codec;
}

// A message's payload: its struct as C lays it out, then its items.
export function encodeMessage(message: Message): Uint8Array {
  const items = 'items' in message ? message.items : undefined;
  const listed = CONTRACT_MESSAGE_TABLE.get(message.type);
  const length = listed === undefined ? 0 : listed.size + (items?.length ?? 0) * listed.itemSize;
  const row = ownRow(message.type, length);
  if ('payload' in message !== (row.payload !== null)) throw new Error(`${row.name}: ${row.payload === null ? 'takes no payload' : `needs its ${row.payload} payload`}`);
  if ((items !== undefined) !== (row.item !== null)) throw new Error(`${row.name}: ${row.item === null ? 'takes no items' : 'needs its items, an empty list for none'}`);
  const bytes = new Uint8Array(length);
  const view = new DataView(bytes.buffer);
  if (row.payload !== null) structCodec(row.payload).write(view, 0, (message as unknown as { payload: never }).payload);
  if (row.item === BYTE_ITEM) bytes.set(items as Uint8Array, row.size);
  else if (row.item !== null) {
    const codec = structCodec(row.item);
    (items as unknown[]).forEach((item, i) => codec.write(view, row.size + i * row.itemSize, item as never));
  }
  return bytes;
}

export function decodeMessage(type: number, payload: Uint8Array): Message {
  const row = ownRow(type, payload.length);
  const view = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
  const message: Record<string, unknown> = { type };
  if (row.payload !== null) message.payload = structCodec(row.payload).read(view, 0);
  if (row.item === BYTE_ITEM) message.items = payload.slice(row.size);
  else if (row.item !== null) {
    const codec = structCodec(row.item);
    message.items = Array.from({ length: (payload.length - row.size) / row.itemSize }, (_, i) => codec.read(view, row.size + i * row.itemSize));
  }
  return message as Message;
}

export interface Frame {
  type: number;
  sequence: number;
  timestampUs: number;
  // A view into the parser's buffer, valid until its next call.
  payload: Uint8Array;
}

// noSync: bytes with no sync pair. badVersion, badLength (over the maximum) and badCrc: a candidate
// that lost its first sync byte. incomplete: the same for one that can no longer complete at the
// end of the stream, while a frame still follows it.
export type FrameFault = 'noSync' | 'badVersion' | 'badLength' | 'badCrc' | 'incomplete';

export type ParseResult =
  | { kind: 'frame'; frame: Frame }
  | { kind: 'fault'; fault: FrameFault; skipped: number }
  // The bytes left at the end of a stream from where a frame could start, which hold no complete
  // frame.
  | { kind: 'truncated'; bytes: number };

export interface ParserCounters {
  frames: number;
  skippedBytes: number;
  badVersion: number;
  badLength: number;
  badCrc: number;
  truncatedBytes: number;
}

// Frame layer only: sync, version, a length within the maximum and the CRC, whatever the type. A
// bad candidate loses only its first sync byte and the bytes after it are scanned again, so a
// corrupt frame never hides a real one inside or after it. Every byte pushed is reported once: in
// a frame, a fault's skipped bytes or the truncated tail. The result depends only on the bytes, not
// on how they were split into pushes.
export class FrameParser {
  readonly counters: ParserCounters = { frames: 0, skippedBytes: 0, badVersion: 0, badLength: 0, badCrc: 0, truncatedBytes: 0 };
  private buffer = new Uint8Array(FRAME_HEADER_SIZE + FRAME_MAX_PAYLOAD + FRAME_CRC_SIZE);
  private view = new DataView(this.buffer.buffer);
  private start = 0;
  private end = 0;
  // Bytes dropped for want of a sync pair, reported once one comes or the stream ends.
  private garbage = 0;
  // The frame last returned, which stays in the buffer until the next call.
  private returned = 0;
  private finished = false;

  push(chunk: Uint8Array): void {
    if (this.finished) throw new Error('the stream is finished: drain the parser before pushing another');
    this.release();
    const kept = this.end - this.start;
    if (this.end + chunk.length > this.buffer.length) {
      const room = kept + chunk.length;
      const buffer = room > this.buffer.length ? new Uint8Array(Math.max(room, 2 * this.buffer.length)) : this.buffer;
      buffer.set(this.buffer.subarray(this.start, this.end));
      this.buffer = buffer;
      this.view = new DataView(buffer.buffer);
      [this.start, this.end] = [0, kept];
    }
    this.buffer.set(chunk, this.end);
    this.end += chunk.length;
  }

  // The end of the stream: next() then drains what is left, and once it returns undefined the
  // parser is empty and takes another stream.
  finish(): void {
    this.finished = true;
  }

  next(): ParseResult | undefined {
    this.release();
    const buf = this.buffer;
    // A first sync byte last in the buffer may start a frame.
    while (this.start < this.end) {
      if (buf[this.start] === FRAME_SYNC_FIRST && (this.end - this.start === 1 || buf[this.start + 1] === FRAME_SYNC_SECOND)) break;
      this.start++;
      this.garbage++;
    }
    const available = this.end - this.start;
    if (this.garbage > 0 && (available >= 2 || this.finished)) {
      const skipped = this.garbage;
      this.garbage = 0;
      this.counters.skippedBytes += skipped;
      return { kind: 'fault', fault: 'noSync', skipped };
    }
    if (available === 0) {
      if (this.finished) [this.start, this.end, this.finished] = [0, 0, false];
      return undefined;
    }

    const at = this.start;
    if (available > VERSION_AT && buf[at + VERSION_AT] !== FRAME_VERSION) return this.drop('badVersion');
    if (available >= SEQUENCE_AT) {
      const length = this.view.getUint16(at + LENGTH_AT, true);
      if (length > FRAME_MAX_PAYLOAD) return this.drop('badLength');
      if (available >= FRAME_HEADER_SIZE + length + FRAME_CRC_SIZE) {
        if (!this.crcHolds(at, length)) return this.drop('badCrc');
        this.returned = FRAME_HEADER_SIZE + length + FRAME_CRC_SIZE;
        this.counters.frames++;
        const frame = {
          type: buf[at + TYPE_AT] ?? 0,
          sequence: this.view.getUint32(at + SEQUENCE_AT, true),
          timestampUs: this.view.getUint32(at + TIMESTAMP_AT, true),
          payload: buf.subarray(at + FRAME_HEADER_SIZE, at + FRAME_HEADER_SIZE + length),
        };
        return { kind: 'frame', frame };
      }
    }
    if (!this.finished) return undefined;
    if (this.frameAfter(at)) return this.drop('incomplete');
    this.start = this.end;
    this.counters.truncatedBytes += available;
    return { kind: 'truncated', bytes: available };
  }

  private release() {
    this.start += this.returned;
    this.returned = 0;
  }

  private drop(fault: Exclude<FrameFault, 'noSync'>): ParseResult {
    this.start++;
    this.counters.skippedBytes++;
    if (fault !== 'incomplete') this.counters[fault]++;
    return { kind: 'fault', fault, skipped: 1 };
  }

  private crcHolds(at: number, length: number) {
    const end = at + FRAME_HEADER_SIZE + length;
    return crc32(this.buffer.subarray(at + VERSION_AT, end)) === this.view.getUint32(end, true);
  }

  // Whether a complete frame starts anywhere after the candidate at `at`. It cannot complete, so
  // fewer than a largest frame's bytes follow it, and no length found here can be over the maximum.
  private frameAfter(at: number) {
    const buf = this.buffer;
    for (let p = at + 1; p + SEQUENCE_AT <= this.end; p++) {
      if (buf[p] !== FRAME_SYNC_FIRST || buf[p + 1] !== FRAME_SYNC_SECOND || buf[p + VERSION_AT] !== FRAME_VERSION) continue;
      const length = this.view.getUint16(p + LENGTH_AT, true);
      if (p + FRAME_HEADER_SIZE + length + FRAME_CRC_SIZE <= this.end && this.crcHolds(p, length)) return true;
    }
    return false;
  }
}
