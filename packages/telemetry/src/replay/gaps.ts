import {
  FRAME_HEADER_SIZE,
  FRAME_SCHEMA_CHUNK_MAX,
  MESSAGE_TYPE_LOG_START,
  MESSAGE_TYPE_SCHEMA,
  readSchemaChunk,
} from '@dronelab/protocol';

import type { FrameEntry, LogModel } from '../log/read';
import { HEADER_INTERVAL_US } from '../log/stream';
import { DESCRIPTION_BYTES } from '../log/writer';

// A frame's place in its header copy: LOG_START is 0, the SCHEMA chunk at offset o is 1 + o / max.
function headerPosition(model: LogModel, frame: FrameEntry): number | undefined {
  if (frame.type === MESSAGE_TYPE_LOG_START) return 0;
  if (frame.type !== MESSAGE_TYPE_SCHEMA) return undefined;
  const view = new DataView(model.bytes.buffer, model.bytes.byteOffset, model.bytes.byteLength);
  return 1 + readSchemaChunk(view, frame.offset + FRAME_HEADER_SIZE).offset / FRAME_SCHEMA_CHUNK_MAX;
}

function copyLength(model: LogModel): number {
  const total = model.description === undefined ? DESCRIPTION_BYTES.length : new TextEncoder().encode(model.description).length;
  return 1 + Math.ceil(total / FRAME_SCHEMA_CHUNK_MAX);
}

// The index of the first frame after a gap that may have lost a frame the core reads, or the frame
// count when there is none. A header copy is written in one piece, LOG_START then the SCHEMA chunks
// in order, before the first frame at or past each interval mark from the log's first time. So the
// frames on either side of a gap, and the marks between them, say when every lost frame was one of
// a copy's.
export function comparableEnd(model: LogModel): number {
  const copy = copyLength(model);
  let firstUs: number | undefined;
  let before: FrameEntry | undefined;
  for (let i = 0; i < model.frameCount; i++) {
    const frame = model.frame(i);
    // The frames the sequence tracker moved on, the only ones with a time: the frame before a gap is
    // the last of them.
    if (frame.timeUs === undefined) continue;
    firstUs ??= frame.timeUs;
    if (frame.lostBefore > 0 && !headerGap(model, copy, firstUs!, before, frame)) return i;
    before = frame;
  }
  return model.frameCount;
}

function headerGap(model: LogModel, copy: number, firstUs: number, before: FrameEntry | undefined, after: FrameEntry): boolean {
  const lost = after.lostBefore;
  // A log's first frames are its first copy's.
  const from = before === undefined ? -1 : headerPosition(model, before);
  if (from !== undefined) return from + lost <= copy - 1;
  const to = headerPosition(model, after);
  if (to !== undefined) return lost <= to;
  return lost === copy && markBetween(firstUs, before!.timeUs!, after.timeUs!);
}

function markBetween(firstUs: number, fromUs: number, toUs: number): boolean {
  const next = firstUs + (Math.floor((fromUs - firstUs) / HEADER_INTERVAL_US) + 1) * HEADER_INTERVAL_US;
  return next <= toUs;
}
