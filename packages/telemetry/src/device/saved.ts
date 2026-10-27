import { FRAME_CRC_SIZE, FRAME_HEADER_SIZE, FrameParser } from '@dronelab/protocol';

import { decodeLogStart, isLogStart } from '../log/stream';

export interface SavedSession {
  sessionId: number;
  bytes: Uint8Array;
  // Bytes past the cap, not kept.
  droppedBytes: number;
}

class Kept {
  private parts: Uint8Array[] = [];
  private length = 0;
  droppedBytes = 0;

  constructor(
    readonly sessionId: number,
    private readonly capBytes: number,
  ) {}

  append(bytes: Uint8Array) {
    if (bytes.length === 0) return;
    // A capped file may end mid-frame, which readLog reads as a damaged tail.
    const room = Math.max(0, this.capBytes - this.length);
    if (bytes.length > room) {
      this.droppedBytes += bytes.length - room;
      bytes = bytes.subarray(0, room);
    }
    if (bytes.length === 0) return;
    this.parts.push(bytes.slice());
    this.length += bytes.length;
  }

  saved(): SavedSession {
    const bytes = new Uint8Array(this.length);
    let at = 0;
    for (const part of this.parts) {
      bytes.set(part, at);
      at += part.length;
    }
    return { sessionId: this.sessionId, bytes, droppedBytes: this.droppedBytes };
  }
}

// The bytes of the session a board runs, from the start of the first LOG_START seen of it, so that
// they read as a log: a header copy when the link joined mid-session, the boot's own after a restart.
// A LOG_START of another session starts another buffer, and the one before it is kept.
export class SessionBytes {
  private readonly parser = new FrameParser();
  // Received bytes from the first the parser has not yet made a frame or a fault of.
  private pending = new Uint8Array(0);
  private current: Kept | undefined;
  private previous: Kept | undefined;

  constructor(private readonly capBytes: number) {}

  // Returns the intact frames the bytes completed.
  push(bytes: Uint8Array): number {
    this.parser.push(bytes);
    const pending = new Uint8Array(this.pending.length + bytes.length);
    pending.set(this.pending);
    pending.set(bytes, this.pending.length);
    let used = 0;
    let appended = 0;
    let frames = 0;
    for (let result = this.parser.next(); result; result = this.parser.next()) {
      const at = used;
      if (result.kind === 'frame') {
        const { frame } = result;
        frames++;
        used += FRAME_HEADER_SIZE + frame.payload.length + FRAME_CRC_SIZE;
        if (!isLogStart(frame)) continue;
        const { sessionId } = decodeLogStart(frame.payload);
        if (this.current?.sessionId === sessionId) continue;
        this.current?.append(pending.subarray(appended, at));
        this.previous = this.current ?? this.previous;
        this.current = new Kept(sessionId, this.capBytes);
        appended = at;
      } else used += result.kind === 'fault' ? result.skipped : result.bytes;
    }
    if (this.current) this.current.append(pending.subarray(appended, used));
    this.pending = pending.slice(used);
    return frames;
  }

  // The previous session, if any, then the current one.
  sessions(): SavedSession[] {
    return [this.previous, this.current].filter((kept) => kept !== undefined).map((kept) => kept.saved());
  }
}
