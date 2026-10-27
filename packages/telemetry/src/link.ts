import { CONTRACT_MESSAGE_TABLE, type LogStart } from '@dronelab/protocol';

import type { LogContract, LogMessage } from './log/contract';
import type { LogModel } from './log/read';
import { LogStream, type LogReport, type StreamFrame } from './log/stream';
import type { ByteSource } from './transport';

export interface LinkFrame {
  sequence: number;
  // Unwrapped.
  timeUs: number;
}

export interface LinkListener {
  onMessage?(message: LogMessage, frame: LinkFrame): void;
  // Counted and passed up undecoded, and never forwarded: a type this reader or the log's contract
  // reserves, such as ARM and DISARM in an M5 log. Of this reader's type.
  onReserved?(type: number, name: string, frame: LinkFrame): void;
  // Everything after timeUs is void.
  onDiscontinuity?(timeUs: number): void;
  // A LOG_START of another session: what came before belongs to another run.
  onRestart?(header: LogStart): void;
  onEnd?(): void;
}

export interface LinkOptions {
  // The header readLog found, as playback from a file has it. Without one the link waits for a
  // header copy, holding what it cannot decode yet.
  header?: LogStart;
  // The contract readLog found with a header under another one than this reader's. Without it the
  // link waits for the description, holding what it cannot decode yet.
  contract?: LogContract;
  // The log the source plays as its chunks, from the start: the link takes its header, and after a
  // discontinuity at t reads on in the state a straight play has before the first chunk later than
  // t, so a seek changes nothing it delivers.
  log?: LogModel;
  // Whether the bytes start at a log's start, where its first frame is sequence 0. By default when
  // given a header, or a log that does not start mid-session.
  fileStart?: boolean;
  // How long a frame waits for a header copy.
  holdUs?: number;
}

// The protocol over any byte source, which it never learns the kind of (CLAUDE.md MUST 7).
export class Link {
  private readonly stream: LogStream;
  private readonly listeners = new Set<LinkListener>();
  private readonly stopListening: () => void;
  // After a resume the stream reads again what its frame layer held. The frames there that end by
  // here it passed on before the discontinuity, and the listeners kept them: they come before its
  // time.
  private passedUntil = 0;
  private readonly midSessionAt: number | undefined;

  constructor(source: ByteSource, options: LinkOptions = {}) {
    const { log } = options;
    this.midSessionAt = log?.midSessionAt;
    const header = log?.start ?? options.header;
    this.stream = new LogStream({
      header,
      contract: log?.contract ?? options.contract,
      start: (options.fileStart ?? (log ? log.sequenceStart === 'file' : header !== undefined)) ? 'file' : 'baseline',
      holdUs: options.holdUs,
      onFrame: (frame) => this.deliver(frame),
      onRestart: (header) => this.each((listener) => listener.onRestart?.(header)),
    });
    this.stopListening = source.listen({
      onBytes: (bytes) => this.stream.push(bytes),
      onDiscontinuity: (timeUs) => {
        if (log) {
          const { state, pending } = log.resumeAt(timeUs);
          this.passedUntil = Math.min(this.stream.state.position, state.position + pending.length);
          this.stream.resume(state, pending);
        } else this.stream.reset(timeUs);
        this.each((listener) => listener.onDiscontinuity?.(timeUs));
      },
      onEnd: () => {
        this.stream.finish();
        this.each((listener) => listener.onEnd?.());
      },
    });
  }

  // Since the start, or the last discontinuity.
  get report(): LogReport {
    const report = this.stream.report;
    if (this.midSessionAt !== undefined) report.midSessionAt = this.midSessionAt;
    return report;
  }

  get header(): LogStart | undefined {
    return this.stream.start;
  }

  listen(listener: LinkListener): () => void {
    this.listeners.add(listener);
    return () => {
      this.listeners.delete(listener);
    };
  }

  close(): void {
    this.stopListening();
  }

  private deliver(frame: StreamFrame) {
    if (frame.status !== 'accepted' && frame.status !== 'reserved') return;
    if (frame.offset + frame.size <= this.passedUntil) return;
    const at = { sequence: frame.sequence, timeUs: frame.timeUs! };
    if (frame.status === 'reserved') {
      const type = frame.ownType!;
      const name = CONTRACT_MESSAGE_TABLE.get(type)!.name;
      this.each((listener) => listener.onReserved?.(type, name, at));
      return;
    }
    const message = this.stream.contract!.decode(frame.type, frame.payload);
    this.each((listener) => listener.onMessage?.(message, at));
  }

  private each(call: (listener: LinkListener) => void) {
    for (const listener of [...this.listeners]) if (this.listeners.has(listener)) call(listener);
  }
}
