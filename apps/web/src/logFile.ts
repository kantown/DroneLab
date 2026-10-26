import { readLog, type LogModel, type LogReport } from '@dronelab/telemetry';

import { parseRecording, type ImportedRecording } from './recordingFile';

// A 300 s sim log is about 58.5 MB; the JSON path keeps no limit (docs/milestones/m5.md, Size).
export const LOG_IMPORT_LIMIT_BYTES = 256 * 2 ** 20;

const MB = 2 ** 20;
// How far into a file of another extension to look for its first byte other than whitespace.
const HEAD_BYTES = 4096;
const BYTE_ORDER_MARK = [0xef, 0xbb, 0xbf];
// JSON's whitespace: space, tab, line feed, carriage return.
const WHITESPACE = new Set([0x20, 0x09, 0x0a, 0x0d]);
const OPEN_BRACE = 0x7b;

export type ImportPath = 'json' | 'log';

// `.json` and `.dlog` go by name, so a log whose first sync byte is damaged still reads as a log;
// any other file by content: JSON when its first byte other than whitespace, after an optional byte
// order mark, is `{`.
export function importPath(fileName: string, head: Uint8Array): ImportPath {
  const name = fileName.toLowerCase();
  if (name.endsWith('.json')) return 'json';
  if (name.endsWith('.dlog')) return 'log';
  let at = BYTE_ORDER_MARK.every((byte, i) => head[i] === byte) ? BYTE_ORDER_MARK.length : 0;
  while (at < head.length && WHITESPACE.has(head[at]!)) at++;
  return head[at] === OPEN_BRACE ? 'json' : 'log';
}

export interface ImportedLog {
  fileName: string;
  model: LogModel;
  report: LogReport;
}

export type ImportedFile = { path: 'json'; recording: ImportedRecording } | { path: 'log'; log: ImportedLog };

// Kept beside each recording read here rather than in it, so a recording stays what its JSON parses to.
const fileHashes = new WeakMap<ImportedRecording, number>();

// Of the file the recording was read from: a log of the recording takes it as its session. None where
// the page has no crypto.subtle, which a browser gives only a secure context (https or localhost).
export const recordingFileHash = (recording: ImportedRecording): number | undefined => fileHashes.get(recording);

// Throws with what is wrong with the file.
export async function readImportedFile(file: File): Promise<ImportedFile> {
  const lower = file.name.toLowerCase();
  const head = lower.endsWith('.json') || lower.endsWith('.dlog') ? new Uint8Array() : new Uint8Array(await file.slice(0, HEAD_BYTES).arrayBuffer());
  if (importPath(file.name, head) === 'json') {
    const bytes = new Uint8Array(await file.arrayBuffer());
    const recording = parseRecording(JSON.parse(new TextDecoder().decode(bytes)));
    if (globalThis.crypto?.subtle) fileHashes.set(recording, await sha256Id(bytes));
    return { path: 'json', recording };
  }
  if (file.size > LOG_IMPORT_LIMIT_BYTES) {
    throw new Error(`the log is ${(file.size / MB).toFixed(1)} MB, over the ${LOG_IMPORT_LIMIT_BYTES / MB} MB a log may be`);
  }
  const result = readLog(new Uint8Array(await file.arrayBuffer()));
  if (!result.ok) throw new Error(result.reason);
  return { path: 'log', log: { fileName: file.name, model: result.model, report: result.report } };
}

// The first 32 bits of the SHA-256 of the bytes, as a log's ids take them (docs/milestones/m5.md,
// LogStart).
export async function sha256Id(bytes: BufferSource): Promise<number> {
  return new DataView(await crypto.subtle.digest('SHA-256', bytes)).getUint32(0);
}
