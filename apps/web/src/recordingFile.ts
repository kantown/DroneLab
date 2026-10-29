import {
  AXIS_RECORDING_FORMAT,
  describeValue,
  parseAxisRecording,
  parseQuadRecording,
  QUAD_RECORDING_FORMAT,
  type ImportedAxisRecording,
  type QuadRecording,
} from '@dronelab/scenarios';

export type ImportedRecording = QuadRecording | ImportedAxisRecording;

export const isAxisRecording = (recording: ImportedRecording): recording is ImportedAxisRecording =>
  recording.format === AXIS_RECORDING_FORMAT;

// For untrusted input, e.g. JSON.parse of an imported file: a quad run, or a single-axis run of any
// version. Throws naming the first offending path.
export function parseRecording(json: unknown): ImportedRecording {
  if (typeof json === 'object' && json !== null && !Array.isArray(json)) {
    const { format } = json as { format?: unknown };
    if (format === AXIS_RECORDING_FORMAT) return parseAxisRecording(json);
    if (format !== QUAD_RECORDING_FORMAT) {
      throw new Error(`format must be "${QUAD_RECORDING_FORMAT}" or "${AXIS_RECORDING_FORMAT}", got ${describeValue(format)}`);
    }
  }
  const recording = parseQuadRecording(json);
  // The page times each tick at tick * controlDtS.
  if (recording.scenario.controlJitter) throw new Error('scenario.controlJitter: this page cannot show a run with control-loop jitter, whose ticks are not controlDtS apart');
  return recording;
}

// Lowercase ASCII letters, digits and dashes only, so the name is safe on every file system.
function fileSlug(scenarioName: string): string {
  const slug = scenarioName
    .normalize('NFKD')
    .replace(/[̀-ͯ]/g, '')
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, '-')
    .slice(0, 64)
    .replace(/^-+|-+$/g, '');
  return slug || 'run';
}

export function recordingFileName(scenarioName: string): string {
  return `${fileSlug(scenarioName)}.json`;
}

// A log holds no wall-clock time, so the name carries it: UTC, to the second, with no colon.
export function logFileName(scenarioName: string, now: Date): string {
  return `${fileSlug(scenarioName)}-${now.toISOString().slice(0, 19).replaceAll(':', '-')}Z.dlog`;
}

export function downloadJson(json: string, fileName: string) {
  download(new Blob([json], { type: 'application/json' }), fileName);
}

export function downloadBytes(bytes: Uint8Array, fileName: string) {
  // A copy, as a Blob takes no view that may be of a SharedArrayBuffer.
  download(new Blob([bytes.slice()], { type: 'application/octet-stream' }), fileName);
}

function download(blob: Blob, fileName: string) {
  const url = URL.createObjectURL(blob);
  const link = document.createElement('a');
  link.href = url;
  link.download = fileName;
  document.body.append(link);
  link.click();
  link.remove();
  // Not revoked at once: some browsers only read the URL after click() has returned.
  setTimeout(() => URL.revokeObjectURL(url), 10_000);
}
