// @vitest-environment happy-dom
import { MESSAGE_TYPE_LOG, MESSAGE_TYPE_PARAMETER_GET } from '@dronelab/flight-wasm';
import { quadRollRecovery } from '@dronelab/scenarios';
import { emptyReport, readLog, type LogReport } from '@dronelab/telemetry';
import { cleanup, fireEvent, render, screen } from '@testing-library/react';
import { useState } from 'react';
import { afterEach, expect, it, vi } from 'vitest';

import type { ImportedLog } from '../src/logFile';
import { logFindings, RecordingPanel } from '../src/RecordingPanel';
import { parseRecording, type ImportedRecording } from '../src/recordingFile';
import { axisRecording } from './axis-runs';
import { flightSamples, frameOffsets, logFile, tickMessages, tickViews, writeLog, type LogEntry } from './logs';

afterEach(() => {
  cleanup();
  vi.restoreAllMocks();
});

const entries = tickMessages(tickViews(flightSamples(30)));
const clean = writeLog(entries);

// The panel as the page holds it: a log imported is the one it shows.
function renderPanel() {
  const onImport = vi.fn<(recording: ImportedRecording) => void>();
  const onImportLog = vi.fn<(log: ImportedLog) => void>();
  const onClose = vi.fn();
  function Harness() {
    const [log, setLog] = useState<ImportedLog | null>(null);
    return (
      <RecordingPanel
        scenario={quadRollRecovery}
        live={{ done: true, events: [], samples: [] }}
        imported={null}
        check={null}
        onImport={onImport}
        log={log}
        onImportLog={(imported) => {
          onImportLog(imported);
          setLog(imported);
        }}
        onClose={() => {
          onClose();
          setLog(null);
        }}
      />
    );
  }
  render(<Harness />);
  return { onImport, onImportLog, onClose };
}

const fileInput = () => screen.getByLabelText<HTMLInputElement>('Recording file');
const pick = (file: File) => fireEvent.change(fileInput(), { target: { files: [file] } });
const status = () => screen.getByRole('status');

const report = (bytes: Uint8Array) => {
  const read = readLog(bytes);
  if (!read.ok) throw new Error(read.reason);
  return read.report;
};

it('takes a log in the file picker', () => {
  renderPanel();
  expect(fileInput().accept).toBe('.json,.dlog,application/json');
});

it('hands a log to onImportLog, read, and reports it in the one status region', async () => {
  const { onImport, onImportLog } = renderPanel();
  const region = status();
  expect(region.textContent).toBe('');

  pick(logFile(clean));
  await vi.waitFor(() => expect(onImportLog).toHaveBeenCalledOnce());
  const log = onImportLog.mock.calls[0]![0];
  expect(log.fileName).toBe('flight.dlog');
  expect(log.report).toEqual(report(clean));
  expect(log.model.tickCount).toBe(30);
  expect(onImport).not.toHaveBeenCalled();
  expect(screen.getAllByRole('status')).toEqual([region]);
  expect(region.textContent).toBe(`Playing the log flight.dlog: ${report(clean).frames} frames, 30 ticks.Every frame read intact and in order.`);
  expect(screen.queryByRole('alert')).toBeNull();
});

it('loads a corrupt log and shows its report, the damaged tail included, as readLog reports it', async () => {
  const offsets = frameOffsets(clean);
  const damaged = clean.slice(0, offsets.at(-3)! + 9);
  // A payload byte of a frame in the middle: its CRC fails, and it is a lost frame.
  damaged[offsets[40]! + 16]! ^= 0x10;
  const expected = report(damaged);
  expect(expected.damagedTailBytes).toBeGreaterThan(0);
  expect(expected.badCrc).toBe(1);

  renderPanel();
  pick(logFile(damaged));
  await vi.waitFor(() => expect(status().textContent).toMatch(/^Playing the log/));
  expect(logFindings(expected)).toContain(`a damaged tail: ${expected.damagedTailBytes} bytes after the last intact frame`);
  expect(screen.getAllByRole('listitem').map((item) => item.textContent)).toEqual(logFindings(expected));
  expect(screen.getAllByRole('status')).toHaveLength(1);
});

it('loads a log whose first LOG_START is damaged, from a header copy, and reports it', async () => {
  const damaged = clean.slice();
  damaged[20]! ^= 0x01;
  const expected = report(damaged);
  expect(expected.badCrc).toBe(1);

  const { onImportLog } = renderPanel();
  pick(logFile(damaged));
  await vi.waitFor(() => expect(onImportLog).toHaveBeenCalledOnce());
  expect(onImportLog.mock.calls[0]![0].model.tickCount).toBe(30);
  expect(status().textContent).toBe(`Playing the log flight.dlog: ${expected.frames} frames, 30 ticks.${logFindings(expected).join('')}`);
});

it('lists the reserved frames a log holds', async () => {
  const withReserved: LogEntry[] = [...entries.slice(0, 10), { raw: MESSAGE_TYPE_LOG, timeUs: 6000 }, ...entries.slice(10, 50), { raw: MESSAGE_TYPE_PARAMETER_GET, timeUs: entries[49]!.timeUs }, ...entries.slice(50)];
  renderPanel();
  pick(logFile(writeLog(withReserved)));
  await vi.waitFor(() => expect(status().textContent).toMatch(/^Playing the log/));
  expect(screen.getByRole('listitem').textContent).toBe('reserved frames, counted and not decoded: LOG 1, PARAMETER_GET 1');
});

it('closes a log with Close replay, and keeps the live run from export while it plays', async () => {
  const { onClose } = renderPanel();
  expect(screen.queryByRole('button', { name: 'Close replay' })).toBeNull();
  pick(logFile(clean));
  await vi.waitFor(() => expect(status().textContent).not.toBe(''));
  expect(screen.getByRole<HTMLButtonElement>('button', { name: 'Export run' }).disabled).toBe(true);
  expect(screen.getByText('Close the log to export the live run.')).toBeTruthy();

  fireEvent.click(screen.getByRole('button', { name: 'Close replay' }));
  expect(onClose).toHaveBeenCalledOnce();
  expect(status().textContent).toBe('');
  expect(screen.getByRole<HTMLButtonElement>('button', { name: 'Export run' }).disabled).toBe(false);
});

it.each([
  ['a .dlog that holds no log', new File(['roll recovery'], 'flight.dlog'), 'Import failed: not a log: no intact LOG_START in any header copy'],
  ['a .json that holds a log', logFile(clean, 'run.json'), /^Import failed: .*JSON/],
])('says why %s cannot be imported', async (_, file, message) => {
  const { onImport, onImportLog } = renderPanel();
  pick(file);
  expect((await screen.findByRole('alert')).textContent?.replace('✗', '')).toMatch(message);
  expect(onImport).not.toHaveBeenCalled();
  expect(onImportLog).not.toHaveBeenCalled();
});

it('refuses a log over 256 MB, whatever its extension, and not a JSON file that big', async () => {
  const { onImportLog } = renderPanel();
  const big = logFile(clean, 'flight.bin');
  Object.defineProperty(big, 'size', { value: 300 * 2 ** 20 });
  pick(big);
  expect((await screen.findByRole('alert')).textContent).toBe('✗Import failed: the log is 300.0 MB, over the 256 MB a log may be');
  expect(onImportLog).not.toHaveBeenCalled();

  const json = new File(['{}'], 'run.json');
  Object.defineProperty(json, 'size', { value: 300 * 2 ** 20 });
  pick(json);
  await vi.waitFor(() => expect(screen.getByRole('alert').textContent).toMatch(/format must be/));
});

it('picks the path of a file of another extension by its content', async () => {
  const { onImport, onImportLog } = renderPanel();
  pick(logFile(clean, 'flight.bin'));
  await vi.waitFor(() => expect(onImportLog).toHaveBeenCalledOnce());
  pick(new File(['\n {}'], 'flight.bin'));
  expect((await screen.findByRole('alert')).textContent).toMatch(/^✗Import failed: format must be/);
  expect(onImport).not.toHaveBeenCalled();
});

it('names everything the reader counted, frame layer first', () => {
  const all: LogReport = {
    ...emptyReport(),
    frames: 900,
    badCrc: 1,
    badVersion: 2,
    badLength: 3,
    skippedBytes: 4,
    truncatedBytes: 5,
    damagedTailBytes: 6,
    wrongLength: 7,
    unknownType: 8,
    reserved: { MESSAGE_TYPE_ARM: 1, MESSAGE_TYPE_HEARTBEAT: 3 },
    gaps: [
      { sequence: 10, lost: 2 },
      { sequence: 50, lost: 7 },
    ],
    lostFrames: 9,
    duplicates: 10,
    repeats: 11,
    headerMismatches: 12,
    restarts: 13,
    timestampStepsBack: 14,
    lostTicks: 15,
    tickRepeats: 16,
    orphanOutputs: 17,
    heldDropped: 18,
    refusal: 'no header',
  };
  expect(logFindings(all)).toEqual([
    '1 frame failed the CRC',
    '2 frames of an unknown frame version',
    '3 frames of an impossible length',
    '4 bytes skipped between frames',
    '5 bytes of a frame cut short',
    'a damaged tail: 6 bytes after the last intact frame',
    '7 frames of the wrong length for its type, dropped',
    '8 frames of a type this page does not know, skipped',
    'reserved frames, counted and not decoded: ARM 1, HEARTBEAT 3',
    '9 frames lost in 2 gaps',
    '10 duplicate frames, dropped',
    '11 frames from earlier in the sequence, dropped',
    '12 header copies differing from the header',
    '13 later sessions after this one, not read',
    '14 timestamps stepping back',
    '15 ticks lost',
    '16 tick frames repeating a tick or going back, skipped',
    "17 outputs without their tick's input",
    '18 frames held too long for a header, dropped',
    'refused: no header',
  ]);
  expect(logFindings({ ...emptyReport(), frames: 5, headerMismatches: 1, lostFrames: 1, gaps: [{ sequence: 3, lost: 1 }], restarts: 1 })).toEqual([
    '1 frame lost in 1 gap',
    '1 header copy differing from the header',
    '1 later session after this one, not read',
  ]);
  expect(logFindings(emptyReport())).toEqual([]);
});


it('offers to close the log, not a single-axis recording it covers', () => {
  const read = readLog(clean);
  if (!read.ok) throw new Error(read.reason);
  render(
    <RecordingPanel
      scenario={quadRollRecovery}
      live={{ done: true, events: [], samples: [] }}
      imported={parseRecording(JSON.parse(JSON.stringify(axisRecording())))}
      check={null}
      onImport={() => {}}
      log={{ fileName: 'flight.dlog', model: read.model, report: read.report }}
      onClose={() => {}}
    />,
  );
  expect(screen.getByRole('button', { name: 'Close replay' })).toBeTruthy();
  expect(screen.getByText('Close the log to export the live run.')).toBeTruthy();
  expect(status().textContent).toMatch(/^Playing the log flight\.dlog/);
});
