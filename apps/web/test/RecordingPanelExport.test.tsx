// @vitest-environment happy-dom
import { createHash } from 'node:crypto';
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';
import { dirname, join } from 'node:path';

import { CORE_PLATFORM_NATIVE, CORE_PLATFORM_STM32, CORE_PLATFORM_UNKNOWN, createFlightCore } from '@dronelab/flight-wasm';
import { createQuadRecording, createQuadSim, parseQuadRecording, quadRollRecovery, quadRunToLog, type QuadEventAt, type QuadSample } from '@dronelab/scenarios';
import { readLog } from '@dronelab/telemetry';
import { cleanup, fireEvent, render, screen, waitFor } from '@testing-library/react';
import { useState } from 'react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import type { ImportedLog } from '../src/logFile';
import { RecordingPanel } from '../src/RecordingPanel';
import type { ImportedRecording } from '../src/recordingFile';
import { axisRecording } from './axis-runs';
import { flightSamples, logFile, tickMessages, tickViews, writeLog } from './logs';

const require = createRequire(import.meta.url);
const wasm = await readFile(require.resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const VERSION_1 = join(dirname(require.resolve('@dronelab/scenarios')), '../test/quad-run-v1.json');

const SHORT = { ...quadRollRecovery, durationS: 0.2 };
const sim = createQuadSim(SHORT, await createFlightCore(wasm));
while (!sim.done) sim.step();
const recordingFile = JSON.stringify(createQuadRecording(SHORT, sim));
const CORE = { coreId: 0xc0de0001, sourceId: 0x50de0002, platform: CORE_PLATFORM_NATIVE } as const;

let saved: Blob[];

beforeEach(() => {
  saved = [];
  vi.spyOn(URL, 'createObjectURL').mockImplementation((blob) => {
    saved.push(blob as Blob);
    return `blob:${saved.length}`;
  });
  vi.spyOn(URL, 'revokeObjectURL').mockImplementation(() => {});
  vi.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(() => {});
});

afterEach(() => {
  cleanup();
  vi.restoreAllMocks();
});

interface PanelProps {
  live?: { done: boolean; events: readonly QuadEventAt[]; samples: readonly QuadSample[] };
  core?: { coreId: number; sourceId: number; platform: number } | null;
  imported?: ImportedRecording | null;
}

// The panel as the page holds it: what is imported is what it shows.
function renderPanel({ live = { done: true, events: [], samples: sim.samples }, core = CORE, imported = null }: PanelProps = {}) {
  function Harness() {
    const [recording, setRecording] = useState(imported);
    const [log, setLog] = useState<ImportedLog | null>(null);
    return (
      <RecordingPanel
        scenario={SHORT}
        live={live}
        imported={recording}
        check={null}
        onImport={setRecording}
        log={log}
        onImportLog={setLog}
        core={core}
        onClose={() => (log ? setLog(null) : setRecording(null))}
      />
    );
  }
  render(<Harness />);
}

const exportLog = () => screen.getByRole<HTMLButtonElement>('button', { name: 'Export log' });
const pick = (file: File) => fireEvent.change(screen.getByLabelText('Recording file'), { target: { files: [file] } });
const savedBytes = async () => new Uint8Array(await saved.at(-1)!.arrayBuffer());
const sessionOf = (bytes: Uint8Array) => {
  const read = readLog(bytes);
  if (!read.ok) throw new Error(read.reason);
  return read.model.start.sessionId;
};
const sha256Id = (text: string) => createHash('sha256').update(text).digest().readUInt32BE(0);

it('exports the live run as the log of the core given, under the sim id the page was built with', async () => {
  renderPanel();
  fireEvent.click(exportLog());
  expect(saved[0]?.type).toBe('application/octet-stream');
  // No sim id plugin runs under the tests: 0.
  expect(await savedBytes()).toEqual(quadRunToLog({ scenario: SHORT, events: [], samples: sim.samples, ...CORE, simId: 0 }));
});

it('names a platform it does not know an unknown one', async () => {
  for (const [platform, written] of [
    [CORE_PLATFORM_STM32, CORE_PLATFORM_STM32],
    [9, CORE_PLATFORM_UNKNOWN],
  ]) {
    renderPanel({ core: { ...CORE, platform: platform! } });
    fireEvent.click(exportLog());
    const read = readLog(await savedBytes());
    if (!read.ok) throw new Error(read.reason);
    expect(read.model.start.platform).toBe(written);
    cleanup();
  }
});

it('exports an imported recording as its own log, its session the hash of the file', async () => {
  renderPanel();
  pick(new File([recordingFile], 'run.json'));
  await screen.findByRole('button', { name: 'Close replay' });
  fireEvent.click(exportLog());
  const bytes = await savedBytes();
  expect(bytes).toEqual(quadRunToLog({ ...parseQuadRecording(JSON.parse(recordingFile)), fromRecording: true, recordingHash: sha256Id(recordingFile) }));

  // A byte more, a space after the JSON, is another file and so another session; the same file again
  // is the same session. Each import lands a little later, so the log is exported until it shows.
  const exported = async () => {
    fireEvent.click(exportLog());
    return sessionOf(await savedBytes());
  };
  expect(sha256Id(`${recordingFile} `)).not.toBe(sha256Id(recordingFile));
  pick(new File([`${recordingFile} `], 'run.json'));
  await waitFor(async () => expect(await exported()).toBe(sha256Id(`${recordingFile} `)));
  pick(new File([recordingFile], 'again.json'));
  await waitFor(async () => expect(await exported()).toBe(sha256Id(recordingFile)));
});

it('exports a replay given an event of its own as the run flown, not as the recording', async () => {
  const kicked = createQuadSim(SHORT, await createFlightCore(wasm), [{ tick: 3, event: { kind: 'kick', deltaBodyRateRadS: { x: 1, y: 0, z: 0 } } }]);
  while (!kicked.done) kicked.step();
  const { events, samples } = kicked;
  renderPanel({ live: { done: true, events, samples } });
  pick(new File([recordingFile], 'run.json'));
  await screen.findByRole('button', { name: 'Close replay' });
  fireEvent.click(exportLog());
  expect(await savedBytes()).toEqual(quadRunToLog({ scenario: SHORT, events, samples, ...CORE, simId: 0 }));
});

it('says why a version 1 recording cannot become a log, until a log is exported', async () => {
  renderPanel();
  pick(new File([await readFile(VERSION_1, 'utf8')], 'run.json'));
  await screen.findByRole('button', { name: 'Close replay' });
  fireEvent.click(exportLog());
  expect(screen.getByRole('alert').textContent).toBe('✗Export failed: a version 1 recording cannot become a log: it lacks the navigation fields');
  expect(saved).toEqual([]);

  fireEvent.click(screen.getByRole('button', { name: 'Close replay' }));
  fireEvent.click(exportLog());
  expect(saved).toHaveLength(1);
  expect(screen.queryByRole('alert')).toBeNull();
});

it('offers no log until the run has finished, of no core, of a recording not read from a file, or while a log or single-axis run is shown', async () => {
  const enabled: boolean[] = [];
  const check = (props: PanelProps) => {
    renderPanel(props);
    enabled.push(!exportLog().disabled);
    cleanup();
  };
  check({});
  check({ live: { done: false, events: [], samples: sim.samples } });
  check({ core: null });
  check({ imported: parseQuadRecording(JSON.parse(recordingFile)) });
  check({ imported: JSON.parse(JSON.stringify(axisRecording())) });
  expect(enabled).toEqual([true, false, false, false, false]);

  renderPanel();
  pick(logFile(writeLog(tickMessages(tickViews(flightSamples(10))))));
  await screen.findByRole('button', { name: 'Close replay' });
  expect(exportLog().disabled).toBe(true);
  fireEvent.click(screen.getByRole('button', { name: 'Close replay' }));
  expect(exportLog().disabled).toBe(false);
});

it('replays a recording outside a secure context, where it cannot hash the file, and says why it exports no log', async () => {
  vi.stubGlobal('crypto', { ...crypto, subtle: undefined });
  try {
    renderPanel();
    pick(new File([recordingFile], 'run.json'));
    await screen.findByRole('button', { name: 'Close replay' });
    expect(screen.queryByRole('alert')).toBeNull();
    expect(exportLog().disabled).toBe(true);
    expect(screen.getByText(/^Export log needs the hash of the recording’s file/)).toBeTruthy();
  } finally {
    vi.unstubAllGlobals();
  }
});
