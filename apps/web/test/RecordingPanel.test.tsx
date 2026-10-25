// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import { createAxisFlightCore, createFlightCore } from '@dronelab/flight-wasm';
import {
  createAxisRecording,
  createAxisSim,
  createQuadRecording,
  quadRollRecovery,
  rollRecovery,
  type AxisRecording,
  type LegacyAxisRecording,
} from '@dronelab/scenarios';
import { act, cleanup, fireEvent, render, screen } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { RecordingPanel } from '../src/RecordingPanel';
import type { ImportedRecording } from '../src/recordingFile';
import { useQuadSim, type LiveQuadSim } from '../src/useQuadSim';
import { quadSample } from './quad-samples';

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const exportButton = () => screen.getByRole('button', { name: 'Export run' }) as HTMLButtonElement;
const fileInput = () => screen.getByLabelText('Recording file') as HTMLInputElement;

let downloads: { blob: Blob; fileName: string }[];
beforeEach(() => {
  downloads = [];
  const blobs = new Map<string, Blob>();
  vi.spyOn(URL, 'createObjectURL').mockImplementation((blob) => {
    const url = `blob:${blobs.size}`;
    blobs.set(url, blob as Blob);
    return url;
  });
  vi.spyOn(URL, 'revokeObjectURL').mockImplementation(() => {});
  vi.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(function (this: HTMLAnchorElement) {
    const blob = blobs.get(this.getAttribute('href') ?? '');
    if (blob) downloads.push({ blob, fileName: this.download });
  });
});

afterEach(() => {
  cleanup();
  vi.restoreAllMocks();
});

// A live run that nothing steps unless the test does.
async function renderPanel(onImport: (recording: ImportedRecording) => void = () => {}) {
  const core = await createFlightCore(wasm);
  let current: LiveQuadSim | null = null;
  function Harness() {
    const { live } = useQuadSim(quadRollRecovery, core);
    current = live;
    return live && <RecordingPanel scenario={quadRollRecovery} live={live} imported={null} check={null} onImport={onImport} onClose={() => {}} />;
  }
  render(<Harness />);
  return () => {
    if (!current) throw new Error('no live sim');
    return current;
  };
}

const pick = (contents: string) =>
  fireEvent.change(fileInput(), { target: { files: [new File([contents], 'run.json', { type: 'application/json' })] } });

it('allows export only once the run has finished', async () => {
  const live = await renderPanel();
  act(() => live().step(10));
  expect(exportButton().disabled).toBe(true);
  expect(screen.getByText('Export is available once the run has finished.')).toBeTruthy();

  act(() => live().step(Number.POSITIVE_INFINITY));
  expect(exportButton().disabled).toBe(false);
  expect(screen.queryByText(/Export is available/)).toBeNull();
});

it('downloads the finished run, events included, as a recording named after the scenario', async () => {
  const live = await renderPanel();
  act(() => live().step(10));
  act(() => live().apply({ kind: 'setpoint', target: { ...quadRollRecovery.target, pitchRad: 0.1 } }));
  act(() => live().step(Number.POSITIVE_INFINITY));

  fireEvent.click(exportButton());
  expect(downloads.map((d) => d.fileName)).toEqual(['roll-recovery.json']);
  expect(JSON.parse(await downloads[0]!.blob.text())).toEqual(JSON.parse(JSON.stringify(createQuadRecording(quadRollRecovery, live()))));
  expect(live().events).toHaveLength(1);
});

it('says why a run cannot be exported and downloads nothing', () => {
  const sample = quadSample(0, { velocityMS: { x: 0, y: Number.NaN, z: 0 } });
  render(
    <RecordingPanel
      scenario={quadRollRecovery}
      live={{ done: true, events: [], samples: [sample] }}
      imported={null}
      check={null}
      onImport={() => {}}
      onClose={() => {}}
    />,
  );

  fireEvent.click(exportButton());
  expect(screen.getByRole('alert').textContent).toBe('✗Export failed: samples[0].velocityMS.y must be a finite number, got NaN');
  expect(downloads).toEqual([]);
});

it('opens the file picker from the import button', async () => {
  await renderPanel();
  const click = vi.spyOn(fileInput(), 'click').mockImplementation(() => {});
  fireEvent.click(screen.getByRole('button', { name: 'Import recording…' }));
  expect(click).toHaveBeenCalledOnce();
});

// A version 3 single-axis run, as the page wrote them before the quad.
async function axisFile(): Promise<AxisRecording> {
  const sim = createAxisSim(rollRecovery, await createAxisFlightCore(wasm));
  while (!sim.done) sim.step();
  return createAxisRecording(rollRecovery, sim);
}

it('hands a valid quad file to onImport as a parsed recording', async () => {
  const onImport = vi.fn();
  const live = await renderPanel(onImport);
  act(() => live().step(Number.POSITIVE_INFINITY));
  const file = JSON.stringify(createQuadRecording(quadRollRecovery, live()));

  pick(file);
  await vi.waitFor(() => expect(onImport).toHaveBeenCalledOnce());
  expect(onImport).toHaveBeenCalledWith(JSON.parse(file));
  expect(screen.queryByRole('alert')).toBeNull();
});

it('hands a single-axis file of any version to onImport too', async () => {
  const onImport = vi.fn();
  await renderPanel(onImport);
  const file = JSON.stringify(await axisFile());

  pick(file);
  await vi.waitFor(() => expect(onImport).toHaveBeenCalledOnce());
  expect(onImport).toHaveBeenCalledWith(JSON.parse(file));
});

const cutShort = async () => {
  const recording = await axisFile();
  return JSON.stringify({ ...recording, samples: recording.samples.slice(0, -1) });
};

it.each([
  ['a file that is not JSON', async () => 'roll recovery', /^✗Import failed: .*JSON/],
  ['a file that is not an object', async () => '[1]', /^✗Import failed: recording must be an object, got an array$/],
  ['a file of null', async () => 'null', /^✗Import failed: recording must be an object, got null$/],
  ['a file of a string', async () => '"x"', /^✗Import failed: recording must be an object, got "x"$/],
  [
    'a file of another format',
    async () => JSON.stringify({ format: 'dronelab.run', version: 1 }),
    /^✗Import failed: format must be "dronelab\.quad-run" or "dronelab\.axis-run", got "dronelab\.run"$/,
  ],
  ['a file of no format', async () => '{}', /^✗Import failed: format must be "dronelab\.quad-run" or "dronelab\.axis-run", got nothing$/],
  ['a newer quad version', async () => JSON.stringify({ format: 'dronelab.quad-run', version: 2 }), /^✗Import failed: version must be 1, got 2$/],
  ['a newer axis version', async () => JSON.stringify({ format: 'dronelab.axis-run', version: 4 }), /^✗Import failed: version must be 1, 2 or 3, got 4$/],
  [
    'a version 2 axis file without a scenario',
    async () => JSON.stringify({ format: 'dronelab.axis-run', version: 2 }),
    /^✗Import failed: scenario must be an object, got nothing$/,
  ],
  [
    'a quad scenario the sim refuses',
    async () => JSON.stringify({ format: 'dronelab.quad-run', version: 1, scenario: { ...quadRollRecovery, durationS: 10.0005 }, events: [], samples: [] }),
    /^✗Import failed: scenario\.durationS \/ scenario\.controlDtS must be a whole number/,
  ],
  ['a version 3 axis file missing a sample', cutShort, /^✗Import failed: samples must hold one sample per controller tick, 5001, got 5000$/],
])('shows why %s cannot be imported and imports nothing', async (_, file, message) => {
  const contents = await file();
  const onImport = vi.fn();
  await renderPanel(onImport);

  pick(contents);
  expect((await screen.findByRole('alert')).textContent).toMatch(message);
  expect(onImport).not.toHaveBeenCalled();
});

it('clears the picked file, so that picking the same file again fires a change', async () => {
  const setValue = vi.spyOn(HTMLInputElement.prototype, 'value', 'set');
  const onImport = vi.fn();
  const live = await renderPanel(onImport);
  act(() => live().step(Number.POSITIVE_INFINITY));
  expect(setValue).not.toHaveBeenCalled();

  pick(JSON.stringify(createQuadRecording(quadRollRecovery, live())));
  await vi.waitFor(() => expect(onImport).toHaveBeenCalledOnce());
  expect(setValue).toHaveBeenCalledWith('');
});

it('ignores a change that picked no file', async () => {
  const onImport = vi.fn();
  await renderPanel(onImport);

  fireEvent.change(fileInput(), { target: { files: [] } });
  await act(async () => {});
  expect(screen.queryByRole('alert')).toBeNull();
  expect(onImport).not.toHaveBeenCalled();
});

it('clears an import error once the run exports', async () => {
  const live = await renderPanel();
  act(() => live().step(Number.POSITIVE_INFINITY));
  pick('{');
  await screen.findByRole('alert');

  fireEvent.click(exportButton());
  expect(downloads).toHaveLength(1);
  expect(screen.queryByRole('alert')).toBeNull();
});

it('clears the import error once a file imports', async () => {
  const live = await renderPanel();
  act(() => live().step(Number.POSITIVE_INFINITY));

  pick('{');
  await screen.findByRole('alert');
  pick(JSON.stringify(createQuadRecording(quadRollRecovery, live())));
  await vi.waitFor(() => expect(screen.queryByRole('alert')).toBeNull());
});

// As M1 wrote a run, before the estimator.
const v2: LegacyAxisRecording = {
  format: 'dronelab.axis-run',
  version: 2,
  scenario: { ...rollRecovery, flight: { roll: rollRecovery.flight.roll, baseThrottle: rollRecovery.flight.baseThrottle } },
  events: [],
  samples: [],
};

it('says in its one live region that a viewed single-axis file cannot be replayed, and keeps the live run from export until it is closed', async () => {
  const onClose = vi.fn();
  const panel = (imported: ImportedRecording | null) => (
    <RecordingPanel
      scenario={quadRollRecovery}
      live={{ done: true, events: [], samples: [] }}
      imported={imported}
      check={null}
      onImport={() => {}}
      onClose={onClose}
    />
  );
  const view = render(panel(null));
  const region = screen.getByRole('status');
  expect(region.textContent).toBe('');

  view.rerender(panel(v2));
  expect(screen.getByRole('status')).toBe(region);
  expect(region.textContent).toBe(
    'Showing the recorded run: a single-axis run (version 2) from the pivot this page no longer simulates, so it cannot be replayed.',
  );
  expect(exportButton().disabled).toBe(true);
  expect(screen.getByText('Close the recording to export the live run.')).toBeTruthy();
  expect(screen.queryByRole('button', { name: 'Close replay' })).toBeNull();
  fireEvent.click(screen.getByRole('button', { name: 'Close recording' }));
  expect(onClose).toHaveBeenCalledOnce();

  view.rerender(panel({ ...v2, version: 1 }));
  expect(region.textContent).toMatch(/^Showing the recorded run: a single-axis run \(version 1\) /);
  view.rerender(panel(await axisFile()));
  expect(region.textContent).toMatch(/^Showing the recorded run: a single-axis run \(version 3\) /);
  expect(exportButton().disabled).toBe(true);

  view.rerender(panel(null));
  expect(exportButton().disabled).toBe(false);
  expect(region.textContent).toBe('');
  expect(screen.queryByText(/Close the recording/)).toBeNull();
});
