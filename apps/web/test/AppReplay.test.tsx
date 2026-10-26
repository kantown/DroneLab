// @vitest-environment happy-dom
import { readFile } from 'node:fs/promises';
import { createRequire } from 'node:module';

import {
  CONTRACT_SCHEMA,
  crc32,
  createFlightCore,
  decodeMessage,
  encodeMessage,
  fnv1a32,
  FRAME_CRC_SIZE,
  FRAME_HEADER_SIZE,
  MESSAGE_TYPE_FLIGHT_OUTPUT,
  MESSAGE_TYPE_LOG_START,
  MESSAGE_TYPE_SCHEMA,
  MESSAGE_TYPE_SENSOR_FRAME,
  type CorePlatform,
  type FlightOutput,
  type LogStart,
} from '@dronelab/flight-wasm';
import { createQuadSim, quadPositionHold, quadRollRecovery, quadRunToLog, type QuadScenario } from '@dronelab/scenarios';
import { act, cleanup, fireEvent, render, screen, waitFor, within } from '@testing-library/react';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { App } from '../src/App';
import type { Schedule } from '../src/openLoop';
import { fakeFrames } from './frames';
import { concat, logFile } from './logs';

vi.mock('../src/mapSurface', () => ({ maplibreSurface: () => ({ draw() {}, resize() {}, restyle() {}, dispose() {} }) }));
vi.mock('../src/QuadView', () => ({ QuadView: () => null }));

const wasm = await readFile(createRequire(import.meta.url).resolve('@dronelab/flight-wasm/wasm/flight_core.wasm'));
const core = await createFlightCore(wasm);

const SHORT: QuadScenario = { ...quadRollRecovery, durationS: 2 };
// With a place, so the map draws its tracks.
const PLACED: QuadScenario = { ...quadPositionHold, durationS: 2 };

// Flown on this build's core, so its check expects a match.
async function flown(scenario: QuadScenario) {
  const sim = createQuadSim(scenario, await createFlightCore(wasm));
  while (!sim.done) sim.step();
  return quadRunToLog({
    scenario,
    events: sim.events,
    samples: sim.samples,
    coreId: core.coreId,
    sourceId: core.sourceId,
    platform: core.platform as CorePlatform,
    simId: 3,
  });
}
const plain = await flown(SHORT);
const placed = await flown(PLACED);

interface LogFrame {
  index: number;
  type: number;
  payload: Uint8Array;
}

// The log with each frame's payload as `edit` returns it, the same length and its CRC made good;
// null drops the frame. The writer's frames follow one another from the first byte.
function rewrite(bytes: Uint8Array, edit: (frame: LogFrame) => Uint8Array | null): Uint8Array {
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const parts: Uint8Array[] = [];
  for (let at = 0, index = 0; at < bytes.length; index++) {
    const end = FRAME_HEADER_SIZE + view.getUint16(at + 4, true);
    const frame = bytes.slice(at, at + end + FRAME_CRC_SIZE);
    at += frame.length;
    const payload = edit({ index, type: frame[3]!, payload: frame.subarray(FRAME_HEADER_SIZE, end) });
    if (payload === null) continue;
    frame.set(payload, FRAME_HEADER_SIZE);
    new DataView(frame.buffer).setUint32(end, crc32(frame.subarray(2, end)), true);
    parts.push(frame);
  }
  return concat(parts);
}

const tickOf = (payload: Uint8Array) => new DataView(payload.buffer, payload.byteOffset).getUint32(0, true);

function nudged(payload: Uint8Array): Uint8Array {
  const { payload: tickOutput } = decodeMessage(MESSAGE_TYPE_FLIGHT_OUTPUT, payload) as { payload: { tick: number; output: FlightOutput } };
  const output = { ...tickOutput.output, motorFrontLeft: tickOutput.output.motorFrontLeft + 0.01 };
  return encodeMessage({ type: MESSAGE_TYPE_FLIGHT_OUTPUT, payload: { ...tickOutput, output } });
}

// The same log under a contract whose description says `edit(text)`, of the same length.
function underContract(bytes: Uint8Array, edit: (text: string) => string): Uint8Array {
  const text = new TextEncoder().encode(edit(CONTRACT_SCHEMA));
  expect(text.length).toBe(CONTRACT_SCHEMA.length);
  return rewrite(bytes, ({ type, payload }) => {
    if (type === MESSAGE_TYPE_LOG_START) {
      const { payload: start } = decodeMessage(type, payload) as { payload: LogStart };
      return encodeMessage({ type, payload: { ...start, contractHash: fnv1a32(text) } });
    }
    if (type !== MESSAGE_TYPE_SCHEMA) return payload;
    const offset = tickOf(payload);
    const out = payload.slice();
    out.set(text.subarray(offset, offset + payload.length - 8), 8);
    return out;
  });
}

let frames: ReturnType<typeof fakeFrames>;

beforeEach(() => {
  frames = fakeFrames();
  vi.stubGlobal('fetch', vi.fn(async () => ({ ok: true, status: 200, arrayBuffer: async () => new Uint8Array(wasm).buffer })));
  vi.stubGlobal(
    'ResizeObserver',
    class {
      constructor(private readonly resized: (entries: { contentRect: { width: number } }[]) => void) {}
      observe() {
        this.resized([{ contentRect: { width: 600 } }]);
      }
      disconnect() {}
    },
  );
});

afterEach(() => {
  cleanup();
  vi.unstubAllGlobals();
  vi.restoreAllMocks();
});

const button = (name: string) => screen.getByRole<HTMLButtonElement>('button', { name });
const status = () => screen.getByRole('status').textContent;
const time = () => within(screen.getByRole('group', { name: 'Timeline' })).getByText(/^t = /).textContent;
const pickB = (option: string) => fireEvent.change(screen.getByLabelText('B'), { target: { value: option } });

async function flyToEnd(scenario = SHORT, nextChunk?: Schedule) {
  render(<App scenario={scenario} {...(nextChunk && { nextChunk })} />);
  fireEvent.click(await screen.findByRole('button', { name: 'Run to end' }));
}

async function play(bytes: Uint8Array, name = 'a.dlog') {
  render(<App scenario={SHORT} />);
  await screen.findByRole('button', { name: 'Run to end' });
  fireEvent.change(screen.getByLabelText('Recording file'), { target: { files: [logFile(new Uint8Array(bytes), name)] } });
  await screen.findByRole('heading', { name });
  await waitFor(() => expect(frames.pending).toBe(1));
}

it('reads the finished run as an exact match through the same core', async () => {
  await flyToEnd();
  fireEvent.click(button('Check replay'));
  await waitFor(() => expect(status()).toMatch('Replay check: exact match, same core. 1001 ticks compared.'));
});

it('names the tick and field of a flipped output, and jumps the timeline there', async () => {
  await play(rewrite(plain, ({ type, payload }) => (type === MESSAGE_TYPE_FLIGHT_OUTPUT && tickOf(payload) === 600 ? nudged(payload) : payload)));
  fireEvent.click(button('Check replay'));
  await waitFor(() => expect(status()).toMatch(/diverges, same core.*first at tick 600 \(t = 1\.200 s\), output\.motor_front_left:/));

  fireEvent.click(button('Jump to the divergence'));
  expect(screen.getByRole<HTMLInputElement>('slider', { name: 'Time' }).value).toBe('600');
  expect(time()).toMatch(/^t = 1\.200 s \//);
});

it('drops a check whose A goes before it finishes', async () => {
  const waiting: (() => void)[] = [];
  render(<App scenario={SHORT} nextChunk={(next) => waiting.push(next)} />);
  await screen.findByRole('button', { name: 'Run to end' });
  fireEvent.change(screen.getByLabelText('Recording file'), { target: { files: [logFile(new Uint8Array(plain), 'a.dlog')] } });
  await screen.findByRole('heading', { name: 'a.dlog' });
  fireEvent.click(button('Check replay'));
  await waitFor(() => expect(waiting).toHaveLength(1));
  fireEvent.click(button('Close replay'));
  while (waiting.length > 0) act(() => waiting.shift()!());
  expect(status()).not.toMatch('Replay check');
});

it('reads a log with a sequence gap as incomplete after the last whole tick before it', async () => {
  await play(rewrite(plain, ({ type, payload }) => (type === MESSAGE_TYPE_SENSOR_FRAME && tickOf(payload) === 500 ? null : payload)));
  fireEvent.click(button('Check replay'));
  await waitFor(() => expect(status()).toMatch(/Replay check: incomplete after tick 499, same core/));
});

it('still reads an exact match when the first LOG_START is damaged', async () => {
  const damaged = plain.slice();
  damaged[FRAME_HEADER_SIZE + 8]! ^= 0xff;
  await play(damaged);
  expect(status()).toMatch(/failed the CRC/);
  fireEvent.click(button('Check replay'));
  await waitFor(() => expect(status()).toMatch('Replay check: exact match, same core.'));
});

it('plays and compares a log under another contract, lists what it lacks and adds, and refuses its check', async () => {
  await play(underContract(plain, (text) => text.replace('"mag_ut"', '"mag_nt"')));
  expect(status()).toMatch('fields this page reads that the log lacks: SensorFrame.mag_ut');
  expect(status()).toMatch('fields the log adds, which this page does not read: SensorFrame.mag_nt');

  fireEvent.change(screen.getByLabelText('Comparison file'), { target: { files: [logFile(new Uint8Array(plain), 'b.dlog')] } });
  await waitFor(() => expect(status()).toMatch('Comparing with B, b.dlog'));
  fireEvent.click(screen.getByRole('tab', { name: 'Compare' }));
  expect(screen.getByText(/Only B has .*sensors\.mag_ut\.x/)).toBeTruthy();

  fireEvent.click(button('Check replay'));
  await waitFor(() => expect(status()).toMatch(/Replay check refused: .*SENSOR_FRAME.*mag_ut/));
});

it('draws the replay as B with two estimate tracks, and lists the truth as A’s only', async () => {
  await play(placed);
  fireEvent.click(button('Compare'));
  await waitFor(() => expect(status()).toMatch('Comparing with B, the replay through this core'));
  expect(status()).toMatch('Replay check: exact match, same core.');
  const views = within(screen.getByRole('region', { name: 'Views' }));
  expect(await views.findByText('A: estimated track')).toBeTruthy();
  expect(views.getByText('B: estimated track, the replay through this core')).toBeTruthy();

  fireEvent.click(screen.getByRole('tab', { name: 'Compare' }));
  expect(screen.getByText(/Only A has .*truth\.position_m\.x/)).toBeTruthy();
  const fields = within(screen.getByRole('table', { name: /B against A/ }))
    .getAllByRole('row')
    .map((row) => row.querySelector('th')!.textContent);
  expect(fields.filter((field) => field!.startsWith('truth.'))).toEqual([]);
});

// Roll rate kp from the scenario's 0.06 to 0.09, after the run.
function retuneRollKp() {
  const kp = within(screen.getByRole('group', { name: 'Roll rate PID gains' })).getByLabelText<HTMLInputElement>(/^kp /);
  fireEvent.change(kp, { target: { value: '0.09' } });
  fireEvent.keyDown(kp, { key: 'Enter' });
}

const differing = () => Number(/(\d+) of \d+ fields differ/.exec(screen.getByText(/fields differ/).textContent!)![1]);

it('draws the replay with a pinned gain over A, diverging', async () => {
  await flyToEnd();
  retuneRollKp();
  pickB('pinned');
  fireEvent.click(button('Compare'));
  await waitFor(() => expect(status()).toMatch('Comparing with B, the replay with roll rate kp = 0.09 s/rad'));
  expect(document.querySelectorAll('path.run-b').length).toBeGreaterThan(0);
  fireEvent.click(screen.getByRole('tab', { name: 'Compare' }));
  expect(differing()).toBeGreaterThan(0);
});

it('flies the scenario again with the pinned gain and draws it over A', async () => {
  await flyToEnd();
  retuneRollKp();
  pickB('rerun');
  fireEvent.click(button('Compare'));
  await waitFor(() => expect(status()).toMatch('Comparing with B, a re-run with roll rate kp = 0.09 s/rad'));
  expect(document.querySelectorAll('path.run-b').length).toBeGreaterThan(0);
  fireEvent.click(screen.getByRole('tab', { name: 'Compare' }));
  // Flown, not replayed: its truth is its own, and departs from A's.
  const truth = within(screen.getByRole('table', { name: /B against A/ }))
    .getAllByRole('row')
    .filter((row) => row.querySelector('th')?.textContent?.startsWith('truth.attitude'));
  expect(truth.length).toBeGreaterThan(0);
  expect(truth.some((row) => row.querySelector('td:last-child')?.textContent !== 'none')).toBe(true);
});

it('flies what Tuning shows from the start, though it is the scenario’s gains A was retuned from', async () => {
  render(<App scenario={SHORT} />);
  await screen.findByRole('button', { name: 'Run to end' });
  retuneRollKp();
  fireEvent.click(button('Run to end'));
  fireEvent.click(button('Scenario gains'));
  for (const [kind, name] of [
    ['pinned', 'the replay'],
    ['rerun', 'a re-run'],
  ] as const) {
    pickB(kind);
    fireEvent.click(button('Compare'));
    await waitFor(() => expect(status()).toMatch(`Comparing with B, ${name} with roll rate kp = 0.06 s/rad`));
    fireEvent.click(screen.getByRole('tab', { name: 'Compare' }));
    expect(differing()).toBeGreaterThan(0);
  }
});

it('stops a generated B when a file B is picked meanwhile', async () => {
  const waiting: (() => void)[] = [];
  await flyToEnd(SHORT, (next) => waiting.push(next));
  retuneRollKp();
  pickB('pinned');
  fireEvent.click(button('Compare'));
  await waitFor(() => expect(waiting).toHaveLength(1));
  fireEvent.change(screen.getByLabelText('Comparison file'), { target: { files: [logFile(new Uint8Array(plain), 'b.dlog')] } });
  await waitFor(() => expect(status()).toMatch('Comparing with B, b.dlog'));
  while (waiting.length > 0) act(() => waiting.shift()!());
  expect(status()).toMatch('Comparing with B, b.dlog');
});

it('clears a generated B with its A', async () => {
  await flyToEnd();
  fireEvent.change(screen.getByLabelText('Recording file'), { target: { files: [logFile(new Uint8Array(plain), 'x.dlog')] } });
  await screen.findByRole('heading', { name: 'x.dlog' });
  fireEvent.click(button('Compare'));
  await waitFor(() => expect(status()).toMatch('Comparing with B, the replay through this core'));
  fireEvent.click(button('Close replay'));
  expect(status()).not.toMatch('Comparing with B');
  expect(document.querySelectorAll('path.run-b')).toHaveLength(0);
});

it('yields to the page between chunks, its progress advancing', async () => {
  const waiting: (() => void)[] = [];
  await flyToEnd({ ...SHORT, durationS: 4 }, (next) => waiting.push(next));
  fireEvent.click(button('Check replay'));
  await waitFor(() => expect(waiting).toHaveLength(1));
  expect(status()).toMatch('Checking the replay through this core: 0 of 2001 ticks…');

  act(() => waiting.shift()!());
  expect(status()).toMatch('1000 of 2001 ticks…');
  fireEvent.click(screen.getByRole('tab', { name: '3D' }));
  expect(screen.getByRole('tab', { name: '3D' }).getAttribute('aria-selected')).toBe('true');
  act(() => waiting.shift()!());
  expect(status()).toMatch('2000 of 2001 ticks…');
  act(() => waiting.shift()!());
  expect(status()).toMatch('Replay check: exact match, same core. 2001 ticks compared.');
  expect(waiting).toHaveLength(0);
});

it('leaves the live sim as it is: a run checked midway flies on as one never checked', async () => {
  const saved: Blob[] = [];
  vi.spyOn(URL, 'createObjectURL').mockImplementation((blob) => {
    saved.push(blob as Blob);
    return `blob:${saved.length}`;
  });
  vi.spyOn(URL, 'revokeObjectURL').mockImplementation(() => {});
  vi.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(() => {});
  const flownLog = async (checked: boolean) => {
    render(<App scenario={SHORT} />);
    await screen.findByRole('button', { name: 'Run to end' });
    frames.frame(0);
    frames.frame(600);
    expect(time()).not.toMatch(/^t = 0\.000 s/);
    if (checked) {
      fireEvent.change(screen.getByLabelText('Recording file'), { target: { files: [logFile(new Uint8Array(plain), 'a.dlog')] } });
      await screen.findByRole('heading', { name: 'a.dlog' });
      fireEvent.click(button('Check replay'));
      await waitFor(() => expect(status()).toMatch('exact match'));
      fireEvent.click(button('Close replay'));
    }
    fireEvent.click(button('Run to end'));
    fireEvent.click(button('Export log'));
    const bytes = new Uint8Array(await saved.at(-1)!.arrayBuffer());
    cleanup();
    return bytes;
  };
  const [checked, unchecked] = [await flownLog(true), await flownLog(false)];
  // Compared whole, without a diff of a few hundred kB.
  expect(Buffer.compare(checked, unchecked)).toBe(0);
});
