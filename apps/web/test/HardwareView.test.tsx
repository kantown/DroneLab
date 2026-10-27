// @vitest-environment happy-dom
import {
  decodeMessage,
  FrameParser,
  MESSAGE_TYPE_DISARM,
  MESSAGE_TYPE_HEARTBEAT,
  MESSAGE_TYPE_HEADER_REQUEST,
  MESSAGE_TYPE_IMU_SAMPLE,
  MESSAGE_TYPE_SERVO_SET,
  RESET_CAUSE_PIN,
  type Message,
} from '@dronelab/flight-wasm';
import { emptyReport, FakeBoard, ManualClock, MockTransport, OWN_DESCRIPTION, readLog, type FakeBoardOptions, type Transport } from '@dronelab/telemetry';
import { act, cleanup, fireEvent, render, screen, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { formatSigned } from '../src/chart';
import { ConnectButton, StopAll } from '../src/hardware/HardwareBar';
import { HardwareView } from '../src/hardware/HardwareView';
import { NEEDS_WEB_SERIAL, webSerialOpener, type BoardOpener } from '../src/hardware/opener';
import { clampPulse } from '../src/hardware/readouts';
import { useDevice } from '../src/hardware/useDevice';
import { FakePort } from './serialPort';

afterEach(() => {
  cleanup();
  vi.restoreAllMocks();
});

const atOnce = (run: () => void) => {
  run();
  return () => {};
};

// A new `mount` mounts the view again, as switching to the sim and back does.
function Bench({ opener, clock, mount = 0 }: { opener: BoardOpener; clock: ManualClock; mount?: number }) {
  const device = useDevice(opener, clock);
  return (
    <>
      <ConnectButton device={device} />
      <StopAll device={device} />
      <HardwareView key={mount} device={device} schedule={atOnce} />
    </>
  );
}

// Every message that crosses `transport` towards its far end.
function messagesInto(transport: Transport): Message[] {
  const messages: Message[] = [];
  const parser = new FrameParser();
  transport.listen({
    onBytes: (bytes) => {
      parser.push(bytes);
      for (let result = parser.next(); result; result = parser.next()) {
        if (result.kind === 'frame') messages.push(decodeMessage(result.frame.type, result.frame.payload));
      }
    },
  });
  return messages;
}

const button = (name: string) => screen.getByRole<HTMLButtonElement>('button', { name });
const slider = () => screen.getByRole<HTMLInputElement>('slider', { name: /Pulse/ });
const commands = (sent: Message[]) => sent.filter(({ type }) => type !== MESSAGE_TYPE_HEARTBEAT && type !== MESSAGE_TYPE_HEADER_REQUEST);
const pulses = (sent: Message[]) => sent.flatMap((message) => (message.type === MESSAGE_TYPE_SERVO_SET ? [message.payload.pulseUs] : []));
const readout = (name: string) =>
  within(screen.getByRole('table', { name: 'Last sample' }))
    .getByRole('row', { name: new RegExp(`^${name} `) })
    .querySelector('td')?.textContent;
// Lets the promises in flight settle, as a browser would between events.
const settle = (ms = 0) => act(() => new Promise((resolve) => setTimeout(resolve, ms)));

// A board that has run for 3 s before the page connects to it.
async function connect(options: Omit<FakeBoardOptions, 'clock'> = {}, before?: (board: FakeBoard) => void) {
  const clock = new ManualClock();
  const [host, wire] = MockTransport.pair();
  const board = new FakeBoard(wire, { clock, ...options });
  const sent = messagesInto(wire);
  const received = messagesInto(host);
  clock.advance(3_000);
  before?.(board);
  const opener: BoardOpener = { unavailable: undefined, open: async () => host };
  const { rerender } = render(<Bench opener={opener} clock={clock} />);
  await act(async () => {
    fireEvent.click(button('Connect'));
  });
  const advance = (ms: number) => act(() => clock.advance(ms));
  advance(100);
  let mounts = 0;
  const remount = () => rerender(<Bench opener={opener} clock={clock} mount={++mounts} />);
  return { board, sent, received, advance, remount };
}

describe('the Hardware view', () => {
  it('turns every control read-only on a board of another contract, but STOP ALL', async () => {
    const other = structuredClone(OWN_DESCRIPTION);
    other.enums.LedMode!.LED_MODE_PULSE = 3;
    const { sent, advance } = await connect({ description: JSON.stringify(other) });

    expect(screen.getByText(/^Read-only: /).textContent).toMatch(/^Read-only: the board's contract \w+ is not this page's/);
    const controls = [
      ...['Arm (bench)', 'Disarm', 'Centre', 'Off', 'On', 'Blink', 'Scan I²C'].map(button),
      slider(),
      screen.getByRole<HTMLSelectElement>('combobox', { name: /Stream/ }),
    ];
    expect(controls.filter((control) => !control.disabled)).toEqual([]);
    expect(button('STOP ALL').disabled).toBe(false);

    fireEvent.click(button('STOP ALL'));
    advance(10);
    expect(commands(sent)).toEqual([{ type: MESSAGE_TYPE_DISARM }]);
  });

  it('keeps the servo pulse within 1000 to 2000 µs, and the control off while disarmed', async () => {
    expect([400, 2600, 1e9, Number.NaN, 1234.4].map(clampPulse)).toEqual([1000, 2000, 2000, 1500, 1234]);
    const { sent, advance } = await connect();
    expect(slider().disabled).toBe(true);
    expect(button('Centre').disabled).toBe(true);
    expect(within(screen.getByRole('region', { name: 'Servo' })).getByText(/off while the bench is disarmed/)).toBeTruthy();

    fireEvent.click(button('Arm (bench)'));
    advance(200);
    expect(slider().disabled).toBe(false);
    fireEvent.change(slider(), { target: { value: '1250' } });
    fireEvent.click(button('Centre'));
    advance(200);
    expect(pulses(sent)).toEqual([1250, 1500]);
    expect(screen.getByText('Output: 1500 µs.')).toBeTruthy();

    fireEvent.click(button('STOP ALL'));
    advance(200);
    expect(slider().disabled).toBe(true);
  });

  it('keeps STOP ALL enabled in every state while a board is connected', async () => {
    const { board, advance } = await connect({}, (board) => board.silence(true));
    const stopAll = () => {
      expect(button('STOP ALL').disabled).toBe(false);
    };
    expect(screen.getByText(/The link is waiting for the board/)).toBeTruthy();
    stopAll();

    board.silence(false);
    advance(10_000);
    expect(screen.getByText(/The link is live/)).toBeTruthy();
    stopAll();

    fireEvent.click(button('Arm (bench)'));
    advance(200);
    expect(screen.getByText('BENCH: armed')).toBeTruthy();
    stopAll();
    fireEvent.click(button('STOP ALL'));
    advance(200);
    expect(screen.getByText('DISARMED, by the host')).toBeTruthy();

    board.silence(true);
    advance(1_500);
    expect(screen.getByText(/The link is lost/)).toBeTruthy();
    stopAll();

    board.silence(false);
    board.restart(RESET_CAUSE_PIN);
    advance(200);
    expect(screen.getByText(/The link is live/)).toBeTruthy();
    stopAll();

    fireEvent.click(button('Disconnect'));
    expect(screen.queryByRole('button', { name: 'STOP ALL' })).toBeNull();
  });

  it('shows the gyro in °/s and the accelerometer in g', async () => {
    const { received, advance } = await connect();
    fireEvent.change(screen.getByRole('combobox', { name: /Stream/ }), { target: { value: '100' } });
    advance(500);
    const samples = received.flatMap((message) => (message.type === MESSAGE_TYPE_IMU_SAMPLE ? [message.payload] : []));
    const last = samples.at(-1)!;
    for (const axis of ['x', 'y', 'z'] as const) {
      expect(readout(`gyro ${axis.toUpperCase()}`)).toBe(`${formatSigned((last.gyroRadS[axis] * 180) / Math.PI, 2)} °/s`);
      expect(readout(`acc ${axis.toUpperCase()}`)).toBe(`${formatSigned(last.accelMS2[axis] / 9.80665, 2)} g`);
    }
    expect(readout('acc Z')).toBe('+1.00 g');
  });

  it('saves both sessions after a restart, each a log that reads without faults', async () => {
    const { board, advance } = await connect();
    advance(2_000);
    board.restart(RESET_CAUSE_PIN);
    advance(12_000);

    const files: { name: string; blob: Blob }[] = [];
    vi.spyOn(URL, 'createObjectURL').mockImplementation((blob) => {
      files.push({ name: '', blob: blob as Blob });
      return 'blob:session';
    });
    vi.spyOn(URL, 'revokeObjectURL').mockImplementation(() => {});
    vi.spyOn(HTMLAnchorElement.prototype, 'click').mockImplementation(function (this: HTMLAnchorElement) {
      files.at(-1)!.name = this.download;
    });
    fireEvent.click(button('Save previous session'));
    fireEvent.click(button('Save session'));

    expect(files.map(({ name }) => name)).toEqual([
      expect.stringMatching(/^nucleo-f411re-previous-.+\.dlog$/),
      expect.stringMatching(/^nucleo-f411re-\d{4}-.+\.dlog$/),
    ]);
    const logs = await Promise.all(files.map(async ({ blob }) => readLog(new Uint8Array(await blob.arrayBuffer()))));
    const [joined, rebooted] = logs.map((log) => {
      if (!log.ok) throw new Error(log.reason);
      return log;
    });
    expect(joined!.model.start.sessionId).not.toBe(rebooted!.model.start.sessionId);
    const clean = { ...emptyReport(), frames: expect.any(Number), headers: expect.any(Number) };
    expect(joined!.report).toEqual({ ...clean, midSessionAt: expect.any(Number) });
    expect(rebooted!.report).toEqual(clean);
  });

  it('starts the servo and LED controls afresh after the board restarts', async () => {
    const { board, sent, advance } = await connect();
    fireEvent.click(button('Arm (bench)'));
    advance(200);
    fireEvent.change(slider(), { target: { value: '1800' } });
    fireEvent.click(button('On'));
    advance(200);

    board.restart(RESET_CAUSE_PIN);
    advance(200);
    expect(button('On').getAttribute('aria-pressed')).toBe('false');
    fireEvent.click(button('Arm (bench)'));
    advance(200);
    fireEvent.change(slider(), { target: { value: '1800' } });
    advance(200);
    expect(pulses(sent)).toEqual([1800, 1800]);
    expect(screen.getByText('Output: 1800 µs.')).toBeTruthy();
  });

  it('keeps the time of the last frame when the view mounts again', async () => {
    const { board, advance, remount } = await connect();
    board.silence(true);
    advance(1_500);
    remount();
    const link = within(screen.getByRole('region', { name: 'Link' }));
    expect(link.getByText(/^\d+ ms ago$/).textContent).toBe('1500 ms ago');
  });

  it('shows a sample whose read failed as a dash, not as zero', async () => {
    const { advance } = await connect({ imuDead: true });
    fireEvent.change(screen.getByRole('combobox', { name: /Stream/ }), { target: { value: '100' } });
    advance(500);
    expect(screen.getByText('The last read failed.')).toBeTruthy();
    expect(['gyro X', 'acc Z', 'temperature'].map(readout)).toEqual(['—', '—', '—']);
  });

  it('says what it needs where the browser has no Web Serial', () => {
    expect(webSerialOpener({ serial: {} } as unknown as Navigator).unavailable).toBeUndefined();
    render(<Bench opener={webSerialOpener({} as Navigator)} clock={new ManualClock()} />);
    expect(screen.getByText(NEEDS_WEB_SERIAL)).toBeTruthy();
    expect(NEEDS_WEB_SERIAL).toMatch(/Chrome or Edge on a desktop/);
    expect(button('Connect').disabled).toBe(true);
  });
});

describe('the Web Serial opener', () => {
  it('takes a closed port picker as no port, with no error', async () => {
    const nav = { serial: { requestPort: () => Promise.reject(new DOMException('No port selected by the user.', 'NotFoundError')) } };
    render(<Bench opener={webSerialOpener(nav as unknown as Navigator)} clock={new ManualClock()} />);
    await act(async () => {
      fireEvent.click(button('Connect'));
    });
    await settle();
    expect(screen.getByText('No board connected')).toBeTruthy();
    expect(screen.queryByText(/No port selected/)).toBeNull();
    expect(button('Connect').disabled).toBe(false);
  });

  it('opens the port again only once the last transport has released it', async () => {
    const port = new FakePort();
    const nav = { serial: { requestPort: async () => port } };
    render(<Bench opener={webSerialOpener(nav as unknown as Navigator)} clock={new ManualClock()} />);
    fireEvent.click(button('Connect'));
    await settle();
    // The header request and the first heartbeat are still being written when the port closes.
    fireEvent.click(button('Disconnect'));
    fireEvent.click(button('Connect'));
    await settle(50);
    expect(screen.queryByText(/already open/)).toBeNull();
    expect(button('Disconnect')).toBeTruthy();
    expect(port.isOpen).toBe(true);
  });
});
