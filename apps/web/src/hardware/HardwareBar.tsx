import { useConnected, type Device } from './useDevice';
import './hardware.css';

export type Mode = 'sim' | 'hardware';

const MODES: readonly { id: Mode; label: string }[] = [
  { id: 'sim', label: 'Simulation' },
  { id: 'hardware', label: 'Hardware' },
];

export function ModeSwitch({ mode, onChange }: { mode: Mode; onChange(mode: Mode): void }) {
  return (
    <div className="mode-switch" role="group" aria-label="Mode">
      {MODES.map(({ id, label }) => (
        <button key={id} type="button" aria-pressed={id === mode} onClick={() => onChange(id)}>
          {label}
        </button>
      ))}
    </div>
  );
}

export function ConnectButton({ device }: { device: Device }) {
  const connected = useConnected(device.session);
  if (connected) {
    return (
      <button type="button" className="bar-button" onClick={device.disconnect}>
        Disconnect
      </button>
    );
  }
  return (
    <button type="button" className="bar-button" disabled={device.unavailable !== undefined || device.connecting} onClick={device.connect}>
      {device.connecting ? 'Connecting…' : 'Connect'}
    </button>
  );
}

// In the bar whichever view is shown, and never disabled: it sends DISARM, which a board of any
// contract takes. onStop: what else stops with the board, such as a run on it.
export function StopAll({ device, onStop }: { device: Device; onStop?(): void }) {
  const connected = useConnected(device.session);
  if (!connected) return null;
  return (
    <button
      type="button"
      className="stop-all"
      onClick={() => {
        device.session?.disarm();
        onStop?.();
      }}
    >
      STOP ALL
    </button>
  );
}
