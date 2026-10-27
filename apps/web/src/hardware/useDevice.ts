import { DeviceSession, systemClock, type DeviceClock } from '@dronelab/telemetry';
import { useCallback, useEffect, useMemo, useReducer, useRef, useState, useSyncExternalStore } from 'react';

import type { BoardOpener } from './opener';

export interface Device {
  unavailable: string | undefined;
  // Kept after it closes, so that its sessions can still be saved.
  session: DeviceSession | undefined;
  clock: DeviceClock;
  connecting: boolean;
  error: string | undefined;
  connect(): void;
  disconnect(): void;
}

// Changes only on connect and disconnect, so the page around the board does not render with it.
export function useDevice(opener: BoardOpener, clock: DeviceClock = systemClock): Device {
  const [session, setSession] = useState<DeviceSession>();
  const [connecting, setConnecting] = useState(false);
  const [error, setError] = useState<string>();
  const current = useRef<DeviceSession | undefined>(undefined);

  useEffect(() => () => current.current?.close(), []);

  const connect = useCallback(() => {
    setConnecting(true);
    setError(undefined);
    opener
      .open()
      .then(
        (transport) => {
          if (!transport) return;
          current.current?.close();
          const next = new DeviceSession(transport, { clock });
          next.start();
          current.current = next;
          setSession(next);
        },
        (reason: unknown) => setError(reason instanceof Error ? reason.message : String(reason)),
      )
      .finally(() => setConnecting(false));
  }, [opener, clock]);

  const disconnect = useCallback(() => current.current?.close(), []);

  const unavailable = opener.unavailable;
  return useMemo(() => ({ unavailable, session, clock, connecting, error, connect, disconnect }), [unavailable, session, clock, connecting, error, connect, disconnect]);
}

// Open, whatever the link's state: a lost link may come back, and STOP ALL must still be there.
export function useConnected(session: DeviceSession | undefined): boolean {
  const subscribe = useCallback((changed: () => void) => session?.subscribe(changed) ?? (() => {}), [session]);
  return useSyncExternalStore(subscribe, () => session !== undefined && session.linkState !== 'closed');
}

export type Schedule = (render: () => void) => () => void;

const nextFrame: Schedule = (render) => {
  const id = requestAnimationFrame(render);
  return () => cancelAnimationFrame(id);
};

export interface LinkRates {
  inHz: number;
  outHz: number;
}

export interface SessionView {
  lastFrameAgeMs: number | undefined;
  // Over the last second; undefined until a second has passed.
  rates: LinkRates | undefined;
}

const RATE_WINDOW_MS = 1000;

// Renders the caller once per `schedule` however many changes the session has had, as an IMU at
// 500 Hz would otherwise render it 500 times a second.
export function useSessionView(session: DeviceSession, clock: DeviceClock, schedule: Schedule = nextFrame): SessionView {
  const [, render] = useReducer((n: number) => n + 1, 0);
  const seen = useRef<{ lastFrameMs?: number; rates?: LinkRates }>({});

  useEffect(() => {
    seen.current = {};
    let pending = false;
    let cancel: (() => void) | undefined;
    const changed = () => {
      if (pending) return;
      pending = true;
      cancel = schedule(() => {
        pending = false;
        render();
      });
    };
    let received = session.framesReceived;
    let last = { atMs: clock.now(), sent: session.framesSent, received };
    const stops = [
      session.subscribe(() => {
        if (session.framesReceived !== received) {
          received = session.framesReceived;
          seen.current.lastFrameMs = clock.now();
        }
        changed();
      }),
      clock.every(RATE_WINDOW_MS, () => {
        const atMs = clock.now();
        const s = (atMs - last.atMs) / 1000;
        seen.current.rates = { inHz: (session.framesReceived - last.received) / s, outHz: (session.framesSent - last.sent) / s };
        last = { atMs, sent: session.framesSent, received: session.framesReceived };
        changed();
      }),
    ];
    return () => {
      for (const stop of stops) stop();
      cancel?.();
    };
  }, [session, clock, schedule]);

  const { lastFrameMs, rates } = seen.current;
  return { lastFrameAgeMs: lastFrameMs === undefined ? undefined : clock.now() - lastFrameMs, rates };
}
