import type { Transport } from '@dronelab/telemetry';

import { requestBoardPort, WebSerialTransport } from '../transport/webSerial';

// Where the Hardware view gets its link to a board, so that a test or the dev server can give it a
// board of its own.
export interface BoardOpener {
  // Why this page cannot reach a board; undefined when it can.
  unavailable: string | undefined;
  // Undefined when no port was picked. Called from the click itself: the port picker needs the
  // user's gesture.
  open(): Promise<Transport | undefined>;
}

export const NEEDS_WEB_SERIAL =
  'The Hardware view needs Web Serial, which this browser does not offer: open DroneLab in Chrome or Edge on a desktop, over https or on localhost.';

export function webSerialOpener(nav: Navigator): BoardOpener {
  // Web Serial is offered only in a secure context, so an insecure one lands here too.
  if (!('serial' in nav)) return { unavailable: NEEDS_WEB_SERIAL, open: () => Promise.reject(new Error(NEEDS_WEB_SERIAL)) };
  // A port opens only once the last transport on it has closed it.
  let released: Promise<void> = Promise.resolve();
  return {
    unavailable: undefined,
    open: async () => {
      let port: SerialPort;
      try {
        port = await requestBoardPort(nav.serial);
      } catch (error) {
        if (error instanceof DOMException && error.name === 'NotFoundError') return undefined;
        throw error;
      }
      await released;
      const transport = await WebSerialTransport.open(port);
      released = transport.closed;
      return transport;
    },
  };
}

export function pageOpener(): BoardOpener {
  // A FakeBoard in the page, or with ?fake-board=hil a FakeHilBoard, for working on the views without
  // a board; never in a build.
  const fake = new URLSearchParams(location.search).get('fake-board');
  if (import.meta.env.DEV && fake !== null) {
    return { unavailable: undefined, open: () => import('./fakeBoard').then((boards) => (fake === 'hil' ? boards.openFakeHilBoard() : boards.openFakeBoard())) };
  }
  return webSerialOpener(navigator);
}
