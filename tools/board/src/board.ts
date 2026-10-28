import { createHash } from 'node:crypto';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';

import { SerialPort } from 'serialport';

const ST_VENDOR_ID = '0483';

// As core_id.cmake makes it from the build's id text: the first 32 bits of its SHA-256. Undefined
// without a build.
export function builtFirmwareId(idText: 'firmware_id.txt' | 'hil_firmware_id.txt'): number | undefined {
  let text: Buffer;
  try {
    text = readFileSync(fileURLToPath(new URL(`../../../firmware/stm32/build/f411/${idText}`, import.meta.url)));
  } catch {
    return undefined;
  }
  return Number.parseInt(createHash('sha256').update(text).digest('hex').slice(0, 8), 16);
}

// macOS lists the ST-Link as /dev/tty.usbmodem*; the cu device opens without waiting for carrier.
export async function findPort(): Promise<string> {
  const ports = (await SerialPort.list()).filter(({ vendorId }) => vendorId?.toLowerCase() === ST_VENDOR_ID);
  if (ports.length === 0) throw new Error('no ST-Link serial port: plug the board in, or name the port with --port');
  if (ports.length > 1) throw new Error(`several ST-Link ports (${ports.map(({ path }) => path).join(', ')}): name one with --port`);
  return ports[0]!.path.replace(/^\/dev\/tty\./, '/dev/cu.');
}
