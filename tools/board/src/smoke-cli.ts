import { createHash } from 'node:crypto';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { parseArgs, styleText } from 'node:util';

import { systemClock } from '@dronelab/telemetry';
import { SerialPort } from 'serialport';

import { smoke } from './smoke';
import { LINK_BAUD, NodeSerialTransport } from './transport/nodeSerial';

const ST_VENDOR_ID = '0483';
const FIRMWARE_ID_TEXT = fileURLToPath(new URL('../../../firmware/stm32/build/f411/firmware_id.txt', import.meta.url));

// As core_id.cmake makes it: the first 32 bits of the SHA-256 of the text. Undefined without a build.
function builtFirmwareId(): number | undefined {
  let text: Buffer;
  try {
    text = readFileSync(FIRMWARE_ID_TEXT);
  } catch {
    return undefined;
  }
  return Number.parseInt(createHash('sha256').update(text).digest('hex').slice(0, 8), 16);
}

// macOS lists the ST-Link as /dev/tty.usbmodem*; the cu device opens without waiting for carrier.
async function findPort(): Promise<string> {
  const ports = (await SerialPort.list()).filter(({ vendorId }) => vendorId?.toLowerCase() === ST_VENDOR_ID);
  if (ports.length === 0) throw new Error('no ST-Link serial port: plug the board in, or name the port with --port');
  if (ports.length > 1) throw new Error(`several ST-Link ports (${ports.map(({ path }) => path).join(', ')}): name one with --port`);
  return ports[0]!.path.replace(/^\/dev\/tty\./, '/dev/cu.');
}

export async function main(args: string[]): Promise<number> {
  const { values } = parseArgs({ args, options: { port: { type: 'string' }, servo: { type: 'boolean' } } });
  const path = values.port ?? (await findPort());
  const firmwareId = builtFirmwareId();
  console.log(`${path} at ${LINK_BAUD} baud${values.servo ? ', sweeping the servo: watch it' : ''}`);
  const transport = await NodeSerialTransport.open(path, LINK_BAUD);
  const checks = await smoke(transport, {
    clock: systemClock,
    wait: (ms) => new Promise((resolve) => setTimeout(resolve, ms)),
    firmwareId,
    servo: values.servo,
    progress: (step) => console.log(styleText('dim', `… ${step}`)),
  });
  for (const { name, ok, detail } of checks) console.log(`${ok ? styleText('green', '✓') : styleText('red', '✗')} ${name.padEnd(24)} ${detail}`);
  return checks.every(({ ok }) => ok) ? 0 : 1;
}
