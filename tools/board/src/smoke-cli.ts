import { writeFileSync } from 'node:fs';
import { parseArgs, styleText } from 'node:util';

import { systemClock, type DeviceSession } from '@dronelab/telemetry';

import { builtFirmwareId, findPort } from './board';
import { smoke } from './smoke';
import { LINK_BAUD, NodeSerialTransport } from './transport/nodeSerial';

export async function main(args: string[]): Promise<number> {
  const { values } = parseArgs({
    args,
    options: { port: { type: 'string' }, servo: { type: 'boolean' }, window: { type: 'string' }, save: { type: 'string' } },
  });
  const windowS = values.window === undefined ? undefined : Number(values.window);
  if (windowS !== undefined && !(windowS > 0)) throw new Error(`--window takes seconds, not "${values.window}"`);
  const path = values.port ?? (await findPort());
  const firmwareId = builtFirmwareId('firmware_id.txt');
  console.log(`${path} at ${LINK_BAUD} baud${values.servo ? ', sweeping the servo: watch it' : ''}`);
  const transport = await NodeSerialTransport.open(path, LINK_BAUD);
  let session: DeviceSession | undefined;
  const checks = await smoke(transport, {
    clock: systemClock,
    wait: (ms) => new Promise((resolve) => setTimeout(resolve, ms)),
    firmwareId,
    servo: values.servo,
    progress: (step) => console.log(styleText('dim', `… ${step}`)),
    windowMs: windowS === undefined ? undefined : windowS * 1000,
    onSession: (opened) => void (session = opened),
  });
  for (const { name, ok, detail } of checks) console.log(`${ok ? styleText('green', '✓') : styleText('red', '✗')} ${name.padEnd(24)} ${detail}`);
  const saved = session?.sessions().at(-1);
  if (values.save !== undefined && saved) {
    writeFileSync(values.save, saved.bytes);
    console.log(`saved the board's session 0x${saved.sessionId.toString(16).padStart(8, '0')}, ${saved.bytes.length} bytes, to ${values.save}`);
  }
  return checks.every(({ ok }) => ok) ? 0 : 1;
}
