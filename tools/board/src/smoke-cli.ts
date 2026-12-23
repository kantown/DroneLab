import { mkdirSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { parseArgs, styleText } from 'node:util';

import { systemClock, type DeviceSession } from '@dronelab/telemetry';

import { builtFirmwareId, findPort } from './board';
import { smoke } from './smoke';
import { LINK_BAUD, NodeSerialTransport } from './transport/nodeSerial';

// `pnpm board:smoke [--port <path>] [--servo] [--window <s>] [--save <dir>]`
export async function main(args: string[]): Promise<number> {
  const { values } = parseArgs({
    args,
    options: { port: { type: 'string' }, servo: { type: 'boolean' }, window: { type: 'string' }, save: { type: 'string' } },
  });
  const windowS = values.window === undefined ? undefined : Number(values.window);
  if (windowS !== undefined && !(windowS > 0)) throw new Error(`--window takes seconds, not "${values.window}"`);
  // Before the run, so that a path that cannot be written does not cost the session.
  if (values.save !== undefined) mkdirSync(values.save, { recursive: true });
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
  if (values.save !== undefined) {
    // After a restart, the session it ended too: its last frames may show why.
    for (const { sessionId, bytes } of session?.sessions() ?? []) {
      const file = join(values.save, `smoke-${sessionId.toString(16).padStart(8, '0')}.dlog`);
      writeFileSync(file, bytes);
      console.log(`saved ${bytes.length} bytes to ${file}`);
    }
  }
  return checks.every(({ ok }) => ok) ? 0 : 1;
}
