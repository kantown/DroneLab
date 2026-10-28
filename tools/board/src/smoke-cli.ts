import { parseArgs, styleText } from 'node:util';

import { systemClock } from '@dronelab/telemetry';

import { builtFirmwareId, findPort } from './board';
import { smoke } from './smoke';
import { LINK_BAUD, NodeSerialTransport } from './transport/nodeSerial';

export async function main(args: string[]): Promise<number> {
  const { values } = parseArgs({ args, options: { port: { type: 'string' }, servo: { type: 'boolean' } } });
  const path = values.port ?? (await findPort());
  const firmwareId = builtFirmwareId('firmware_id.txt');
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
