// `pnpm board:flash [--hil] [volume]`: programs the Nucleo through its ST-Link's drive, with the
// diagnostics image or, with --hil, the HIL one. The ST-Link programs any .bin copied onto it, drops off
// the bus and comes back, and leaves FAIL.TXT when programming failed.
import { existsSync, readFileSync, writeFileSync } from 'node:fs';
import { join, resolve } from 'node:path';
import { setTimeout as sleep } from 'node:timers/promises';
import { parseArgs } from 'node:util';

const BUILD = resolve(import.meta.dirname, '../../../firmware/stm32/build/f411');
const DEFAULT_VOLUME = '/Volumes/NODE_F411RE';
const POLL_MS = 200;
const GONE_MS = 15_000;
const BACK_MS = 30_000;

async function until(condition: () => boolean, timeoutMs: number): Promise<boolean> {
  for (let waited = 0; waited < timeoutMs; waited += POLL_MS) {
    if (condition()) return true;
    await sleep(POLL_MS);
  }
  return condition();
}

function fail(message: string): never {
  console.error(`board:flash: ${message}`);
  process.exit(1);
}

const { values, positionals } = parseArgs({ options: { hil: { type: 'boolean' } }, allowPositionals: true });
const name = values.hil ? 'hil.bin' : 'diag.bin';
const image = join(BUILD, name);
const volume = positionals[0] ?? DEFAULT_VOLUME;
if (!existsSync(image)) fail(`no firmware at ${image}: run pnpm fw`);
if (!existsSync(volume)) fail(`no ST-Link drive at ${volume}: plug the Nucleo in, or pass the drive's path`);

// Written as plain bytes: a copy that carries macOS's extended attributes leaves a ._<name> beside
// it, which the ST-Link tries to program too and fails on.
writeFileSync(join(volume, name), readFileSync(image), { flush: true });
console.log(`board:flash: ${image} → ${volume}`);

if (!(await until(() => !existsSync(volume), GONE_MS))) fail(`${volume} did not drop off after the copy: was it an ST-Link drive?`);
if (!(await until(() => existsSync(volume), BACK_MS))) fail(`${volume} did not come back after programming`);
const report = join(volume, 'FAIL.TXT');
if (existsSync(report)) fail(`the ST-Link failed to program the board: ${readFileSync(report, 'utf8').trim()}`);
console.log('board:flash: programmed');
