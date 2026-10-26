import { createHash } from 'node:crypto';
import { readdir, readFile } from 'node:fs/promises';
import { expect, it } from 'vitest';

import { CORE_PLATFORM_WASM, createFlightCore } from '../src/index';

const CORE = new URL('../../../firmware/flight-core/', import.meta.url);
// What firmware/flight-core/cmake/core_id.cmake hashed when the module was built.
const text = await readFile(new URL('../wasm/core_id.txt', import.meta.url), 'utf8');
const core = await createFlightCore(await readFile(new URL('../wasm/flight_core.wasm', import.meta.url)));

const sha256 = (data: string | Uint8Array) => createHash('sha256').update(data).digest('hex');
const first32 = (hex: string) => Number.parseInt(hex.slice(0, 8), 16);

async function filesUnder(dir: string): Promise<string[]> {
  const entries = await readdir(new URL(dir, CORE), { withFileTypes: true });
  const nested = await Promise.all(entries.map((e) => (e.isDirectory() ? filesUnder(`${dir}${e.name}/`) : [`${dir}${e.name}`])));
  return nested.flat();
}

const library = [...(await filesUnder('include/')), ...(await filesUnder('src/'))].sort();
const sourceLines = (await Promise.all(library.map(async (path) => `${path} ${sha256(await readFile(new URL(path, CORE)))}\n`))).join('');

it('was built from the library sources on disk, one line each sorted by path, so a stale build fails', () => {
  expect(text.startsWith(sourceLines)).toBe(true);
  const [flags = '', ...rest] = text.slice(sourceLines.length).split('\n');
  // The build type's optimisation and the library's own options, as the compiler gets them.
  expect(flags).toMatch(/^flags .*-O3 .*-ffp-contract=off/);
  expect(rest.join('\n')).toMatch(/^compiler \S+ \S+\nemscripten \S+\n$/);
});

it('names its core by the first 32 bits of the SHA-256 of that text, and its sources by those of the source lines alone', () => {
  expect(core.coreId).toBe(first32(sha256(text)));
  expect(core.sourceId).toBe(first32(sha256(sourceLines)));
  expect(core.coreId).not.toBe(core.sourceId);
});

it("is WASM in the page's build", () => {
  expect(core.platform).toBe(CORE_PLATFORM_WASM);
});
