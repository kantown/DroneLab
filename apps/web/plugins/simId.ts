import { createHash } from 'node:crypto';
import { readdirSync, readFileSync } from 'node:fs';
import { join, relative, sep } from 'node:path';

import type { Plugin } from 'vite';

import { SIM_ID_DEFINE } from '../src/simId.ts';

// What a sim run is made of: a change here changes the run, and so its session (docs/milestones/m5.md,
// LogStart).
export const SIM_SOURCES = ['packages/physics/src', 'packages/sim-sensors/src', 'packages/scenarios/src'];

const sha256 = (bytes: Buffer | string) => createHash('sha256').update(bytes);

// A dot file, or one in a dot directory: an editor's swap file or the system's, which no build reads.
const hidden = (parts: readonly string[]) => parts.some((part) => part.startsWith('.'));

// Relative to root, with forward slashes on every system; hidden files left out.
function sourceFiles(root: string, dir: string): string[] {
  return readdirSync(join(root, dir), { recursive: true, withFileTypes: true })
    .filter((entry) => entry.isFile())
    .map((entry) => relative(root, join(entry.parentPath, entry.name)).split(sep).join('/'))
    .filter((path) => !hidden(path.split('/')));
}

const FILE_EVENTS = new Set(['add', 'change', 'unlink']);

// The first 32 bits of the SHA-256 of the sorted `<path> <sha256-hex>` lines of the sources.
export function simId(root: string, dirs: readonly string[] = SIM_SOURCES): number {
  const lines = dirs
    .flatMap((dir) => sourceFiles(root, dir))
    .map((path) => `${path} ${sha256(readFileSync(join(root, path))).digest('hex')}\n`)
    .sort();
  return sha256(lines.join('')).digest().readUInt32BE(0);
}

// Defines the sim id for the page. A define is fixed when the server starts, so a change to a
// file the id counts restarts it, and nothing else does: a restart reloads the page, which loses its run.
export function simIdPlugin(root: string, dirs: readonly string[] = SIM_SOURCES): Plugin {
  const watched = dirs.map((dir) => join(root, dir));
  return {
    name: 'dronelab-sim-id',
    config: () => ({ define: { [SIM_ID_DEFINE]: String(simId(root, dirs)) } }),
    configureServer(server) {
      server.watcher.add(watched);
      server.watcher.on('all', (event, path) => {
        const dir = watched.find((source) => path.startsWith(source + sep));
        if (dir && FILE_EVENTS.has(event) && !hidden(relative(dir, path).split(sep))) void server.restart();
      });
    },
  };
}
