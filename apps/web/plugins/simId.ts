import { createHash } from 'node:crypto';
import { readdirSync, readFileSync } from 'node:fs';
import { join, relative, sep } from 'node:path';

import type { Plugin } from 'vite';

// What a sim run is made of: a change here changes the run, and so its session (docs/milestones/m5.md,
// LogStart).
export const SIM_SOURCES = ['packages/physics/src', 'packages/sim-sensors/src', 'packages/scenarios/src'];

const sha256 = (bytes: Buffer | string) => createHash('sha256').update(bytes);

// Relative to root, with forward slashes on every system; dot files and dot directories left out.
function sourceFiles(root: string, dir: string): string[] {
  return readdirSync(join(root, dir), { recursive: true, withFileTypes: true })
    .filter((entry) => entry.isFile())
    .map((entry) => relative(root, join(entry.parentPath, entry.name)).split(sep).join('/'))
    .filter((path) => !path.split('/').some((part) => part.startsWith('.')));
}

// The first 32 bits of the SHA-256 of the sorted `<path> <sha256-hex>` lines of the sources.
export function simId(root: string, dirs: readonly string[] = SIM_SOURCES): number {
  const lines = dirs
    .flatMap((dir) => sourceFiles(root, dir))
    .map((path) => `${path} ${sha256(readFileSync(join(root, path))).digest('hex')}\n`)
    .sort();
  return sha256(lines.join('')).digest().readUInt32BE(0);
}

// Defines __DRONELAB_SIM_ID__ for the page. A define is fixed when the server starts, so a change to a
// source restarts it.
export function simIdPlugin(root: string, dirs: readonly string[] = SIM_SOURCES): Plugin {
  const watched = dirs.map((dir) => join(root, dir));
  return {
    name: 'dronelab-sim-id',
    config: () => ({ define: { __DRONELAB_SIM_ID__: String(simId(root, dirs)) } }),
    configureServer(server) {
      server.watcher.add(watched);
      server.watcher.on('all', (_event, path) => {
        if (watched.some((dir) => path.startsWith(dir + sep))) void server.restart();
      });
    },
  };
}
