import { createHash } from 'node:crypto';
import { mkdirSync, mkdtempSync, renameSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { dirname, join } from 'node:path';

import { afterEach, beforeEach, expect, it, vi } from 'vitest';

import { SIM_SOURCES, simId, simIdPlugin } from '../plugins/simId';
import { SIM_ID_DEFINE } from '../src/simId';

let root: string;

const write = (path: string, text: string) => {
  mkdirSync(dirname(join(root, path)), { recursive: true });
  writeFileSync(join(root, path), text);
};

beforeEach(() => {
  root = mkdtempSync(join(tmpdir(), 'sim-id-'));
  write('packages/physics/src/quad.ts', 'export const g = 9.81;\n');
  write('packages/physics/src/geo/wgs84.ts', 'export const a = 6378137;\n');
  write('packages/sim-sensors/src/imu.ts', 'export const imu = 1;\n');
  write('packages/scenarios/src/quad.ts', 'export const run = 2;\n');
  write('packages/physics/test/quad.test.ts', 'it.todo("x");\n');
  write('packages/telemetry/src/link.ts', 'export const link = 3;\n');
  write('packages/physics/package.json', '{}\n');
  write('apps/web/src/App.tsx', 'export {};\n');
});

afterEach(() => {
  rmSync(root, { recursive: true, force: true });
});

it('is the first 32 bits of the SHA-256 of the sorted lines naming each source and its SHA-256', () => {
  const hex = (text: string) => createHash('sha256').update(text).digest('hex');
  const lines = [
    `packages/physics/src/geo/wgs84.ts ${hex('export const a = 6378137;\n')}\n`,
    `packages/physics/src/quad.ts ${hex('export const g = 9.81;\n')}\n`,
    `packages/scenarios/src/quad.ts ${hex('export const run = 2;\n')}\n`,
    `packages/sim-sensors/src/imu.ts ${hex('export const imu = 1;\n')}\n`,
  ];
  expect(simId(root)).toBe(createHash('sha256').update(lines.join('')).digest().readUInt32BE(0));
  expect(SIM_SOURCES).toEqual(['packages/physics/src', 'packages/sim-sensors/src', 'packages/scenarios/src']);
});

it.each([
  ['a physics source', 'packages/physics/src/quad.ts'],
  ['a nested physics source', 'packages/physics/src/geo/wgs84.ts'],
  ['a sim-sensors source', 'packages/sim-sensors/src/imu.ts'],
  ['a scenarios source', 'packages/scenarios/src/quad.ts'],
])('changes with %s', (_, path) => {
  const before = simId(root);
  write(path, '// one more line\n');
  expect(simId(root)).not.toBe(before);
});

it('changes with a new source and with a renamed one', () => {
  const before = simId(root);
  write('packages/scenarios/src/wind.ts', 'export const wind = 0;\n');
  const added = simId(root);
  expect(added).not.toBe(before);
  renameSync(join(root, 'packages/scenarios/src/wind.ts'), join(root, 'packages/scenarios/src/gust.ts'));
  expect(simId(root)).not.toBe(added);
});

it.each([
  ['a test', 'packages/physics/test/quad.test.ts'],
  ['another package', 'packages/telemetry/src/link.ts'],
  ['a package manifest', 'packages/physics/package.json'],
  ['the page', 'apps/web/src/App.tsx'],
  ['a dot file among the sources', 'packages/physics/src/.DS_Store'],
  ['a file in a dot directory among the sources', 'packages/physics/src/.cache/x'],
])('stays the same with a change to %s', (_, path) => {
  const before = simId(root);
  write(path, 'changed\n');
  expect(simId(root)).toBe(before);
});

interface FakeServer {
  watched: string[];
  changed?: (event: string, path: string) => void;
  restart: ReturnType<typeof vi.fn>;
}

function serve(plugin: ReturnType<typeof simIdPlugin>): FakeServer {
  const server: FakeServer = { watched: [], restart: vi.fn(async () => {}) };
  const hook = plugin.configureServer as (server: unknown) => void;
  hook({
    watcher: {
      add: (paths: string[]) => server.watched.push(...paths),
      on: (event: string, listener: FakeServer['changed']) => {
        if (event === 'all') server.changed = listener;
      },
    },
    restart: server.restart,
  });
  return server;
}

it('defines the id for the page', () => {
  const config = simIdPlugin(root).config as () => { define: Record<string, string> };
  expect(config()).toEqual({ define: { [SIM_ID_DEFINE]: String(simId(root)) } });
  write('packages/physics/src/quad.ts', 'export const g = 9.80665;\n');
  expect(config().define[SIM_ID_DEFINE]).toBe(String(simId(root)));
});

it('restarts the dev server on a change to a source, and only to a source', () => {
  const server = serve(simIdPlugin(root));
  expect(server.watched).toEqual(SIM_SOURCES.map((dir) => join(root, dir)));

  server.changed?.('change', join(root, 'packages/telemetry/src/link.ts'));
  server.changed?.('change', join(root, 'packages/physics/test/quad.test.ts'));
  // A sibling whose name starts with a source directory's.
  server.changed?.('change', join(root, 'packages/physics/src-old/quad.ts'));
  expect(server.restart).not.toHaveBeenCalled();

  server.changed?.('change', join(root, 'packages/physics/src/quad.ts'));
  expect(server.restart).toHaveBeenCalledTimes(1);
  server.changed?.('add', join(root, 'packages/scenarios/src/wind.ts'));
  expect(server.restart).toHaveBeenCalledTimes(2);
});

it('restarts it for no file the id leaves out, nor for a directory', () => {
  const server = serve(simIdPlugin(root));
  for (const path of [
    'packages/physics/src/.quad.ts.swp',
    'packages/physics/src/.DS_Store',
    'packages/physics/src/geo/.wgs84.ts.swp',
    'packages/scenarios/src/.cache/x.ts',
    'packages/scenarios/src/missions/.cache/x.ts',
  ]) {
    server.changed?.('add', join(root, path));
    server.changed?.('change', join(root, path));
    server.changed?.('unlink', join(root, path));
  }
  server.changed?.('addDir', join(root, 'packages/physics/src/wind'));
  server.changed?.('unlinkDir', join(root, 'packages/physics/src/wind'));
  expect(server.restart).not.toHaveBeenCalled();

  server.changed?.('unlink', join(root, 'packages/sim-sensors/src/imu.ts'));
  expect(server.restart).toHaveBeenCalledTimes(1);
});
