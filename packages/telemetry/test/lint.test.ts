import { readFileSync } from 'node:fs';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';

import { ESLint } from 'eslint';
import { describe, expect, it } from 'vitest';

const root = fileURLToPath(new URL('../../..', import.meta.url));
const eslint = new ESLint({ cwd: root });

const TRANSPORT = 'packages/telemetry/src/transport/probe.ts';
const RESTRICTED = ['no-restricted-imports', '@typescript-eslint/no-restricted-imports'];

async function messages(path: string, code: string) {
  const [result] = await eslint.lintText(code, { filePath: join(root, path) });
  return result!.messages.map(({ ruleId, message }) => ({ ruleId, message }));
}

async function restrictedImports(path: string, source: string) {
  const found = await messages(path, `import x from '${source}';\nexport default x;\n`);
  return found.filter(({ ruleId }) => RESTRICTED.includes(ruleId ?? ''));
}

interface ImportOption {
  paths: { name: string }[];
  patterns: string[];
}

// The option as ESLint resolves it for a headless file, so the cases follow the headless block.
async function headlessOption(): Promise<ImportOption> {
  const config = await eslint.calculateConfigForFile(join(root, 'packages/physics/src/probe.ts'));
  return config.rules['no-restricted-imports'][1];
}

// One module name a gitignore-style pattern matches.
function nameFor(pattern: string) {
  return pattern.replaceAll('*', 'x');
}

describe('headless lint', () => {
  it('covers telemetry', async () => {
    expect(await restrictedImports('packages/telemetry/src/probe.ts', 'react')).toHaveLength(1);
    expect(await messages('packages/telemetry/test/probe.test.ts', 'export const x = Math.random();')).toEqual([
      expect.objectContaining({ ruleId: 'no-restricted-properties' }),
    ]);
  });

  it('lets the rest of telemetry import protocol', async () => {
    expect(await restrictedImports('packages/telemetry/src/probe.ts', '@dronelab/protocol')).toEqual([]);
  });

  it('typechecks telemetry without DOM types', () => {
    const read = (file: string) => JSON.parse(readFileSync(join(root, file), 'utf8'));
    expect(read('tsconfig.headless.json').include).toContain('packages/telemetry');
    expect(read('tsconfig.json').exclude).toContain('packages/telemetry');
  });
});

describe('transport lint', () => {
  it('keeps every path and pattern of the headless option', async () => {
    const { paths, patterns } = await headlessOption();
    const sources = [...paths.map(({ name }) => name), ...patterns.map(nameFor)];
    expect(sources).toEqual(expect.arrayContaining(['node:crypto', 'crypto', 'react', 'three', 'maplibre-gl']));
    for (const source of sources) {
      expect(await restrictedImports(TRANSPORT, source), source).toHaveLength(1);
    }
  });

  it.each([
    '@dronelab/protocol',
    '@dronelab/protocol/src/frame',
    '@dronelab/telemetry',
    '..',
    '../log',
    './../log',
    './x/../../log',
    '../../../protocol/src',
  ])(
    'forbids %s in a transport module (MUST 7)',
    async (source) => {
      expect(await restrictedImports(TRANSPORT, source)).toEqual([
        {
          ruleId: '@typescript-eslint/no-restricted-imports',
          message: expect.stringContaining('Transports carry bytes and know nothing about frames (CLAUDE.md MUST 7).'),
        },
      ]);
    },
  );

  it.each([
    "export const p = import('@dronelab/protocol');",
    "const name = './types';\nexport const p = import(name);",
  ])('forbids a dynamic import in a transport module: %s', async (code) => {
    expect(await messages(TRANSPORT, code)).toEqual([
      {
        ruleId: 'no-restricted-syntax',
        message: expect.stringContaining('Transports import statically, where the import bans see it.'),
      },
    ]);
  });

  it('forbids require in a transport module', async () => {
    expect(await messages(TRANSPORT, "export const p = require('@dronelab/protocol');")).toEqual([
      expect.objectContaining({ ruleId: '@typescript-eslint/no-require-imports' }),
    ]);
  });

  it('lets a transport module import its siblings and the seeded generator', async () => {
    expect(await restrictedImports(TRANSPORT, './types')).toEqual([]);
    expect(await restrictedImports(TRANSPORT, './x/../types')).toHaveLength(1);
    for (const sibling of ['./a..b', './b../types', './..b']) expect(await restrictedImports(TRANSPORT, sibling)).toEqual([]);
    expect(await restrictedImports(TRANSPORT, '@dronelab/sim-sensors')).toEqual([]);
  });

  it.each([TRANSPORT, 'apps/web/src/transport/probe.ts', 'tools/board/src/transport/probe.ts'])(
    'lets %s import the Transport type, and no value of telemetry or protocol',
    async (path) => {
      expect(await restrictedImports(path, '@dronelab/telemetry')).toHaveLength(1);
      expect(await restrictedImports(path, '@dronelab/protocol')).toHaveLength(1);
      expect(await messages(path, "import type { Frame } from '@dronelab/protocol';\nexport type F = Frame;\n")).toHaveLength(1);
      expect(await messages(path, "import type { Transport } from '@dronelab/telemetry';\nexport type T = Transport;\n")).toEqual([]);
    },
  );

  it('keeps the other headless rules', async () => {
    expect(await messages(TRANSPORT, 'export const x = Math.random();')).toEqual([
      expect.objectContaining({ ruleId: 'no-restricted-properties' }),
    ]);
    expect(await messages(TRANSPORT, 'export const x = crypto.randomUUID();')).toEqual([
      expect.objectContaining({ ruleId: 'no-restricted-globals' }),
    ]);
  });
});

it('finds nothing in telemetry that the headless or transport rules forbid', async () => {
  const results = await eslint.lintFiles([join(root, 'packages/telemetry')]);
  expect(results.map((result) => result.filePath)).toContain(join(root, 'packages/telemetry/src/transport/mock.ts'));
  expect(results.flatMap((result) => result.messages)).toEqual([]);
});
