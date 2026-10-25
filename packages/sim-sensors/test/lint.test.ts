import { join } from 'node:path';
import { fileURLToPath } from 'node:url';

import { ESLint } from 'eslint';
import { expect, it } from 'vitest';

const root = fileURLToPath(new URL('../../..', import.meta.url));
const eslint = new ESLint({ cwd: root });

// Lints the code as if it were saved at `path`, without writing a file.
async function messages(path: string, code: string) {
  const [result] = await eslint.lintText(code, { filePath: join(root, path) });
  return result!.messages.map(({ ruleId, message }) => ({ ruleId, message }));
}

const UNSEEDED = 'Unseeded randomness breaks replay (CLAUDE.md MUST 5): take a generator seeded from the scenario.';

it.each([
  ['packages/physics/src/probe.ts', 'export const x = Math.random();'],
  ['packages/sim-sensors/src/probe.ts', "export const x = Math['random']();"],
  ['packages/scenarios/test/probe.test.ts', 'const { random } = Math;\nexport const x = random();'],
])('forbids Math.random in %s', async (path, code) => {
  expect(await messages(path, code)).toEqual([
    {
      ruleId: 'no-restricted-properties',
      message:
        `'Math.random' is restricted from being used. ${UNSEEDED}`,
    },
  ]);
});

it.each([
  ['packages/physics/src/probe.ts', 'export const x = crypto.getRandomValues(new Uint32Array(1));', 'no-restricted-globals'],
  ['packages/sim-sensors/src/probe.ts', 'export const x = crypto.randomUUID();', 'no-restricted-globals'],
  ['packages/scenarios/src/probe.ts', "import { randomInt } from 'node:crypto';\nexport const x = randomInt(10);", 'no-restricted-imports'],
  ['packages/scenarios/src/probe.ts', "import { randomBytes } from 'crypto';\nexport const x = randomBytes(4);", 'no-restricted-imports'],
])('forbids Web and Node crypto randomness in %s', async (path, code, ruleId) => {
  expect(await messages(path, code)).toEqual([{ ruleId, message: expect.stringContaining(UNSEEDED) }]);
});
