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

it.each([
  ['packages/physics/src/probe.ts', 'export const x = Math.random();'],
  ['packages/sim-sensors/src/probe.ts', "export const x = Math['random']();"],
  ['packages/scenarios/test/probe.test.ts', 'const { random } = Math;\nexport const x = random();'],
])('forbids Math.random in %s', async (path, code) => {
  expect(await messages(path, code)).toEqual([
    {
      ruleId: 'no-restricted-properties',
      message:
        "'Math.random' is restricted from being used. Unseeded randomness breaks replay (CLAUDE.md MUST 5): draw from createRng(seed) in @dronelab/sim-sensors.",
    },
  ]);
});
