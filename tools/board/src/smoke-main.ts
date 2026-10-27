import { fileURLToPath } from 'node:url';

import { runnerImport } from 'vite';

// Node strips types but does not resolve the workspace's extensionless imports, so vite's module
// runner loads the CLI and the packages it uses.
const { module } = await runnerImport<typeof import('./smoke-cli.ts')>(fileURLToPath(new URL('./smoke-cli.ts', import.meta.url)), {
  logLevel: 'warn',
});
try {
  process.exitCode = await module.main(process.argv.slice(2));
} catch (error) {
  console.error(error instanceof Error ? error.message : error);
  process.exitCode = 1;
}
