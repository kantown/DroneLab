import { readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';

import { generateFiles, SCHEMA_PATH, type Schema } from './generate.ts';

const root = fileURLToPath(new URL('../../..', import.meta.url));
const schema = JSON.parse(readFileSync(join(root, SCHEMA_PATH), 'utf8')) as Schema;

for (const file of generateFiles(schema)) {
  writeFileSync(join(root, file.path), file.contents);
  console.log(`wrote ${file.path}`);
}
