import js from '@eslint/js';
import { defineConfig, globalIgnores } from 'eslint/config';
import tseslint from 'typescript-eslint';

const UNSEEDED = 'Unseeded randomness breaks replay (CLAUDE.md MUST 5): take a generator seeded from the scenario.';
const LAYERED = 'Transports carry bytes and know nothing about frames (CLAUDE.md MUST 7).';
const STATIC = `Transports import statically, where the import bans see it. ${LAYERED}`;

const HEADLESS_PATHS = [
  { name: 'node:crypto', message: UNSEEDED },
  { name: 'crypto', message: UNSEEDED },
];
const HEADLESS_PATTERNS = [
  'react',
  'react-*',
  '@react-three/*',
  'preact',
  'three',
  'maplibre-gl',
  'mapbox-gl',
  'leaflet',
  'cesium',
];

export default defineConfig(
  globalIgnores(['firmware/', 'packages/*/wasm/', '**/dist/']),
  js.configs.recommended,
  tseslint.configs.recommended,
  {
    // CLAUDE.md MUST 4 and 5: these run headless in Node and deterministically. DOM globals are
    // caught by tsconfig.headless.json.
    files: ['packages/{physics,sim-sensors,scenarios,telemetry}/**'],
    rules: {
      'no-restricted-properties': [
        'error',
        { object: 'Math', property: 'random', message: UNSEEDED },
      ],
      'no-restricted-globals': ['error', { name: 'crypto', message: UNSEEDED }],
      'no-restricted-imports': ['error', { paths: HEADLESS_PATHS, patterns: HEADLESS_PATTERNS }],
    },
  },
  {
    // The typescript-eslint rule, for `allowTypeImports`: a transport implements the `Transport`
    // type. It replaces the headless block's core rule, so it carries the headless bans again.
    // `patterns` cannot mix strings and objects.
    files: ['packages/telemetry/src/transport/**', 'apps/web/src/transport/**', 'tools/board/src/transport/**'],
    rules: {
      'no-restricted-imports': 'off',
      '@typescript-eslint/no-restricted-imports': [
        'error',
        {
          paths: HEADLESS_PATHS,
          patterns: [
            { group: HEADLESS_PATTERNS },
            { group: ['@dronelab/protocol'], message: LAYERED },
            { group: ['@dronelab/telemetry'], allowTypeImports: true, message: LAYERED },
            { regex: '(^|/)\\.\\.(/|$)', message: LAYERED },
          ],
        },
      ],
      // no-restricted-imports does not see a dynamic import, and no earlier block sets this rule.
      // `require` is refused everywhere by @typescript-eslint/no-require-imports.
      'no-restricted-syntax': ['error', { selector: 'ImportExpression', message: STATIC }],
    },
  },
);
