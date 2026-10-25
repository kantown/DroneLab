import js from '@eslint/js';
import { defineConfig, globalIgnores } from 'eslint/config';
import tseslint from 'typescript-eslint';

const UNSEEDED = 'Unseeded randomness breaks replay (CLAUDE.md MUST 5): take a generator seeded from the scenario.';

export default defineConfig(
  globalIgnores(['firmware/', 'packages/*/wasm/', '**/dist/']),
  js.configs.recommended,
  tseslint.configs.recommended,
  {
    // CLAUDE.md MUST 4 and 5: these run headless in Node and deterministically. DOM globals are
    // caught by tsconfig.headless.json.
    files: ['packages/{physics,sim-sensors,scenarios}/**'],
    rules: {
      'no-restricted-properties': [
        'error',
        { object: 'Math', property: 'random', message: UNSEEDED },
      ],
      'no-restricted-globals': ['error', { name: 'crypto', message: UNSEEDED }],
      'no-restricted-imports': [
        'error',
        {
          paths: [
            { name: 'node:crypto', message: UNSEEDED },
            { name: 'crypto', message: UNSEEDED },
          ],
          patterns: [
            'react',
            'react-*',
            '@react-three/*',
            'preact',
            'three',
            'maplibre-gl',
            'mapbox-gl',
            'leaflet',
            'cesium',
          ],
        },
      ],
    },
  },
);
