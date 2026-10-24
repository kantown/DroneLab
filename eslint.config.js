import js from '@eslint/js';
import { defineConfig, globalIgnores } from 'eslint/config';
import tseslint from 'typescript-eslint';

export default defineConfig(
  globalIgnores(['firmware/', 'packages/*/wasm/', '**/dist/']),
  js.configs.recommended,
  tseslint.configs.recommended,
  {
    // CLAUDE.md MUST 4: these run headless in Node. DOM globals are caught by tsconfig.headless.json.
    files: ['packages/{physics,sim-sensors,scenarios}/**'],
    rules: {
      'no-restricted-imports': [
        'error',
        {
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
