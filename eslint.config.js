import js from '@eslint/js';
import { defineConfig, globalIgnores } from 'eslint/config';
import tseslint from 'typescript-eslint';

export default defineConfig(
  globalIgnores(['firmware/', 'packages/*/wasm/', '**/dist/']),
  js.configs.recommended,
  tseslint.configs.recommended,
  {
    // CLAUDE.md MUST 4: these run headless in Node.
    files: ['packages/{physics,sim-sensors,scenarios}/**'],
    rules: {
      'no-restricted-globals': ['error', 'window', 'document', 'navigator', 'requestAnimationFrame'],
      'no-restricted-imports': ['error', { patterns: ['react', 'react-*', 'three', 'maplibre-gl', 'cesium'] }],
    },
  },
);
