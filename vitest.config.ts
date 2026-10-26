import { defineConfig } from 'vitest/config';

// Whole-scenario tests take up to about 4 s at idle, so the 5 s default fails them on a loaded
// machine. A hung test still fails, just later.
export default defineConfig({ test: { testTimeout: 60_000 } });
