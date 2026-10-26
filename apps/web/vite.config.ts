import { fileURLToPath } from 'node:url';

import react from '@vitejs/plugin-react';
import { defineConfig } from 'vite';

import { simIdPlugin } from './plugins/simId.ts';

export default defineConfig({
  plugins: [react(), simIdPlugin(fileURLToPath(new URL('../..', import.meta.url)))],
  build: {
    // The 3D view's chunk is mostly three.js, about 560 kB minified, and the map's MapLibre, about
    // 1050 kB; neither splits further, and each loads on its own, after the run and its charts.
    chunkSizeWarningLimit: 1100,
  },
});
