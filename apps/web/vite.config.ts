import react from '@vitejs/plugin-react';
import { defineConfig } from 'vite';

export default defineConfig({
  plugins: [react()],
  build: {
    // The 3D view's chunk is three.js, about 560 kB minified, which cannot split further; it loads on
    // its own, after the run and its charts.
    chunkSizeWarningLimit: 600,
  },
});
