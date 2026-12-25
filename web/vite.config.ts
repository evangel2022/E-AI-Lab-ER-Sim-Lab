import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';

/**
 * ER-Sim Lab web console.
 *
 * Production: `vite build` emits to web/dist and is mounted at `/` by FastAPI.
 * All runtime URLs (API, WS, /assets) are same-origin so no host is baked in.
 * Dev: Vite proxies the three backend namespaces to the local FastAPI process.
 */
const BACKEND = 'http://127.0.0.1:8000';

export default defineConfig({
  base: '/',
  plugins: [react()],
  server: {
    host: '127.0.0.1',
    port: 5173,
    strictPort: true,
    proxy: {
      '/api': { target: BACKEND, changeOrigin: true },
      '/assets': { target: BACKEND, changeOrigin: true },
      '/ws': { target: BACKEND.replace('http', 'ws'), ws: true },
    },
  },
  preview: {
    host: '127.0.0.1',
    port: 4173,
    strictPort: true,
    proxy: {
      '/api': { target: BACKEND, changeOrigin: true },
      '/assets': { target: BACKEND, changeOrigin: true },
      '/ws': { target: BACKEND.replace('http', 'ws'), ws: true },
    },
  },
  build: {
    outDir: 'dist',
    emptyOutDir: true,
    // FastAPI owns /assets for repo art (robots, Poly Haven, HDRI).
    // Keep Vite's own hashed bundles, CSS and fonts under /app so both can coexist.
    assetsDir: 'app',
    target: 'es2022',
    chunkSizeWarningLimit: 1800,
  },
});
