import tailwindcss from '@tailwindcss/vite';
import { defineConfig } from 'vitest/config';

// The backend (robotic-simulator) listens on :8000. In development Vite serves
// the app on :5173 and forwards API and WebSocket traffic to it (ADR-0004).
const BACKEND = process.env.BACKEND_URL ?? 'http://127.0.0.1:8000';

export default defineConfig({
  plugins: [tailwindcss()],
  server: {
    port: 5173,
    proxy: {
      '/api': BACKEND,
      '/ws': { target: BACKEND.replace(/^http/, 'ws'), ws: true },
    },
  },
  build: {
    outDir: 'dist',
    emptyOutDir: true,
    chunkSizeWarningLimit: 1200, // three.js is ~700 kB minified; one chunk is fine offline
  },
  test: {
    include: ['tests/unit/**/*.test.ts'],
    environment: 'node',
  },
});
