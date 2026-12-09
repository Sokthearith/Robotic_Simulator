import { fileURLToPath } from 'node:url';
import tailwindcss from '@tailwindcss/vite';
import { defineConfig } from 'vitest/config';

// The backend (robotic-simulator) listens on :8000. In development Vite serves
// the app on :5173 and forwards API and WebSocket traffic to it (ADR-0004).
// To run several copies side by side (e.g. one per git worktree), set
// BACKEND_PORT and UI_PORT; BACKEND_URL overrides the backend address entirely.
const BACKEND_PORT = process.env.BACKEND_PORT ?? '8000';
const UI_PORT = Number(process.env.UI_PORT ?? '5173');
const BACKEND = process.env.BACKEND_URL ?? `http://127.0.0.1:${BACKEND_PORT}`;

export default defineConfig({
  plugins: [tailwindcss()],
  // STEP import (ADR-0032): occt-import-js is CommonJS, imported only from a
  // worker; pre-bundle it so the dev server doesn't discover it mid-session.
  optimizeDeps: { include: ['occt-import-js'] },
  server: {
    port: UI_PORT,
    proxy: {
      '/api': BACKEND,
      '/ws': { target: BACKEND.replace(/^http/, 'ws'), ws: true },
    },
  },
  build: {
    outDir: 'dist',
    emptyOutDir: true,
    chunkSizeWarningLimit: 1200, // three.js is ~700 kB minified; one chunk is fine offline
    rollupOptions: {
      // One app (Phase 8, ADR-0031). editor.html only redirects old links to /#/build.
      input: {
        main: fileURLToPath(new URL('./index.html', import.meta.url)),
        editor: fileURLToPath(new URL('./editor.html', import.meta.url)),
      },
    },
  },
  test: {
    include: ['tests/unit/**/*.test.ts'],
    environment: 'node',
  },
});
