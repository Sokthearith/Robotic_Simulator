import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { defineConfig, devices } from '@playwright/test';

// Starts the Python backend and the Vite dev server, then runs the browser
// self-test. Set ROBOTIC_SIMULATOR_CMD if `robotic-simulator` is not on PATH
// (e.g. ROBOTIC_SIMULATOR_CMD=../.venv/bin/robotic-simulator).
const backendCmd = process.env.ROBOTIC_SIMULATOR_CMD ?? 'robotic-simulator';
// Ports default to 8000 (backend) and 5173 (UI). Set BACKEND_PORT and UI_PORT
// to run several copies at once: a server already listening on these ports is
// reused, so two copies sharing ports would test each other's code. The Vite
// dev server reads the same variables (vite.config.ts).
const backendPort = process.env.BACKEND_PORT ?? '8000';
const uiPort = process.env.UI_PORT ?? '5173';
// Profiles, robots and drafts the tests save go to a throwaway folder, not the
// user's ~/.robotic_simulator (a backend you already run keeps its own folder).
const dataHome = join(tmpdir(), `robotic-simulator-e2e-${backendPort}`);

export default defineConfig({
  testDir: 'tests/e2e',
  timeout: 300_000,
  // The v4 backend engines are shared by all clients and keep their last pose
  // until Phase 1.5 Step 5. The self-test must start from a fresh backend (as
  // v4's did), so it runs first and alone; the other tests run after it.
  // Locally, a backend you already have running is reused: restart it if the
  // self-test reports different IK errors.
  workers: 1,
  // One retry in CI for timing flakes on slow runners; a test that passes only
  // on the retry is reported as "flaky", so it stays visible. None locally.
  retries: process.env.CI ? 1 : 0,
  projects: [
    { name: 'selftest', testMatch: 'selftest.spec.ts' },
    { name: 'app', testIgnore: 'selftest.spec.ts', dependencies: ['selftest'] },
  ],
  reporter: process.env.CI ? 'github' : 'list',
  use: {
    baseURL: `http://localhost:${uiPort}`,
    ...devices['Desktop Chrome'],
    viewport: { width: 1440, height: 900 },
    launchOptions: {
      // Software WebGL so the scene renders in headless CI machines.
      args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'],
    },
  },
  webServer: [
    {
      command: `${backendCmd} --no-browser --port ${backendPort}`,
      url: `http://127.0.0.1:${backendPort}/api/robots`,
      env: { ROBOTIC_SIMULATOR_HOME: dataHome },
      reuseExistingServer: !process.env.CI,
      timeout: 60_000,
    },
    {
      // --bypass-lock: two runs at once on different ports (Vite's lock would refuse the second).
      command: 'npm run dev -- --strictPort --bypass-lock',
      url: `http://localhost:${uiPort}`,
      reuseExistingServer: !process.env.CI,
      timeout: 60_000,
    },
  ],
});
