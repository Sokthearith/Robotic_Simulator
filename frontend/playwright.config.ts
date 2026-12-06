import { defineConfig, devices } from '@playwright/test';

// Starts the Python backend and the Vite dev server, then runs the browser
// self-test. Set ROBOTIC_SIMULATOR_CMD if `robotic-simulator` is not on PATH
// (e.g. ROBOTIC_SIMULATOR_CMD=../.venv/bin/robotic-simulator).
const backendCmd = process.env.ROBOTIC_SIMULATOR_CMD ?? 'robotic-simulator';

export default defineConfig({
  testDir: 'tests/e2e',
  timeout: 300_000,
  // The v4 backend engines are shared by all clients and keep their last pose
  // until Phase 1.5 Step 5. The self-test must start from a fresh backend (as
  // v4's did), so it runs first and alone; the other tests run after it.
  // Locally, a backend you already have running is reused: restart it if the
  // self-test reports different IK errors.
  workers: 1,
  projects: [
    { name: 'selftest', testMatch: 'selftest.spec.ts' },
    { name: 'app', testIgnore: 'selftest.spec.ts', dependencies: ['selftest'] },
  ],
  reporter: process.env.CI ? 'github' : 'list',
  use: {
    baseURL: 'http://localhost:5173',
    ...devices['Desktop Chrome'],
    viewport: { width: 1440, height: 900 },
    launchOptions: {
      // Software WebGL so the scene renders in headless CI machines.
      args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'],
    },
  },
  webServer: [
    {
      command: `${backendCmd} --no-browser --port 8000`,
      url: 'http://127.0.0.1:8000/api/config',
      reuseExistingServer: !process.env.CI,
      timeout: 60_000,
    },
    {
      command: 'npm run dev -- --strictPort',
      url: 'http://localhost:5173',
      reuseExistingServer: !process.env.CI,
      timeout: 60_000,
    },
  ],
});
