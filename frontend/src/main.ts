import '@fontsource-variable/plus-jakarta-sans';
import '@fontsource-variable/jetbrains-mono';
import './styles.css';
import {
  Bot,
  Cable,
  Cpu,
  Crosshair,
  Moon,
  OctagonX,
  Plug,
  RotateCw,
  Route,
  SlidersHorizontal,
  Sun,
  Target,
  createIcons,
} from 'lucide';
import { WsClient } from './api/ws';
import { App } from './app/controller';
import { HardwareShell } from './app/hardware';
import { PATH_TYPES } from './app/paths';
import type { PathType } from './app/paths';
import type { RobotSummary } from './api/messages';
import { fetchRobotList, movingJoints } from './robots/description';
import { runSelfTest } from './selftest/selftest';
import { ConnectWizard, ConnectWizardView } from './ui/connectWizard';
import { HardwareShellView } from './ui/hardwareShell';

createIcons({
  icons: { Bot, Cable, Cpu, Crosshair, Moon, OctagonX, Plug, RotateCw, Route, SlidersHorizontal, Sun, Target },
});

const params = new URLSearchParams(window.location.search);
const SELFTEST = params.has('selftest');

/** URL parameters, as in v4: ?robot=<file name>, ?theme=light, ?q=1,2,3 (display units), ?path=&t= */
function applyUrlParams(app: App): void {
  if (params.get('theme') === 'light') app.toggleTheme();
  const q = params.get('q');
  if (q) {
    app.setMode('fk');
    app.setJoints(q.split(',').map(Number));
  }
  const path = params.get('path');
  if (path && (PATH_TYPES as readonly string[]).includes(path)) {
    app.setAutoPath(path as PathType);
    app.autoPathTime = parseFloat(params.get('t') || '0');
  }
}

function showError(container: HTMLElement, html: string): void {
  container.innerHTML = `<p style="padding:6rem 2rem;text-align:center">${html}</p>`;
}

async function boot(): Promise<void> {
  const container = document.getElementById('canvas-container')!;
  let robots: RobotSummary[];
  try {
    robots = await fetchRobotList();
  } catch (err) {
    showError(container, 'Cannot reach the Python backend. Start it with <code>robotic-simulator</code> and reload.');
    throw err;
  }
  const loadable = robots.filter((r) => r.joints !== null);
  if (loadable.length === 0) {
    showError(container, 'No robot file loads. Check the files in <code>robots/</code> (see the backend log).');
    return;
  }
  const ws = new WsClient({ client: 'web' });
  // Hardware (P2-T9): subscribe before connecting, so the first `hw.device` messages are seen.
  const hardware = new HardwareShell(ws);
  const wizard = new ConnectWizard(ws);
  ws.onStatus((status) => {
    // A new server session: whatever the old one had may be gone (ws.ts, WEBSOCKET_API.md §5).
    if (status === 'open') wizard.reset();
  });
  ws.connect();
  const app = new App(ws, robots, container, SELFTEST);
  app.onRobot = (model) => wizard.setJoints(movingJoints(model));
  hardware.subscribe((s) => app.setHardware(s.mode === 'hardware'));
  new ConnectWizardView(wizard);
  new HardwareShellView(hardware, wizard);
  app.start();
  if (SELFTEST) {
    void runSelfTest(app);
    return;
  }
  const wanted = params.get('robot');
  await app.setRobot((loadable.find((r) => r.name === wanted) ?? loadable[0]!).name);
  applyUrlParams(app);
}

void boot();
