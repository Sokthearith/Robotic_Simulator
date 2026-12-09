import '@fontsource-variable/plus-jakarta-sans';
import '@fontsource-variable/jetbrains-mono';
import './styles.css';
import {
  Blocks,
  Bot,
  Cable,
  ChartSpline,
  CircleHelp,
  Cpu,
  Crosshair,
  FlaskConical,
  Gauge,
  Info,
  Lightbulb,
  Moon,
  OctagonX,
  PanelRightClose,
  PanelRightOpen,
  Play,
  Plug,
  Power,
  RotateCw,
  Route,
  Ruler,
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
import { mountShell } from './shell';
import { ConnectWizard, ConnectWizardView } from './ui/connectWizard';
import { mount as mountGraphs } from './ui/graphs';
import { HardwareShellView } from './ui/hardwareShell';
import { mountSimTools } from './ui/sim';
import { mount as mountTuning } from './ui/tuning';
import { bindViewButton } from './ui/viewMode';

createIcons({
  icons: {
    Blocks,
    Bot,
    Cable,
    ChartSpline,
    CircleHelp,
    Cpu,
    Crosshair,
    FlaskConical,
    Gauge,
    Info,
    Lightbulb,
    Moon,
    OctagonX,
    PanelRightClose,
    PanelRightOpen,
    Play,
    Plug,
    Power,
    RotateCw,
    Route,
    Ruler,
    SlidersHorizontal,
    Sun,
    Target,
  },
});

/** What the 3D view shows, for Playwright (tests/e2e/hardware-motion.spec.ts). */
interface ViewerTestHook {
  /** The ghost robot: shown, and at which commanded pose (SI). */
  ghost(): { visible: boolean; q: number[] | null; opacity: number | null };
  /** The solid robot's pose (SI): measured, in hardware mode. */
  measured(): number[];
  /** The last `state.q_cmd` (SI). */
  commanded(): number[] | null;
}

declare global {
  interface Window {
    __viewer?: ViewerTestHook;
  }
}

const params = new URLSearchParams(window.location.search);
const SELFTEST = params.has('selftest');

/** URL parameters, as in v4: ?robot=<file name>, ?q=1,2,3 (display units), ?path=&t= (?theme=light is read at start). */
function applyUrlParams(app: App): void {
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
  app.onRobot = (model) => {
    wizard.setJoints(movingJoints(model));
    hardware.setJoints(model.joint_order);
    graphs.setJoints(movingJoints(model));
    tuning.setJoints(movingJoints(model));
    sim.setRobot(model);
  };
  // Phase 3: motion on hardware. Refused IK moves are shown like refused joint commands.
  app.onRefusal = (err) => hardware.reportRefusal(err);
  hardware.subscribe((s) => {
    app.setHardware(s.mode === 'hardware');
    app.setMotorsOn(s.motion.enabled);
  });
  window.__viewer = {
    ghost: () => app.viewer.ghostInfo(),
    measured: () => [...app.q],
    commanded: () => (app.lastState ? [...app.lastState.q_cmd] : null),
  };
  new ConnectWizardView(wizard);
  const shellView = new HardwareShellView(hardware, wizard);
  // Phase 7 (P7-T20): the wizard's Enable motors asks about RC servos through the same dialog.
  wizard.setServoAsk((servos) => shellView.confirmServos(servos));
  // Phase 7: Simulation 2.0's tools, each mounted once its task has landed (ui/sim/index.ts).
  const sim = mountSimTools({ ws, hardware, app, shellView });
  // Phase 5: Basic / Advanced, the telemetry dock (P5-T7) and the tuning panel (P5-T8).
  bindViewButton(document.getElementById('btn-view') as HTMLButtonElement);
  const graphs = mountGraphs(document.getElementById('telemetry-dock')!, {
    ws,
    hardware,
    openWizard: () => wizard.open(),
  });
  const tuning = mountTuning(document.getElementById('tuning-panel')!, {
    ws,
    hardware,
    openWizard: () => wizard.open(),
  });
  if (params.get('theme') === 'light') app.toggleTheme(); // before the editor may mount (Build)
  // Phase 8 (ADR-0031): one app, four places on hash routes (#/build, #/simulate, #/hardware, #/lab).
  mountShell({ app, hardware, wizard });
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
