import '@fontsource-variable/plus-jakarta-sans';
import '@fontsource-variable/jetbrains-mono';
import './styles.css';
import {
  Bot,
  Cpu,
  Crosshair,
  Moon,
  RotateCw,
  Route,
  SlidersHorizontal,
  Sun,
  Target,
  createIcons,
} from 'lucide';
import type { RobotType } from './api/messages';
import { ROBOT_TYPES } from './api/messages';
import { getConfig } from './api/rest';
import { App } from './app/controller';
import type { RobotModelJson } from './robots/description';
import { fetchRobotModel } from './robots/description';
import { PATH_TYPES } from './app/paths';
import type { PathType } from './app/paths';
import { runSelfTest } from './selftest/selftest';

createIcons({ icons: { Bot, Cpu, Crosshair, Moon, RotateCw, Route, SlidersHorizontal, Sun, Target } });

const params = new URLSearchParams(window.location.search);
const SELFTEST = params.has('selftest');

/** v4 URL parameters: ?robot=, ?theme=light, ?q=1,2,3, ?path=&t= */
function applyUrlParams(app: App): void {
  const robot = params.get('robot');
  if (robot && (ROBOT_TYPES as readonly string[]).includes(robot)) app.setRobot(robot as RobotType);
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

async function boot(): Promise<void> {
  const container = document.getElementById('canvas-container')!;
  let cfg;
  let models: Record<RobotType, RobotModelJson>;
  try {
    cfg = await getConfig();
    const loaded = await Promise.all(ROBOT_TYPES.map((name) => fetchRobotModel(name)));
    models = Object.fromEntries(ROBOT_TYPES.map((name, i) => [name, loaded[i]!])) as Record<RobotType, RobotModelJson>;
  } catch (err) {
    container.innerHTML =
      '<p style="padding:6rem 2rem;text-align:center">Cannot reach the Python backend. ' +
      'Start it with <code>robotic-simulator</code> and reload.</p>';
    throw err;
  }
  const app = new App(cfg, models, container, SELFTEST);
  if (SELFTEST) {
    void runSelfTest(app);
  } else {
    applyUrlParams(app);
  }
  app.start();
}

void boot();
