// Copy the production build into the Python package, so end users only need
// `pip install` and never Node (ADR-0004).
import { cpSync, existsSync, rmSync } from 'node:fs';
import { dirname, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

const here = dirname(fileURLToPath(import.meta.url));
const dist = resolve(here, '../dist');
const web = resolve(here, '../../backend/src/robotic_simulator/web');

if (!existsSync(resolve(dist, 'index.html'))) {
  console.error(`No build found in ${dist}`);
  process.exit(1);
}
rmSync(web, { recursive: true, force: true });
cpSync(dist, web, { recursive: true });
console.log(`Copied ${dist} -> ${web}`);
