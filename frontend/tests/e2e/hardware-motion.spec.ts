/**
 * Phase 3 "Done when" in the browser (docs/PLAN-phase-3.md, P3-T9): against
 * FakeDevice in-process and on a pseudo-terminal serial port, a user maps the
 * joints, presses *Enable motors* and moves the robot with IK and with a joint
 * slider. The 3D view shows the **measured** robot and a **ghost** of the
 * commanded one (read through `window.__viewer`); an out-of-limit command is
 * refused in plain words; the first motion is capped at 25 % and the speed can
 * be raised; STOP (click and `Space`) ends motion and *Enable motors* is
 * needed again. The pseudo-terminal run also injects a fault: *Enable motors*
 * can't be pressed, says why, and is needed again once the fault is cleared.
 * Before any of it, *Enable motors* waits for *Set zero here* on every joint
 * (SAFETY.md rule 8): it can't be pressed, says why, and offers the wizard.
 *
 * The connect wizard steps ①-③ are the Phase 2 ones (hardware.spec.ts); the
 * helpers are copied from there. two_link_arm has no pose that collides
 * (its links turn in parallel planes), so COLLISION is covered by
 * tests/unit/hardwareMotion.test.ts and backend/tests.
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';
import { spawn, type ChildProcessWithoutNullStreams } from 'node:child_process';
import path from 'node:path';
import { createInterface, type Interface } from 'node:readline';

const ROBOT = 'two_link_arm'; // two joints: shoulder, elbow, both ±150°
const DEG = Math.PI / 180;

function backendPython(): string {
  if (process.env.ROBOTIC_SIMULATOR_PYTHON) return process.env.ROBOTIC_SIMULATOR_PYTHON;
  const cmd = process.env.ROBOTIC_SIMULATOR_CMD;
  return cmd && cmd.includes('/') ? path.join(path.dirname(cmd), 'python') : 'python3';
}

/**
 * The device program for the pseudo-terminal run: FakeDevice, or
 * `ROBOSIM_DEVICE_CMD` (e.g. the firmware's `native_device`, P4-T10), any
 * program with FakeDevice's command line and stdin hooks.
 */
function deviceCommand(): [string, ...string[]] {
  const [program, ...args] = (process.env.ROBOSIM_DEVICE_CMD ?? '').trim().split(/\s+/);
  if (program) return [program, ...args];
  return [backendPython(), '-m', 'robotic_simulator.hardware.devices.fake'];
}

/** A FakeDevice on a pseudo-terminal, with its stdin test hooks (as in hardware.spec.ts). */
class PtyFake {
  private constructor(
    private readonly proc: ChildProcessWithoutNullStreams,
    private readonly lines: AsyncIterator<string>,
    readonly port: string,
  ) {}

  static async start(): Promise<PtyFake> {
    const [program, ...args] = deviceCommand();
    const proc = spawn(program, [...args, '--pty'], {
      stdio: 'pipe',
    });
    const rl: Interface = createInterface({ input: proc.stdout });
    const lines = rl[Symbol.asyncIterator]();
    const first = await Promise.race([
      lines.next(),
      new Promise<never>((_, reject) => setTimeout(() => reject(new Error('the pty FakeDevice did not start')), 15_000)),
    ]);
    if (first.done || !first.value.startsWith('/')) throw new Error(`unexpected first line: ${String(first.value)}`);
    return new PtyFake(proc, lines, first.value.trim());
  }

  async command(line: string): Promise<string> {
    this.proc.stdin.write(`${line}\n`);
    const reply = await this.lines.next();
    if (reply.done || !reply.value.startsWith('ok')) throw new Error(`'${line}' -> ${String(reply.value)}`);
    return reply.value;
  }

  stop(): void {
    this.proc.kill('SIGINT');
  }
}

type Frame = { type: string } & Record<string, unknown>;

/** Every WebSocket frame the page sent and received, parsed. */
function recordFrames(page: Page): { sent: Frame[]; received: Frame[] } {
  const sent: Frame[] = [];
  const received: Frame[] = [];
  const parse = (payload: string | Buffer, into: Frame[]) => {
    try {
      const msg = JSON.parse(String(payload)) as Frame;
      if (msg.type !== 'state' && msg.type !== 'hw.telemetry') into.push(msg); // skip the 30-50 Hz streams
    } catch {
      /* not ours */
    }
  };
  page.on('websocket', (ws) => {
    ws.on('framesent', (f) => parse(f.payload, sent));
    ws.on('framereceived', (f) => parse(f.payload, received));
  });
  return { sent, received };
}

const count = (frames: Frame[], type: string) => frames.filter((m) => m.type === type).length;

async function openApp(page: Page): Promise<void> {
  await page.goto(`/?robot=${ROBOT}`);
  await expect(page.locator('#joint-telemetry-grid > div')).toHaveCount(2, { timeout: 20_000 });
}

async function axe(page: Page, include: string): Promise<void> {
  const result = await new AxeBuilder({ page }).include(include).analyze();
  // axe finishes its run in a blank page of the same context, which leaves this page in
  // the background: Chromium then throttles its animation frames, and locator checks
  // (boundingBox, visible) can stall for seconds. Bring it back to the front.
  await page.bringToFront();
  expect(result.violations.map((v) => `${v.id}: ${v.help} (${v.nodes.map((n) => n.target).join(', ')})`)).toEqual([]);
}

/** Set a range input as a drag would: the value, then `input` (and `change` when asked). */
async function setRange(page: Page, selector: string, value: number, change = false): Promise<void> {
  await page.locator(selector).evaluate(
    (el, [v, ch]) => {
      const input = el as HTMLInputElement;
      input.value = String(v);
      input.dispatchEvent(new Event('input', { bubbles: true }));
      if (ch) input.dispatchEvent(new Event('change', { bubbles: true }));
    },
    [value, change] as const,
  );
}

const viewer = (page: Page) =>
  page.evaluate(() => {
    const v = window.__viewer!;
    return { ghost: v.ghost(), measured: v.measured(), commanded: v.commanded() };
  });

const maxDiff = (a: readonly number[], b: readonly number[]) => Math.max(...a.map((v, i) => Math.abs(v - b[i]!)));

/** The measured robot reaches the commanded pose, and the ghost is drawn there meanwhile. */
async function followsTo(page: Page, target: (q: number[]) => boolean): Promise<void> {
  await expect
    .poll(async () => {
      const v = await viewer(page);
      return v.commanded !== null && target(v.commanded) && v.ghost.visible && maxDiff(v.ghost.q!, v.commanded) < 1e-9;
    })
    .toBe(true);
  await expect
    .poll(async () => {
      const v = await viewer(page);
      return maxDiff(v.measured, v.commanded!);
    }, { timeout: 15_000 })
    .toBeLessThan(0.02);
}

async function enable(page: Page, frames: { sent: Frame[]; received: Frame[] }): Promise<void> {
  const before = count(frames.sent, 'hw.enable');
  const button = page.locator('#btn-enable');
  await expect(button).toBeVisible();
  await expect(page.locator('#btn-enable-label')).toHaveText('Enable motors');
  await expect(button).toHaveAttribute('aria-disabled', 'false');
  await button.click();
  await expect.poll(() => count(frames.sent, 'hw.enable')).toBe(before + 1);
  await expect.poll(() => frames.received.some((m) => m.type === 'hw.motion' && m.enabled === true)).toBe(true);
  await expect(page.locator('#btn-enable-label')).toHaveText('Disable motors');
  await expect(page.locator('#sb-motors')).toHaveText('Motors on · speed 25 %');
  await expect(page.locator('#hw-speed-value')).toHaveText('25 %'); // every enable starts at 25 %
  await expect(page.locator('#hw-note-on')).toBeVisible();
  await expect(page.locator('#joint-sliders-container')).not.toHaveAttribute('inert', '');
}

/** After a STOP: hw.motion {enabled: false}, the ghost hides and Enable motors is needed again. */
async function stoppedAndLocked(page: Page, frames: { received: Frame[] }, motionsBefore: number): Promise<void> {
  await expect
    .poll(() => frames.received.filter((m) => m.type === 'hw.motion' && m.enabled === false).length)
    .toBeGreaterThan(motionsBefore);
  await expect(page.locator('#btn-enable-label')).toHaveText('Enable motors');
  await expect(page.locator('#sb-motors')).toHaveText('Motors off');
  await expect(page.locator('#hw-note-off')).toBeVisible();
  await expect.poll(async () => (await viewer(page)).ghost.visible).toBe(false);
  await expect(page.locator('#joint-sliders-container')).toHaveAttribute('inert', '');
}

const motionsOff = (frames: { received: Frame[] }) =>
  frames.received.filter((m) => m.type === 'hw.motion' && m.enabled === false).length;

for (const via of ['in-process', 'pseudo-terminal'] as const) {
  test(`Done when: map, enable, move by IK and FK, refuse, speed, STOP (${via} FakeDevice)`, async ({ browser }) => {
    test.skip(via === 'pseudo-terminal' && process.platform === 'win32', 'pseudo-terminals need Linux or macOS');
    const fake = via === 'pseudo-terminal' ? await PtyFake.start() : null;
    const ctx = await browser.newContext();
    try {
      const page = await ctx.newPage();
      const frames = recordFrames(page);
      const { sent } = frames;
      const errors: string[] = [];
      page.on('pageerror', (e) => errors.push(String(e)));
      await openApp(page);

      // Simulation: no Enable motors, no ghost.
      await expect(page.locator('#btn-enable')).toBeHidden();
      expect((await viewer(page)).ghost).toMatchObject({ visible: false, opacity: 0.25 });

      // ---- ① connect, ② identify, ③ map: the Phase 2 wizard ---------------
      await page.locator('#btn-hw').click();
      const wizard = page.locator('dialog.cw');
      await expect(wizard).toBeVisible();
      await expect(page.locator('#cw-refresh')).toBeEnabled();
      if (fake) {
        await page.locator('#cw-typed-port-summary').click();
        await page.locator('#cw-port-path').fill(fake.port);
        await page.locator('#cw-port-path-use').click();
      } else {
        await page.locator('#cw-port-fake').check();
      }
      await page.locator('#cw-next').click(); // Connect
      await expect(wizard).toContainText('Channels');
      await expect(page.locator('#btn-enable')).toBeHidden(); // connected, not yet mapped
      await page.locator('#cw-next').click(); // Next: map joints
      await expect(wizard).toContainText('shoulder');
      await page.locator('#cw-next').click(); // Save mapping
      await expect(page.locator('#cw-next')).toHaveText(/Done/);
      await page.locator('#cw-next').click(); // Done: hardware mode
      await expect(wizard).toBeHidden();
      await expect(page.locator('#mode-badge')).toHaveText('Hardware');

      // ---- hardware mode, motors off: locked, no ghost -------------------
      const enableButton = page.locator('#btn-enable');
      await expect(enableButton).toBeVisible();
      await expect.poll(async () => (await enableButton.boundingBox())?.height ?? 0).toBeGreaterThanOrEqual(44); // polled: the toolbar may still be laying out after the wizard closes
      await expect(page.locator('#sb-motors')).toHaveText('Motors off');
      await expect(page.locator('#hw-note-off')).toBeVisible();
      await expect(page.locator('#joint-sliders-container')).toHaveAttribute('inert', '');
      await expect(page.locator('#btn-path-circle')).toBeDisabled();
      expect((await viewer(page)).ghost.visible).toBe(false);
      await axe(page, 'header');
      await axe(page, '#hw-motion-note');

      // ---- no zeros yet: Enable motors can't be pressed, says why, sends nothing ----
      await expect(enableButton).toHaveAttribute('aria-disabled', 'true');
      const reason = page.locator('#hw-enable-reason');
      await expect(reason).toBeVisible();
      await expect(reason).toContainText('Set zero on every joint first (0 of 2 done).');
      await expect(reason).toContainText('press Set zero here in the connect wizard');
      await enableButton.click({ force: true, timeout: 5_000 }); // aria-disabled: says why, sends nothing
      const toast = page.locator('#toast');
      await expect(toast).toContainText('Set zero on every joint first');
      expect(count(sent, 'hw.enable')).toBe(0);
      const openZero = page.locator('#hw-open-zero');
      await expect(openZero).toBeVisible();
      await expect.poll(async () => (await openZero.boundingBox())?.height ?? 0).toBeGreaterThanOrEqual(44);
      await axe(page, '#hw-motion-note');

      // ---- Set zero here on each joint (motors off), in step ④ of the wizard ----
      await openZero.click();
      await expect(wizard).toBeVisible();
      await expect(page.locator('#cw-motors-reason')).toContainText('Set zero on every joint first (0 of 2 done).');
      await expect(page.locator('#cw-motors')).toBeDisabled();
      for (const joint of ['shoulder', 'elbow']) {
        await page.locator(`#cw-zero-${joint}`).click();
        await expect(page.locator(`#cw-zeroed-${joint}`)).toHaveText('Zero set');
      }
      expect(sent.filter((m) => m.type === 'hw.set_zero').map((m) => m.joint)).toEqual(['shoulder', 'elbow']);
      await expect(page.locator('#cw-motors-reason')).toHaveCount(0);
      await page.locator('#cw-next').click(); // Done
      await expect(wizard).toBeHidden();
      await expect(enableButton).toHaveAttribute('aria-disabled', 'false');
      await expect(reason).toBeHidden();
      await expect(openZero).toBeHidden();

      // Enable motors is reachable from the keyboard (Space stays STOP).
      await enableButton.focus();
      await expect(enableButton).toBeFocused();

      // ---- ③ enable: 25 % --------------------------------------------------
      await enable(page, frames);
      await expect(page.locator('#hw-motion-note')).toContainText('First moves are slow (25 %) for safety');
      await axe(page, 'header');
      await axe(page, '#hw-motion-note');
      await axe(page, '#status-bar');

      // ---- ④ IK: the target moves the robot (apply: true) ----------------
      const start = (await viewer(page)).measured;
      const iksBefore = sent.filter((m) => m.type === 'ik.solve' && m.apply === true).length;
      await setRange(page, '#slider-target-x', 0.22);
      await expect.poll(() => sent.filter((m) => m.type === 'ik.solve' && m.apply === true).length).toBeGreaterThan(iksBefore);
      await followsTo(page, (q) => maxDiff(q, start) > 0.05); // the ghost leads to the new target
      expect(maxDiff((await viewer(page)).measured, start)).toBeGreaterThan(0.05); // and the robot got there

      // ---- ④ FK: a joint slider moves the robot (joints.command) ---------
      await page.locator('#btn-mode-fk').click();
      const fkStart = (await viewer(page)).measured;
      const shoulderDeg = Math.round(fkStart[0]! / DEG) + 20;
      const commandsBefore = count(sent, 'joints.command');
      await setRange(page, '#slider-q1', shoulderDeg);
      await expect.poll(() => count(sent, 'joints.command')).toBeGreaterThan(commandsBefore);
      const command = sent.filter((m) => m.type === 'joints.command').at(-1)!;
      expect((command.q as number[])[0]).toBeCloseTo(shoulderDeg * DEG, 6);
      await followsTo(page, (q) => Math.abs(q[0]! - shoulderDeg * DEG) < 1e-6);

      // ---- ⑤ refused: past the shoulder's +150° limit ---------------------
      // The slider stops at the limit, so stretch it as a buggy client would.
      const accepted = (await viewer(page)).commanded!;
      await page.locator('#slider-q1').evaluate((el) => ((el as HTMLInputElement).max = '170'));
      await setRange(page, '#slider-q1', 170);
      await expect(toast).toContainText('Refused: that position is past a joint limit');
      await expect(toast).toContainText('shoulder');
      await expect(toast).toContainText('Nothing was sent to the robot.');
      await page.waitForTimeout(300);
      expect(maxDiff((await viewer(page)).commanded!, accepted)).toBeLessThan(1e-9); // nothing moved
      await expect(page.locator('#slider-q1')).not.toHaveValue('170'); // back to the accepted target
      await page.locator('#slider-q1').evaluate((el) => ((el as HTMLInputElement).max = '150'));

      // ---- ⑥ speed: raise it ------------------------------------------------
      await setRange(page, '#hw-speed-slider', 50, true);
      await expect.poll(() => sent.filter((m) => m.type === 'hw.speed').at(-1)?.fraction).toBe(0.5);
      await expect(page.locator('#hw-speed-value')).toHaveText('50 %');
      await expect(page.locator('#sb-motors')).toHaveText('Motors on · speed 50 %');

      // ---- ⑦ STOP by click: motion ends, the ghost hides -------------------
      let off = motionsOff(frames);
      let stops = count(sent, 'hw.stop');
      await page.locator('#btn-stop').click();
      await expect.poll(() => count(sent, 'hw.stop')).toBe(stops + 1);
      await stoppedAndLocked(page, frames, off);
      // A joint slider no longer commands anything.
      const commandsAfterStop = count(sent, 'joints.command');
      await page.locator('#slider-q1').evaluate((el) => {
        (el as HTMLInputElement).value = '0';
        el.dispatchEvent(new Event('input', { bubbles: true }));
      });
      await page.waitForTimeout(200);
      expect(count(sent, 'joints.command')).toBe(commandsAfterStop);

      // ---- ⑦ STOP by Space (focus on Enable motors: Space stops, doesn't click) ----
      await enable(page, frames); // needed again, and back at 25 %
      off = motionsOff(frames);
      stops = count(sent, 'hw.stop');
      const enables = count(sent, 'hw.enable');
      await enableButton.focus();
      await page.keyboard.press('Space');
      await expect.poll(() => count(sent, 'hw.stop')).toBe(stops + 1);
      await stoppedAndLocked(page, frames, off);
      expect(count(sent, 'hw.disable')).toBe(0);
      expect(count(sent, 'hw.enable')).toBe(enables);

      // ---- ⑧ a fault: Enable motors can't be pressed, and says why --------
      if (fake) {
        await enable(page, frames);
        off = motionsOff(frames);
        await fake.command('fault FOLLOWING_ERROR 0');
        await expect(page.locator('#fault-banner')).toContainText('FOLLOWING_ERROR');
        await stoppedAndLocked(page, frames, off); // a fault ends motion
        await expect(enableButton).toBeVisible();
        await expect(enableButton).toHaveAttribute('aria-disabled', 'true');
        await expect(reason).toBeVisible();
        await expect(reason).toContainText("Can't enable while a fault is latched");
        const enablesBefore = count(sent, 'hw.enable');
        // aria-disabled stays clickable (and focusable) for people; Playwright needs force.
        await enableButton.click({ force: true, timeout: 5_000 }); // says why, sends nothing
        await expect(toast).toContainText('fault is latched');
        expect(count(sent, 'hw.enable')).toBe(enablesBefore);
        await axe(page, 'header');
        await axe(page, '#hw-motion-note');
        // STOP still works.
        stops = count(sent, 'hw.stop');
        await page.keyboard.press('Space');
        await expect.poll(() => count(sent, 'hw.stop')).toBe(stops + 1);

        await page.locator('#fault-banner').getByRole('button', { name: /Clear fault/ }).click();
        await expect(page.locator('#fault-banner')).toBeHidden();
        await expect(reason).toBeHidden();
        // Cleared, but the motors stay off until Enable motors is pressed again.
        await expect(page.locator('#sb-motors')).toHaveText('Motors off');
        await enable(page, frames);
        await page.locator('#btn-stop').click();
        await expect(page.locator('#btn-enable-label')).toHaveText('Enable motors');
      } else {
        test.info().annotations.push({
          type: 'note',
          description: 'The in-process FakeDevice has no fault hook reachable from the browser; the pty run injects one.',
        });
      }

      // ---- leaving hardware mode hides Enable motors and the ghost ---------
      await page.locator('#btn-sim').click();
      await expect(page.locator('#mode-badge')).toHaveText('Simulation');
      await expect(enableButton).toBeHidden();
      await expect(page.locator('#hw-motion-note')).toBeHidden();
      expect((await viewer(page)).ghost.visible).toBe(false);
      await expect(page.locator('#btn-path-circle')).toBeEnabled();

      expect(errors).toEqual([]);
    } finally {
      await ctx.close();
      fake?.stop();
    }
  });
}
