/**
 * Phase 2 "Done when" (docs/PLAN-phase-2.md, P2-T9): in the browser, against
 * FakeDevice in-process and on a pseudo-terminal serial port, a user lists
 * ports, connects, sees the board's identity and capabilities, maps joints to
 * channels, watches the link and telemetry, sees an injected fault in the
 * banner, clears it, presses STOP and disconnects.
 *
 * Also checked: STOP by `Space` and by click, in the controlling tab and in
 * an observer tab, always as `hw.stop` on the WebSocket; axe on the wizard,
 * the banner and the status bar.
 *
 * The pseudo-terminal run starts `python -m robotic_simulator.hardware.devices.fake --pty` (or
 * `$ROBOSIM_DEVICE_CMD --pty`, e.g. the firmware's native_device)
 * and injects the fault on its stdin. Set ROBOTIC_SIMULATOR_PYTHON if the
 * Python with the backend installed isn't next to ROBOTIC_SIMULATOR_CMD.
 * Pseudo-terminals need Linux or macOS.
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';
import { spawn, type ChildProcessWithoutNullStreams } from 'node:child_process';
import path from 'node:path';
import { createInterface, type Interface } from 'node:readline';

const ROBOT = 'two_link_arm'; // two joints: shoulder, elbow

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

/** A FakeDevice on a pseudo-terminal, with its stdin test hooks. */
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

  /** Run one stdin command; resolves with its `ok …` reply. */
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

/** Every WebSocket frame the page sent, parsed. */
function recordSent(page: Page): { type: string }[] {
  const sent: { type: string }[] = [];
  page.on('websocket', (ws) =>
    ws.on('framesent', (f) => {
      try {
        sent.push(JSON.parse(String(f.payload)) as { type: string });
      } catch {
        /* not ours */
      }
    }),
  );
  return sent;
}

const stops = (sent: { type: string }[]) => sent.filter((m) => m.type === 'hw.stop').length;

async function openApp(page: Page): Promise<void> {
  await page.goto(`/?robot=${ROBOT}`);
  // A second tab builds its own software-WebGL scene while the first keeps rendering: allow time.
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

/** Press Space with focus on `selector` and check one more hw.stop went out (and nothing was clicked). */
async function spaceStops(page: Page, sent: { type: string }[], selector: string): Promise<void> {
  const before = stops(sent);
  await page.locator(selector).focus();
  await page.keyboard.press('Space');
  await expect.poll(() => stops(sent)).toBe(before + 1);
}

for (const via of ['in-process', 'pseudo-terminal'] as const) {
  test(`Done when: connect, map, watch, fault, STOP and disconnect (${via} FakeDevice)`, async ({ browser }) => {
    test.skip(via === 'pseudo-terminal' && process.platform === 'win32', 'pseudo-terminals need Linux or macOS');
    const fake = via === 'pseudo-terminal' ? await PtyFake.start() : null;
    const ctx = await browser.newContext();
    try {
      const page = await ctx.newPage();
      const sent = recordSent(page);
      const errors: string[] = [];
      page.on('pageerror', (e) => errors.push(String(e)));
      await openApp(page);

      // ---- simulation: no device, no STOP ----------------------------------
      const bar = page.locator('#status-bar');
      await expect(bar).toContainText('Simulation');
      await expect(bar).toContainText('No device connected');
      await expect(page.locator('#btn-stop')).toBeHidden();
      await axe(page, '#status-bar');

      // ---- ① list ports, choose, connect -----------------------------------
      await page.locator('#btn-hw').click(); // no device yet: opens the wizard
      const wizard = page.locator('dialog.cw');
      await expect(wizard).toBeVisible();
      await expect(page.locator('#cw-refresh')).toBeEnabled(); // hw.ports.list answered
      expect(sent.some((m) => m.type === 'hw.ports.list')).toBe(true);
      await axe(page, 'dialog.cw');
      if (fake) {
        await page.locator('#cw-typed-port-summary').click();
        await page.locator('#cw-port-path').fill(fake.port);
        await page.locator('#cw-port-path-use').click();
      } else {
        await page.locator('#cw-port-fake').check();
      }
      await page.locator('#cw-next').click(); // Connect

      // ---- ② identity and capabilities -------------------------------------
      await expect(wizard).toContainText('Channels');
      await expect(wizard).toContainText('Firmware');
      await expect(wizard).toContainText('Watchdog');
      await expect(wizard).toContainText(fake ? fake.port : 'Simulated, inside the backend');
      await expect(page.locator('#cw-stop')).toBeVisible(); // STOP inside the modal too
      await axe(page, 'dialog.cw');
      await page.locator('#cw-next').click(); // Next: map joints

      // ---- ③ map joints to channels (pre-filled 0, 1) and save -------------
      await expect(wizard).toContainText('shoulder');
      await axe(page, 'dialog.cw');
      await page.locator('#cw-next').click(); // Save mapping
      await expect(page.locator('#cw-next')).toHaveText(/Done/);
      expect(sent.filter((m) => m.type === 'hw.map')).toHaveLength(2);
      await page.locator('#cw-next').click(); // Done: closes, and hardware mode starts

      // ---- hardware mode: link, telemetry, STOP ---------------------------
      await expect(wizard).toBeHidden();
      await expect(page.locator('#mode-badge')).toHaveText('Hardware');
      await expect(page.locator('#btn-hw')).toHaveAttribute('aria-pressed', 'true');
      await expect(page.locator('#hw-motion-note')).toBeVisible();
      await expect(bar).toContainText('you control it');
      await expect(bar).toContainText(/link ok \d+ ms/);
      await expect(bar.locator('[id^="sb-rate-"]')).toHaveText(/telemetry [1-9]\d* Hz/);
      await expect(bar).toContainText('0 faults');
      const stopButton = page.locator('#btn-stop');
      await expect(stopButton).toBeVisible();
      await expect(stopButton).toBeEnabled();
      await expect.poll(async () => (await stopButton.boundingBox())?.height ?? 0).toBeGreaterThanOrEqual(44); // polled: the toolbar may still be laying out after the wizard closes
      await axe(page, 'header');
      await axe(page, '#status-bar');

      // STOP by click and by Space; Space on a focused button stops and doesn't click it.
      let before = stops(sent);
      await stopButton.click();
      await expect.poll(() => stops(sent)).toBe(before + 1);
      await expect(page.locator('#toast')).toContainText('Stopped');
      const themeBefore = await page.locator('html').getAttribute('class');
      await spaceStops(page, sent, '#btn-theme-toggle');
      expect(await page.locator('html').getAttribute('class')).toBe(themeBefore);
      await spaceStops(page, sent, '#slider-target-x');

      // ---- an observer tab: sees the device, can STOP, can't take over ----
      const observer = await ctx.newPage();
      const observerSent = recordSent(observer);
      observer.on('pageerror', (e) => errors.push(`observer: ${String(e)}`));
      await openApp(observer);
      const observerBar = observer.locator('#status-bar');
      await expect(observerBar).toContainText('watching');
      await expect(observer.locator('#btn-stop')).toBeVisible();
      await spaceStops(observer, observerSent, 'body');
      before = stops(observerSent);
      await observer.locator('#btn-stop').click();
      await expect.poll(() => stops(observerSent)).toBe(before + 1);
      await observer.locator('#btn-hw').click(); // refused: HW_BUSY, in plain words
      await expect(observer.locator('#toast')).toContainText('controlled from another window or tab');
      await expect(observer.locator('#mode-badge')).toHaveText('Simulation');

      // ---- a fault: banner in both tabs, cleared by the controlling tab ---
      if (fake) {
        await fake.command('fault FOLLOWING_ERROR 0');
        const banner = page.locator('#fault-banner');
        await expect(banner).toBeVisible();
        await expect(banner).toHaveAttribute('role', 'alert');
        await expect(banner).toContainText('FOLLOWING_ERROR');
        await expect(banner).toContainText('channel 0 (shoulder)');
        await expect(banner).toContainText("couldn't keep up with its target");
        await expect(bar).toContainText('1 fault');
        await axe(page, '#fault-banner');
        // STOP still works with a fault latched, from the keyboard.
        await spaceStops(page, sent, 'body');

        const observerBanner = observer.locator('#fault-banner');
        await expect(observerBanner).toContainText('FOLLOWING_ERROR');
        await expect(observerBanner).toContainText('Clear it in the tab that controls this device');
        await expect(observerBanner.getByRole('button')).toHaveCount(0);

        await banner.getByRole('button', { name: /Clear fault/ }).click();
        await expect(banner).toBeHidden();
        await expect(observerBanner).toBeHidden();
        await expect(bar).toContainText('0 faults');
        expect(sent.some((m) => m.type === 'hw.clear_fault')).toBe(true);
      } else {
        test.info().annotations.push({
          type: 'note',
          description:
            'The in-process FakeDevice has no hook reachable from the browser; the fault is injected in the ' +
            'pseudo-terminal run (and in backend/tests/test_ws_hardware.py).',
        });
      }
      await observer.close();

      // ---- disconnect ------------------------------------------------------
      await page.locator('#btn-device').click(); // opens the wizard at ②
      await expect(wizard).toBeVisible();
      await page.locator('#cw-disconnect').click();
      await expect(wizard).toContainText('was disconnected');
      await page.keyboard.press('Escape');
      await expect(wizard).toBeHidden();
      await expect(page.locator('#mode-badge')).toHaveText('Simulation'); // control lost: back to simulation
      await expect(page.locator('#hw-motion-note')).toBeHidden();
      await expect(page.locator('#btn-stop')).toBeHidden();
      await expect(bar).toContainText('No device connected');
      // Space is not STOP without a device.
      before = stops(sent);
      await page.locator('body').focus();
      await page.keyboard.press('Space');
      await page.waitForTimeout(200);
      expect(stops(sent)).toBe(before);

      expect(errors).toEqual([]);
    } finally {
      await ctx.close();
      fake?.stop();
    }
  });
}
