/**
 * Phase 3 P3-T10 (docs/PLAN-phase-3.md, Step 5): connect wizard step ④
 * "Test and enable", against FakeDevice in-process and on a pseudo-terminal.
 *
 * Connect and map `two_link_arm`. The motors can't go on before every joint
 * has had *Set zero here* (SAFETY.md rule 8): the button says why and nothing
 * is sent. Zero both joints, turn the motors on for testing, jog the
 * shoulder +5° and see the measured change, answer "No, flip it" (disable,
 * then `hw.map` with the direction reversed), turn on and jog again (+5° in
 * joint terms), set a zero with the motors off, STOP by `Space` inside the
 * dialog, check the elbow, then *Enable motors*: the wizard closes with the
 * motors on. Axe on step ④, and no page errors.
 *
 * The pseudo-terminal run starts `python -m robotic_simulator.hardware.devices.fake --pty` (or
 * `$ROBOSIM_DEVICE_CMD --pty`, e.g. the firmware's native_device).
 * Set ROBOTIC_SIMULATOR_PYTHON if the Python with the backend installed isn't next
 * to ROBOTIC_SIMULATOR_CMD. Pseudo-terminals need Linux or macOS.
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Locator, type Page } from '@playwright/test';
import { spawn, type ChildProcessWithoutNullStreams } from 'node:child_process';
import path from 'node:path';
import { createInterface } from 'node:readline';

const ROBOT = 'two_link_arm'; // two joints: shoulder, elbow
const FIVE_DEG = (5 * Math.PI) / 180;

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

/** A FakeDevice on a pseudo-terminal (copied from hardware.spec.ts, without the stdin hooks). */
class PtyFake {
  private constructor(
    private readonly proc: ChildProcessWithoutNullStreams,
    readonly port: string,
  ) {}

  static async start(): Promise<PtyFake> {
    const [program, ...args] = deviceCommand();
    const proc = spawn(program, [...args, '--pty'], {
      stdio: 'pipe',
    });
    const lines = createInterface({ input: proc.stdout })[Symbol.asyncIterator]();
    const first = await Promise.race([
      lines.next(),
      new Promise<never>((_, reject) =>
        setTimeout(() => reject(new Error('the pty FakeDevice did not start')), 15_000),
      ),
    ]);
    if (first.done || !first.value.startsWith('/')) throw new Error(`unexpected first line: ${String(first.value)}`);
    return new PtyFake(proc, first.value.trim());
  }

  stop(): void {
    this.proc.kill('SIGINT');
  }
}

type Frame = { type: string; [key: string]: unknown };

/** Every WebSocket frame the page sent and received, parsed. */
function recordFrames(page: Page): { sent: Frame[]; received: Frame[] } {
  const frames = { sent: [] as Frame[], received: [] as Frame[] };
  const parse = (payload: string | Buffer): Frame | null => {
    try {
      return JSON.parse(String(payload)) as Frame;
    } catch {
      return null;
    }
  };
  page.on('websocket', (ws) => {
    ws.on('framesent', (f) => {
      const m = parse(f.payload);
      if (m) frames.sent.push(m);
    });
    ws.on('framereceived', (f) => {
      const m = parse(f.payload);
      if (m && m.type !== 'state' && m.type !== 'hw.telemetry') frames.received.push(m);
    });
  });
  return frames;
}

const ofType = (frames: Frame[], type: string) => frames.filter((m) => m.type === type);

/**
 * The dialog isn't rebuilt while nothing it shows changes: the same `#cw-motors`
 * node is still in the page a second later, through the `state` stream and `hw.status`.
 */
async function notRebuilt(page: Page): Promise<void> {
  const motors = await page.locator('#cw-motors').elementHandle();
  await page.waitForTimeout(1000);
  expect(await motors!.evaluate((el) => el.isConnected)).toBe(true);
  await motors!.dispose();
}

async function axe(page: Page, include: string): Promise<void> {
  const result = await new AxeBuilder({ page }).include(include).analyze();
  // axe finishes its run in a blank page of the same context, which leaves this page in
  // the background: Chromium then throttles its animation frames, and locator checks
  // (boundingBox, visible) can stall for seconds. Bring it back to the front.
  await page.bringToFront();
  expect(result.violations.map((v) => `${v.id}: ${v.help} (${v.nodes.map((n) => n.target).join(', ')})`)).toEqual([]);
}

/** A value as step ④ shows it ("+5.0°", "−4.9°", "—"), in display units. */
async function shown(locator: Locator): Promise<number> {
  const text = (await locator.textContent()) ?? '';
  return Number.parseFloat(text.replace('−', '-').replace('+', ''));
}

/** Jog a joint +5° and wait until the measured change is ≈ +5° (± 0.5°). Returns the position before. */
async function jogPlus(page: Page, frames: { sent: Frame[] }, joint: string): Promise<number> {
  const jogs = ofType(frames.sent, 'hw.jog').length;
  await page.locator(`#cw-jog-plus-${joint}`).click();
  await expect.poll(() => ofType(frames.sent, 'hw.jog').length).toBe(jogs + 1);
  const sent = ofType(frames.sent, 'hw.jog').at(-1)!;
  expect(sent.joint).toBe(joint);
  expect(sent.delta as number).toBeCloseTo(FIVE_DEG, 4);
  // The question shows once the measured position reached the target.
  await expect(page.locator(`#cw-yes-${joint}`)).toBeVisible({ timeout: 10_000 });
  const change = await shown(page.locator(`#cw-jog-change-${joint}`));
  expect(Math.abs(change - 5)).toBeLessThanOrEqual(0.5);
  await expect(page.locator('#cw-live')).toContainText('moved');
  return shown(page.locator(`#cw-jog-before-${joint}`));
}

for (const via of ['in-process', 'pseudo-terminal'] as const) {
  test(`wizard step ④: jog, flip, zero, enable (${via} FakeDevice)`, async ({ browser }) => {
    test.skip(via === 'pseudo-terminal' && process.platform === 'win32', 'pseudo-terminals need Linux or macOS');
    const fake = via === 'pseudo-terminal' ? await PtyFake.start() : null;
    const ctx = await browser.newContext();
    try {
      const page = await ctx.newPage();
      const frames = recordFrames(page);
      const errors: string[] = [];
      page.on('pageerror', (e) => errors.push(String(e)));
      await page.goto(`/?robot=${ROBOT}`);
      await expect(page.locator('#joint-telemetry-grid > div')).toHaveCount(2, { timeout: 20_000 });

      // ---- 1. connect, map, step ④ -----------------------------------------
      await page.locator('#btn-hw').click(); // no device yet: opens the wizard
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
      await expect(wizard).toContainText('Firmware');
      await page.locator('#cw-next').click(); // Next: map joints
      await expect(wizard).toContainText('shoulder');
      await page.locator('#cw-next').click(); // Save mapping
      await expect(wizard).toContainText('First give each joint its zero');
      await notRebuilt(page); // motors off: telemetry and hw.status only
      await expect(wizard).toContainText('E-stop');
      await expect(page.locator('#cw-row-shoulder')).toBeVisible();
      await expect(page.locator('#cw-row-elbow')).toBeVisible();
      await expect(page.locator('#cw-jog-plus-shoulder')).toBeDisabled(); // motors off
      await expect(page.locator('#cw-next')).toHaveText('Done');

      // ---- 2. no zeros yet: the motors can't go on, and it says why ---------
      const motors = page.locator('#cw-motors');
      await expect(motors).toBeDisabled();
      await expect(motors).toHaveAttribute('aria-describedby', 'cw-motors-reason');
      await expect(page.locator('#cw-motors-reason')).toContainText('Set zero on every joint first (0 of 2 done).');
      await expect(page.locator('#cw-zeroed-shoulder')).toHaveText('Zero not set');
      await axe(page, 'dialog.cw');
      expect(ofType(frames.sent, 'hw.enable')).toHaveLength(0);

      // ---- 3. Set zero here on each joint, motors off -------------------------
      await page.locator('#cw-zero-shoulder').click();
      await expect(page.locator('#cw-row-shoulder')).toContainText('Zero set: Shoulder reads 0.0°');
      await expect(page.locator('#cw-zeroed-shoulder')).toHaveText('Zero set');
      await expect(page.locator('#cw-motors-reason')).toContainText('(1 of 2 done)');
      await expect(motors).toBeDisabled();
      await page.locator('#cw-zero-elbow').click();
      await expect(page.locator('#cw-zeroed-elbow')).toHaveText('Zero set');
      await expect(page.locator('#cw-motors-reason')).toHaveCount(0);
      expect(ofType(frames.sent, 'hw.set_zero').map((m) => m.joint)).toEqual(['shoulder', 'elbow']);
      expect(ofType(frames.received, 'hw.zeroed')).toEqual([
        expect.objectContaining({ joint: 'shoulder', channel: 0, value: 0 }),
        expect.objectContaining({ joint: 'elbow', channel: 1, value: 0 }),
      ]);

      // ---- 4. turn the motors on (hardware mode first) ----------------------
      await expect(motors).toBeEnabled();
      await expect.poll(async () => (await motors.boundingBox())?.height ?? 0).toBeGreaterThanOrEqual(44); // the dialog may redraw it
      await motors.click();
      await expect(motors).toHaveText('Turn motors off');
      expect(frames.sent.map((m) => m.type).filter((t) => t === 'session.set_mode' || t === 'hw.enable')).toEqual([
        'session.set_mode',
        'hw.enable',
      ]);
      await expect(page.locator('#mode-badge')).toHaveText('Hardware'); // the shell followed session.mode
      await expect(page.locator('#cw-jog-now-shoulder')).not.toHaveText('—');
      await notRebuilt(page); // motors on, holding still: the 30 Hz state stream changes nothing shown

      // ---- 5. jog the shoulder +5°: measured change ≈ +5° ------------------
      await jogPlus(page, frames, 'shoulder');
      await expect.poll(async () => (await page.locator('#cw-jog-plus-shoulder').boundingBox())?.height ?? 0).toBeGreaterThanOrEqual(44); // the dialog may redraw it
      await axe(page, 'dialog.cw'); // with the question showing

      // ---- 6. "No, flip it": disable, then hw.map with direction −1 --------
      const enables = ofType(frames.sent, 'hw.enable').length;
      const disables = ofType(frames.sent, 'hw.disable').length;
      const maps = ofType(frames.sent, 'hw.map').length;
      await page.locator('#cw-no-shoulder').click();
      await expect(page.locator('#cw-row-shoulder')).toContainText('Direction flipped');
      await expect(motors).toHaveText('Turn on motors for testing');
      expect(ofType(frames.sent, 'hw.disable')).toHaveLength(disables + 1);
      const map = ofType(frames.sent, 'hw.map').slice(maps);
      expect(map).toHaveLength(1);
      expect(map[0]).toMatchObject({ joint: 'shoulder', channel: 0, direction: -1 });
      const order = frames.sent.map((m) => m.type);
      expect(order.lastIndexOf('hw.disable')).toBeLessThan(order.lastIndexOf('hw.map'));
      expect(ofType(frames.sent, 'hw.enable')).toHaveLength(enables); // never re-enabled on its own
      await expect(page.locator('#cw-row-shoulder')).toContainText('reversed');
      await expect(motors).toBeFocused(); // the next step for a keyboard user
      await expect(page.locator('#cw-zeroed-shoulder')).toHaveText('Zero set'); // same channel: the zero holds

      // ---- 7. enable again, jog: ≈ +5° again in joint terms ----------------
      await motors.click();
      await expect(motors).toHaveText('Turn motors off');
      // Reversed, the shoulder now reads about −5°.
      await expect.poll(() => shown(page.locator('#cw-jog-now-shoulder'))).toBeLessThan(-4.5);
      const before = await jogPlus(page, frames, 'shoulder');
      expect(before).toBeLessThan(-4.5);
      await page.locator('#cw-yes-shoulder').click();
      await expect(page.locator('#cw-checked-shoulder')).toBeVisible();

      // ---- 8. set zero again: refused with the motors on, done with them off -----
      const zeros = ofType(frames.sent, 'hw.set_zero').length;
      await page.locator('#cw-zero-shoulder').click();
      await expect(page.locator('#cw-row-shoulder')).toContainText('A zero can only be set with the motors off.');
      expect(ofType(frames.sent, 'hw.set_zero')).toHaveLength(zeros);
      await axe(page, 'dialog.cw'); // with the hint showing
      await page.locator('#cw-zero-off-shoulder').click();
      await expect(motors).toHaveText('Turn on motors for testing');
      await page.locator('#cw-zero-shoulder').click();
      await expect(page.locator('#cw-row-shoulder')).toContainText('Zero set: Shoulder reads 0.0°');
      expect(ofType(frames.sent, 'hw.set_zero').slice(zeros)).toEqual([expect.objectContaining({ joint: 'shoulder' })]);
      expect(ofType(frames.received, 'hw.zeroed').at(-1)).toEqual(
        expect.objectContaining({ joint: 'shoulder', channel: 0, value: 0 }),
      );

      // ---- STOP and Space still work inside the dialog ----------------------
      await motors.click();
      await expect(motors).toHaveText('Turn motors off');
      const stops = ofType(frames.sent, 'hw.stop').length;
      const jogs = ofType(frames.sent, 'hw.jog').length;
      await page.locator('#cw-jog-plus-elbow').focus();
      await page.keyboard.press('Space');
      await expect.poll(() => ofType(frames.sent, 'hw.stop').length).toBe(stops + 1);
      expect(ofType(frames.sent, 'hw.jog')).toHaveLength(jogs); // Space stopped, it didn't click
      await expect(wizard).toContainText('The motors turned off');
      await expect(motors).toHaveText('Turn on motors for testing');

      // ---- the elbow ----------------------------------------------------------
      await motors.click();
      await expect(motors).toHaveText('Turn motors off');
      await jogPlus(page, frames, 'elbow');
      await page.locator('#cw-yes-elbow').click();
      await expect(page.locator('#cw-checked-elbow')).toBeVisible();

      // ---- 9. Enable motors: the wizard closes, motors on -------------------
      const next = page.locator('#cw-next');
      await expect(next).toHaveText('Enable motors');
      await expect.poll(async () => (await next.boundingBox())?.height ?? 0).toBeGreaterThanOrEqual(44); // the dialog may redraw it
      await axe(page, 'dialog.cw'); // every row checked
      const motions = ofType(frames.received, 'hw.motion').length;
      await next.click();
      await expect(wizard).toBeHidden();
      await expect.poll(() => ofType(frames.received, 'hw.motion').length).toBeGreaterThan(motions);
      expect(ofType(frames.received, 'hw.motion').at(-1)).toMatchObject({ enabled: true, speed: 0.25 });
      await expect(page.locator('#mode-badge')).toHaveText('Hardware');

      // Leave the motors off for the next test.
      await page.locator('#btn-stop').click();
      await expect.poll(() => ofType(frames.received, 'hw.motion').at(-1)?.enabled).toBe(false);

      // ---- 10. no page errors -----------------------------------------------
      expect(errors).toEqual([]);
    } finally {
      await ctx.close();
      fake?.stop();
    }
  });
}
