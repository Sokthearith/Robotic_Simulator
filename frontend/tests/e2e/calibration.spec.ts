/**
 * Phase 7 area G against FakeDevice on a pseudo-terminal (a serial port),
 * each with its Phase 7 flags:
 *
 * 1. **Servo dialog** (P7-T20, SAFETY.md rule 12; `--servo 1`): *Enable
 *    motors* first shows a dialog naming the servo joint and its park angle;
 *    Cancel sends nothing more and the motors stay off; *Turn the motors on*
 *    resends `hw.enable` with `confirm_servos`. axe-clean.
 * 2. **Motor lab** (P7-T23; `--phase7 --backlash 0.69`): a pattern is refused
 *    before the bench confirmation, then runs; the encoder compare of its
 *    recording is shown in words; the graphs' window goes to 30 s.
 * 3. **Calibration wizard** (P7-T26; `--miswired --channels 4`): bench
 *    confirmation (both boxes) → wiring → direction → gear ratio → zero →
 *    travel limits → auto-tune → save, then "✓ calibrated". No calibration
 *    request goes out before `hw.bench.confirm`.
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';
import { spawn, type ChildProcessWithoutNullStreams } from 'node:child_process';
import path from 'node:path';
import { createInterface } from 'node:readline';

const ROBOT = 'two_link_arm'; // shoulder, elbow
const JOINTS = ['shoulder', 'elbow'];

type Frame = { type: string; [key: string]: unknown };

function backendPython(): string {
  if (process.env.ROBOTIC_SIMULATOR_PYTHON) return process.env.ROBOTIC_SIMULATOR_PYTHON;
  const cmd = process.env.ROBOTIC_SIMULATOR_CMD;
  return cmd && cmd.includes('/') ? path.join(path.dirname(cmd), 'python') : 'python3';
}

/**
 * A FakeDevice on a pseudo-terminal (a serial port, like a USB board), with
 * Phase 7 flags. Serial, not TCP: the calibration saves a new hardware profile,
 * which the backend starts only for serial devices.
 */
class PtyFake {
  private constructor(
    private readonly proc: ChildProcessWithoutNullStreams,
    readonly port: string,
  ) {}

  static async start(...args: string[]): Promise<PtyFake> {
    const proc = spawn(backendPython(), ['-m', 'robotic_simulator.hardware.devices.fake', '--pty', ...args], {
      stdio: 'pipe',
    });
    let stderr = '';
    proc.stderr.on('data', (d: Buffer) => (stderr += d.toString()));
    const lines = createInterface({ input: proc.stdout })[Symbol.asyncIterator]();
    const first = await Promise.race([
      lines.next(),
      new Promise<never>((_, reject) =>
        setTimeout(() => reject(new Error(`the pty FakeDevice did not start: ${stderr}`)), 15_000),
      ),
    ]);
    if (first.done || !first.value.startsWith('/')) throw new Error(`unexpected first line: ${String(first.value)} ${stderr}`);
    return new PtyFake(proc, first.value.trim());
  }

  stop(): void {
    this.proc.kill('SIGINT');
  }
}

function recordFrames(page: Page): { sent: Frame[]; received: Frame[] } {
  const frames = { sent: [] as Frame[], received: [] as Frame[] };
  page.on('websocket', (ws) => {
    const keep = (into: Frame[]) => (f: { payload: string | Buffer }) => {
      try {
        const m = JSON.parse(String(f.payload)) as Frame;
        if (m.type !== 'state' && m.type !== 'hw.telemetry') into.push(m);
      } catch {
        // not JSON
      }
    };
    ws.on('framesent', keep(frames.sent));
    ws.on('framereceived', keep(frames.received));
  });
  return frames;
}

async function axe(page: Page, include: string): Promise<void> {
  const result = await new AxeBuilder({ page }).include(include).analyze();
  await page.bringToFront();
  expect(result.violations.map((v) => `${v.id}: ${v.help} (${v.nodes.map((n) => n.target).join(', ')})`)).toEqual([]);
}

/** Open the wizard, connect to the pty FakeDevice, map both joints, zero them, Done; then hardware mode. */
async function connect(page: Page, fake: PtyFake): Promise<void> {
  await page.goto(`/?robot=${ROBOT}`);
  await expect(page.locator('#joint-telemetry-grid > div')).toHaveCount(2, { timeout: 20_000 });
  await page.locator('#btn-device').click();
  const wizard = page.locator('dialog.cw');
  await expect(wizard).toBeVisible();
  await expect(page.locator('#cw-refresh')).toBeEnabled();
  if (!(await page.locator('#cw-port-path').isVisible())) await page.locator('#cw-typed-port-summary').click();
  await page.locator('#cw-port-path').fill(fake.port);
  await page.locator('#cw-port-path-use').click();
  await page.locator('#cw-next').click(); // Connect
  await expect(wizard).toContainText('Firmware', { timeout: 15_000 });
  await page.locator('#cw-next').click(); // Next: map joints
  await expect(wizard).toContainText('shoulder');
  await page.locator('#cw-next').click(); // Save mapping
  await expect(page.locator('#cw-next')).toHaveText(/Done/);
  for (const joint of JOINTS) {
    const zero = page.locator(`#cw-zero-${joint}`);
    if (await zero.isVisible()) {
      await zero.click();
      await expect(page.locator(`#cw-zeroed-${joint}`)).toHaveText('Zero set');
    }
  }
  await page.locator('#cw-next').click(); // Done
  await expect(wizard).toBeHidden();
  await page.locator('#btn-hw').click();
  await expect(page.locator('#mode-badge')).toHaveText('Hardware', { timeout: 15_000 });
}

test('servo dialog: before every Enable motors, names the servo and its park angle (SAFETY.md rule 12)', async ({
  page,
}) => {
  const fake = await PtyFake.start('--servo', '1');
  try {
    const frames = recordFrames(page);
    const errors: string[] = [];
    page.on('pageerror', (e) => errors.push(String(e)));
    await connect(page, fake);

    const enables = () => frames.sent.filter((m) => m.type === 'hw.enable');
    const dialog = page.locator('#servo-dialog');
    await page.locator('#btn-enable').click();
    await expect(dialog).toBeVisible({ timeout: 15_000 });
    await expect(page.locator('#servo-list')).toContainText('jumps to its park angle');
    await expect(page.locator('#servo-list li[data-joint="elbow"]')).toBeVisible();
    await expect(page.locator('#servo-cancel')).toBeFocused(); // the safe choice
    await axe(page, '#servo-dialog');

    // Cancel: nothing more is sent, the motors stay off.
    await page.locator('#servo-cancel').click();
    await expect(dialog).toBeHidden();
    await expect(page.locator('#sb-motors')).toHaveText('Motors off');
    expect(enables()).toHaveLength(1);
    expect(enables()[0]!.confirm_servos).toBeUndefined();

    // Asked again, every time; confirming resends with the angles shown.
    await page.locator('#btn-enable').click();
    await expect(dialog).toBeVisible({ timeout: 15_000 });
    await page.locator('#servo-confirm').click();
    await expect(page.locator('#sb-motors')).toContainText('Motors on', { timeout: 15_000 });
    const confirmed = enables().at(-1)!;
    expect(Object.keys(confirmed.confirm_servos as Record<string, number>)).toEqual(['elbow']);
    expect(errors).toEqual([]);
  } finally {
    fake.stop();
  }
});

test('motor lab: bench first, a test pattern, the encoder compare of its recording', async ({ page }) => {
  const fake = await PtyFake.start('--phase7', '--backlash', '0.69');
  try {
    const frames = recordFrames(page);
    const errors: string[] = [];
    page.on('pageerror', (e) => errors.push(String(e)));
    await connect(page, fake);
    await page.locator('#btn-enable').click();
    await expect(page.locator('#sb-motors')).toContainText('Motors on', { timeout: 15_000 });

    // The Lab place, Advanced view: the graphs' window and the tuning panel's motor lab.
    await page.locator('#nav-lab').click();
    await expect(page.locator('html')).toHaveAttribute('data-place', 'lab');
    await page.locator('#btn-view').click();
    await page.locator('#tg-toggle').click();
    await page.locator('#tg-window').selectOption('30');
    await expect(page.locator('#tg-summary')).toContainText('last 30 s', { timeout: 15_000 });
    await page.locator('#tn-toggle').click();
    await expect(page.locator('#tn-lab')).toBeVisible();

    // No pattern before the bench confirmation: the button says why, nothing is sent.
    await expect(page.locator('#lab-start')).toHaveAttribute('aria-disabled', 'true');
    await expect(page.locator('#lab-start-reason')).toContainText('Confirm the bench');
    await page.locator('#lab-start').click({ force: true }); // aria-disabled: it says why, sends nothing
    expect(frames.sent.filter((m) => m.type === 'hw.pattern.start')).toHaveLength(0);
    await page.locator('#lab-onBench').check();
    await page.locator('#lab-estop').check();
    await page.locator('#lab-bench-confirm').click();
    await expect(page.locator('#lab-bench-ok')).toBeVisible({ timeout: 15_000 });
    await axe(page, '#tuning-panel');

    // Back and forth, 5°, 2 cycles of 2 s: it runs, then finishes by itself.
    await page.locator('#lab-kind').selectOption('back_and_forth');
    await page.locator('#lab-amplitude').fill('5');
    await page.locator('#lab-period').fill('2');
    await page.locator('#lab-cycles').fill('2');
    await page.locator('#lab-start').click();
    await expect(page.locator('#lab-pattern-state')).toContainText('running', { timeout: 15_000 });
    await expect(page.locator('#lab-pattern-state')).toContainText('finished', { timeout: 30_000 });
    const started = frames.sent.find((m) => m.type === 'hw.pattern.start')!;
    expect(started.amplitude as number).toBeLessThanOrEqual((15 * Math.PI) / 180);

    // The encoder compare of that recording.
    await expect(page.locator('#lab-compare')).toHaveAttribute('aria-disabled', 'false', { timeout: 15_000 });
    await page.locator('#lab-compare').click();
    await expect(page.locator('#lab-compare-result')).toBeVisible({ timeout: 15_000 });
    const backlash = Number(await page.locator('#lab-enc-backlash').getAttribute('data-value'));
    // Without a hardware profile that configures the joint encoder (encoder2), the
    // device reports pos2 = pos, so the browser alone can't show the 0.69°: the
    // backend's own tests check that value. Here: a real compare, shown in words.
    expect(Number.isFinite(backlash)).toBe(true);
    await expect(page.locator('#lab-enc-delta')).toContainText('Motor − joint');
    await expect(page.locator('#lab-enc-backlash')).toContainText('Backlash');
    expect(errors).toEqual([]);
  } finally {
    fake.stop();
  }
});

test('calibration wizard: bench → wiring → direction → gear → zero → limits → auto-tune → save, then ✓ calibrated', async ({
  page,
}) => {
  const fake = await PtyFake.start('--miswired', '--channels', '4');
  try {
    const frames = recordFrames(page);
    const errors: string[] = [];
    page.on('pageerror', (e) => errors.push(String(e)));
    await connect(page, fake);

    await expect(page.locator('#btn-calibrate')).toBeVisible();
    await page.locator('#btn-calibrate').click();
    const dialog = page.locator('#cal-dialog');
    await expect(dialog).toBeVisible();
    await expect(page.locator('#cal-step-heading')).toContainText('Safety');
    await axe(page, '#cal-dialog');

    // 1. Safety: both boxes; nothing calibrates before it.
    await page.locator('#cal-next').click({ force: true }); // aria-disabled: it says why
    await expect(page.locator('#cal-error')).toContainText('Confirm the bench');
    await page.locator('#cal-onBench').check();
    await page.locator('#cal-bench-confirm').click();
    await expect(page.locator('#cal-error')).toContainText('Tick both boxes');
    await page.locator('#cal-estop').check();
    await page.locator('#cal-bench-confirm').click();
    await expect(page.locator('#cal-step-heading')).toContainText('Wiring', { timeout: 15_000 });
    const firstCalib = frames.sent.findIndex((m) => m.type.startsWith('hw.calib.'));
    const bench = frames.sent.findIndex((m) => m.type === 'hw.bench.confirm');
    expect(firstCalib === -1 || firstCalib > bench).toBe(true);
    // The bench rules in plain words, on every moving step.
    await expect(dialog.locator('.cal-rules')).toContainText('at most 15°');
    await expect(dialog.locator('.cal-rules')).toContainText('25 %');

    // 2. Wiring: motors off, a short check (nobody turns the joint here, so it may find nothing).
    await page.locator('#cal-wiring-seconds').fill('2');
    await page.locator('#cal-wiring-run').click();
    await expect(page.locator('#cal-result-wiring')).toBeVisible({ timeout: 20_000 });
    await page.locator('#cal-next').click();

    // 3. Direction: a test move, then what we saw.
    await expect(page.locator('#cal-step-heading')).toContainText('Direction');
    await page.locator('#cal-direction-run').click();
    await expect(page.locator('#cal-result-direction')).toBeVisible({ timeout: 20_000 });
    await page.locator('#cal-observed-reversed').click();
    await expect(page.locator('#cal-result-direction')).toBeVisible({ timeout: 20_000 });
    await page.locator('#cal-next').click();

    // 4. Gear ratio: with a protractor (no joint encoder on this channel), 10° asked, 9.6° read.
    await expect(page.locator('#cal-step-heading')).toContainText('Gear ratio');
    await page.locator('#cal-protractor-move').fill('10');
    await page.locator('#cal-protractor-move-run').click();
    await expect(page.locator('#cal-result-protractor')).toBeVisible({ timeout: 20_000 });
    await page.locator('#cal-protractor-read').fill('9.6');
    await page.locator('#cal-protractor-send').click();
    await expect(page.locator('#cal-result-protractor')).toContainText(/ratio/i, { timeout: 20_000 });
    await page.locator('#cal-next').click();

    // 5. Zero: an incremental encoder here, so skip.
    await expect(page.locator('#cal-step-heading')).toContainText('Zero');
    await page.locator('#cal-next').click();

    // 6. Travel limits: motors off, mark the lower end where the joint is.
    await expect(page.locator('#cal-step-heading')).toContainText('Travel limits');
    await expect(page.locator('#cal-motors-state')).toContainText('Motors off');
    await page.locator('#cal-mark-lower').click();
    await expect(page.locator('#cal-result-mark_end')).toBeVisible({ timeout: 20_000 });
    await page.locator('#cal-next').click();

    // 7. Auto-tune (motors off: the backend drives the joint by itself): run, keep.
    await expect(page.locator('#cal-step-heading')).toContainText('Auto-tune');
    await page.locator('#cal-tune-run').click();
    await expect(page.locator('#cal-result-autotune')).toBeVisible({ timeout: 120_000 });
    if (await page.locator('#cal-tune-keep').isVisible()) await page.locator('#cal-tune-keep').click();
    await page.locator('#cal-next').click();

    // 8. Save: to the profile, then ✓ calibrated in the wizard and the status bar.
    await expect(page.locator('#cal-step-heading')).toContainText('Save');
    await expect(page.locator('#cal-summary')).toContainText('Gear ratio');
    await axe(page, '#cal-dialog');
    await page.locator('#cal-profile').fill('e2e-calibration');
    await page.locator('#cal-save').click();
    await expect(page.locator('#cal-saved')).toContainText('Saved to the profile', { timeout: 20_000 });
    await expect(page.locator('#cal-saved .cal-mark[data-joint="shoulder"]')).toBeVisible();
    await page.locator('#cal-done').click();
    await expect(dialog).toBeHidden();
    await expect(page.locator('#sb-calibrated')).toContainText('✓ calibrated: shoulder', { timeout: 5_000 });

    // No calibration move asked for more than 15°.
    for (const m of frames.sent.filter((f) => f.type === 'hw.calib.protractor' && typeof f.move === 'number')) {
      expect(Math.abs(m.move as number)).toBeLessThanOrEqual((15 * Math.PI) / 180 + 1e-9);
    }
    expect(errors).toEqual([]);
  } finally {
    fake.stop();
  }
});
