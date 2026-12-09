/**
 * Phase 5 P5-T8 (Phase 5 plan, Step 5): the tuning panel against a
 * FakeDevice with the PID plant (`--plant`, P5-T4), connected over TCP
 * through the connect wizard (the in-process fake has no plant).
 *
 * Basic mode hides the panel; Advanced shows it collapsed. Open it: the empty
 * state's action opens the wizard. Connect, map `two_link_arm`, enable the
 * motors. The gain fields are the channel's `gains` capability. A negative
 * gain is refused locally (nothing sent). The plant's defaults, never sent
 * before, ask to confirm ("unknown, the board's default"); then a 10x `ki`
 * on the elbow (no confirm): a step overshoots > 10 %; *Restore previous gains*
 * puts the defaults back in one click → < 5 %. Record 2 s (it stops by itself) and
 * download the CSV. Fit the position model to the step's recording → R².
 * Then a fresh board (the fake replaced, reconnected): the panel shows,
 * prefills and resends none of the old board's gains (P5-H2).
 * axe finds nothing in the panel (and the confirm dialog), in both themes;
 * every control is reachable by keyboard.
 *
 * Until the tuning API (P5-T6) lands, the backend answers `NOT_AVAILABLE` to
 * `hw.gains`: that test checks it first, with one raw `hw.gains`, and skips.
 * The first test needs no tuning API and always runs: Basic / Advanced, the
 * empty state, the gain fields from the capabilities, the local checks (a bad
 * gain or a step over 5° sends nothing), the reasons a button can't be used,
 * axe in both themes and the Tab order.
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';
import { readFile } from 'node:fs/promises';
import { TcpFake } from './tcpFake';

const ROBOT = 'two_link_arm'; // two joints: shoulder, elbow
const CSV_HEADER = 't,joint,channel,pos,vel,cur,err,out,target';
/** What FakeDevice `--plant` lists for each channel, and its defaults (`sim_plant.DEFAULT_GAINS`). */
const PLANT_GAINS = ['kp', 'ki', 'kd', 'i_max'];
const DEFAULTS: Record<string, string> = { kp: '2.7', ki: '2', kd: '0.067', i_max: '0.2' };
/**
 * 10x the default `ki` (and a wider `i_max`): the integral winds up during the
 * ramped step (ADR-0013) and carries the joint past the target (~17 %). A high
 * `kp` doesn't: the ramp keeps its overshoot near 1 %. 10x is not *more* than
 * 10x, so no confirm.
 */
const HIGH_I: Record<string, string> = { ki: '20', i_max: '1' };
/** The step test's joint. */
const JOINT = 'elbow';

type Frame = { type: string; [key: string]: unknown };

/** Every WebSocket frame the page sent and received (not the 30-60 Hz streams), parsed. */
function recordFrames(page: Page): { sent: Frame[]; received: Frame[] } {
  const frames = { sent: [] as Frame[], received: [] as Frame[] };
  page.on('websocket', (ws) => {
    const keep = (into: Frame[]) => (f: { payload: string | Buffer }) => {
      try {
        const m = JSON.parse(String(f.payload)) as Frame;
        // Not the streams, and not probeGains' own socket.
        const probe = [m.id, m.re].some((v) => typeof v === 'string' && v.startsWith('probe-'));
        if (m.type !== 'state' && m.type !== 'hw.telemetry' && !probe) into.push(m);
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
  // axe finishes in a blank page of the same context, leaving this one in the background: bring it back.
  await page.bringToFront();
  expect(result.violations.map((v) => `${v.id}: ${v.help} (${v.nodes.map((n) => n.target).join(', ')})`)).toEqual([]);
}

/** One raw `hw.gains` on a session of its own: the error code (or reply type) the backend answers. */
async function probeGains(page: Page): Promise<string> {
  return page.evaluate(
    () =>
      new Promise<string>((resolve) => {
        const ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
        const timer = setTimeout(() => {
          ws.close();
          resolve('TIMEOUT');
        }, 15_000);
        ws.onopen = () => {
          ws.send(JSON.stringify({ v: 1, id: 'probe-1', type: 'session.hello', client: 'e2e-probe', version: '0' }));
          ws.send(JSON.stringify({ v: 1, id: 'probe-2', type: 'hw.gains', joint: 'probe', gains: { probe: 1 } }));
        };
        ws.onmessage = (ev) => {
          const m = JSON.parse(String(ev.data)) as { re?: string; type: string; code?: string };
          if (m.re !== 'probe-2') return;
          clearTimeout(timer);
          ws.close();
          resolve(m.type === 'error' ? (m.code ?? 'error') : m.type);
        };
        ws.onerror = () => {
          clearTimeout(timer);
          resolve('SOCKET_ERROR');
        };
      }),
  );
}

/** The ids of the panel's controls a Tab walk reaches, from the header button on. */
async function tabWalk(page: Page): Promise<string[]> {
  await page.locator('#tn-toggle').focus();
  const seen: string[] = [];
  for (let i = 0; i < 60; i++) {
    const id = await page.evaluate(() => {
      const el = document.activeElement;
      return el && document.getElementById('tuning-panel')?.contains(el) ? el.id || el.tagName : null;
    });
    if (id === null) break;
    seen.push(id);
    await page.keyboard.press('Tab');
  }
  return seen;
}

/** Through the open connect wizard: connect to the TCP FakeDevice, map both joints, Done. */
async function connectOverTcp(page: Page, fake: TcpFake): Promise<void> {
  const wizard = page.locator('dialog.cw');
  // The wizard remembers an open Network section from the last connect: open it only when closed.
  if (!(await page.locator('#cw-net-host').isVisible())) await page.locator('#cw-network-summary').click();
  await page.locator('#cw-net-host').fill(fake.host);
  await page.locator('#cw-net-port').fill(String(fake.port));
  await page.locator('#cw-net-use').click();
  await page.locator('#cw-next').click(); // Connect
  // The network notice comes on the first network connect only.
  const accept = page.locator('#cw-net-accept');
  const identified = async () => ((await wizard.textContent()) ?? '').includes('Firmware');
  await expect.poll(async () => (await accept.isVisible()) || (await identified()), { timeout: 15_000 }).toBe(true);
  if (await accept.isVisible()) await accept.click();
  await expect(wizard).toContainText('Firmware', { timeout: 15_000 });
  await page.locator('#cw-next').click(); // Next: map joints
  await expect(wizard).toContainText('shoulder');
  await page.locator('#cw-next').click(); // Save mapping
  await expect(page.locator('#cw-next')).toHaveText(/Done/);
  // Set zero here on each joint: Enable motors waits for it (SAFETY.md rule 8).
  for (const joint of ['shoulder', 'elbow']) {
    await page.locator(`#cw-zero-${joint}`).click();
    await expect(page.locator(`#cw-zeroed-${joint}`)).toHaveText('Zero set');
  }
  await page.locator('#cw-next').click(); // Done
  await expect(wizard).toBeHidden();
}

/** Run a step and wait for its result on the page: the overshoot (%). */
async function step(page: Page, delta: string, frames: { received: Frame[] }): Promise<number> {
  const before = frames.received.filter((m) => m.type === 'hw.step_result').length;
  await page.locator('#tn-step-delta').fill(delta);
  await page.locator('#tn-step-run').click();
  await expect
    .poll(() => frames.received.filter((m) => m.type === 'hw.step_result').length, { timeout: 30_000 })
    .toBe(before + 1);
  const result = frames.received.filter((m) => m.type === 'hw.step_result').at(-1)!;
  const id = (result.recording as { id: string }).id;
  await expect(page.locator('#tn-step-result')).toHaveAttribute('data-recording', id);
  return Number(await page.locator('#tn-metric-overshoot').getAttribute('data-value'));
}

test('tuning panel: Advanced only, follows the capabilities, axe and keyboard (no tuning API needed)', async ({
  page,
}) => {
  const fake = await TcpFake.start('--plant');
  try {
    const frames = recordFrames(page);
    const errors: string[] = [];
    page.on('pageerror', (e) => errors.push(String(e)));
    await page.goto(`/?robot=${ROBOT}#/lab`); // the dock and the panel live in the Lab place (Phase 8)
    await expect(page.locator('#joint-telemetry-grid > div')).toHaveCount(2, { timeout: 20_000 });

    // Basic hides it; Advanced shows it collapsed; the empty state offers the wizard.
    const panel = page.locator('#tuning-panel');
    await expect(panel).toBeHidden();
    await page.locator('#btn-view').click();
    await expect(panel).toBeVisible();
    await expect(page.locator('#tn-toggle')).toHaveAttribute('aria-expanded', 'false');
    await page.locator('#tn-toggle').click();
    await expect(page.locator('#tn-empty-text')).toContainText('Tuning needs a device');
    await axe(page, '#tuning-panel');
    await page.locator('#tn-empty-action').click();
    await expect(page.locator('dialog.cw')).toBeVisible();
    await connectOverTcp(page, fake);

    // The gain fields are the channel's `gains`; nothing is named by the UI itself.
    await expect(page.locator('#tn-joint')).toHaveValue('shoulder');
    const names = await page
      .locator('#tn-gains input')
      .evaluateAll((els) => els.map((e) => (e as HTMLElement).dataset.gain));
    expect(names).toEqual(PLANT_GAINS);
    await expect(page.locator('#tn-pid-off')).toBeHidden();
    await page.locator('#tn-joint').selectOption('elbow');
    await expect(page.locator('#tn-joint-note')).toContainText('channel 1');
    await page.locator('#tn-joint').selectOption('shoulder');

    // Checked locally: nothing is sent.
    await page.locator('#tn-gain-kd').fill('abc');
    await page.locator('#tn-apply').click();
    await expect(page.locator('#tn-pid-msg')).toContainText('kd: type a number');
    expect(frames.sent.filter((m) => m.type === 'hw.gains')).toHaveLength(0);
    await page.locator('#tn-gain-kd').fill('');

    // The step test needs the motors; a fit needs a recording: each says why.
    await expect(page.locator('#tn-step-run')).toHaveAttribute('aria-disabled', 'true');
    await expect(page.locator('#tn-step-run-reason')).toContainText('Turn the motors on first');
    await expect(page.locator('label[for="tn-step-delta"]')).toContainText('degrees');
    await page.locator('#tn-step-delta').fill('9');
    await expect(page.locator('#tn-fit-run')).toHaveAttribute('aria-disabled', 'true');
    await expect(page.locator('#tn-fit-run-reason')).toContainText('first');
    await expect(page.locator('#tn-rec-stop')).toHaveAttribute('aria-disabled', 'true');
    await expect(page.locator('#tn-rec-empty')).toBeVisible();
    await page.locator('#btn-hw').click();
    await expect(page.locator('#mode-badge')).toHaveText('Hardware', { timeout: 15_000 });
    await page.locator('#btn-enable').click();
    await expect(page.locator('#tn-step-run')).toHaveAttribute('aria-disabled', 'false', { timeout: 15_000 });
    await page.locator('#tn-step-run').click(); // 9° is over the 5° a step may move
    await expect(page.locator('#tn-step-msg')).toContainText('at most 5°');
    expect(frames.sent.filter((m) => m.type === 'hw.step')).toHaveLength(0);

    await axe(page, '#tuning-panel');
    await page.locator('#btn-theme-toggle').click(); // light
    await axe(page, '#tuning-panel');

    const walk = await tabWalk(page);
    for (const id of [
      'tn-toggle',
      'tn-joint',
      ...PLANT_GAINS.map((n) => `tn-gain-${n}`),
      'tn-apply',
      'tn-step-delta',
      'tn-step-run',
      'tn-rec-seconds',
      'tn-rec-start',
      'tn-rec-stop',
      'tn-fit-model',
      'tn-fit-recording',
      'tn-fit-run',
    ]) {
      expect(walk).toContain(id);
    }

    await page.locator('#btn-view').click();
    await expect(panel).toBeHidden();
    expect(errors).toEqual([]);
  } finally {
    fake.stop();
  }
});

test('tuning panel: gains with confirm, step test, recordings and CSV, model fit (FakeDevice with the PID plant)', async ({
  browser,
}) => {
  const ctx = await browser.newContext({ acceptDownloads: true });
  let fake: TcpFake | null = null;
  try {
    const page = await ctx.newPage();
    const frames = recordFrames(page);
    const errors: string[] = [];
    page.on('pageerror', (e) => errors.push(String(e)));
    await page.goto(`/?robot=${ROBOT}#/lab`); // the dock and the panel live in the Lab place (Phase 8)
    await expect(page.locator('#joint-telemetry-grid > div')).toHaveCount(2, { timeout: 20_000 });

    const probe = await probeGains(page);
    test.skip(
      probe === 'NOT_AVAILABLE',
      "the backend answers NOT_AVAILABLE to hw.gains: the tuning API (P5-T6) isn't on this branch yet",
    );

    fake = await TcpFake.start('--plant');

    // ---- 1. Basic by default: no panel. Advanced: the panel, collapsed --------
    const panel = page.locator('#tuning-panel');
    const view = page.locator('#btn-view');
    await expect(view).toHaveAttribute('aria-pressed', 'false');
    await expect(panel).toBeHidden();
    await view.click();
    await expect(panel).toBeVisible();
    const toggle = page.locator('#tn-toggle');
    await expect(toggle).toHaveAttribute('aria-expanded', 'false');
    await expect(page.locator('#tn-body')).toBeHidden();
    await toggle.focus();
    await page.keyboard.press('Enter');
    await expect(toggle).toHaveAttribute('aria-expanded', 'true');

    // ---- 2. the empty state's action opens the wizard: connect over TCP -------
    await expect(page.locator('#tn-empty-text')).toContainText('Tuning needs a device');
    await axe(page, '#tuning-panel');
    await page.locator('#tn-empty-action').click();
    const wizard = page.locator('dialog.cw');
    await expect(wizard).toBeVisible();
    await connectOverTcp(page, fake);

    // ---- 3. the gain fields are the channel's capability; the step needs motors -
    await expect(page.locator('#tn-joint')).toHaveValue('shoulder');
    const names = await page
      .locator('#tn-gains input')
      .evaluateAll((els) => els.map((e) => (e as HTMLElement).dataset.gain));
    expect(names).toEqual(PLANT_GAINS);
    await expect(page.locator('#tn-applied')).toContainText('Nothing applied from this tab yet');
    await expect(page.locator('#tn-step-run')).toHaveAttribute('aria-disabled', 'true');
    await expect(page.locator('#tn-step-run-reason')).toContainText('Turn the motors on first');
    await page.locator('#btn-hw').click();
    await expect(page.locator('#mode-badge')).toHaveText('Hardware', { timeout: 15_000 });
    await page.locator('#btn-enable').click();
    await expect(page.locator('#tn-step-run')).toHaveAttribute('aria-disabled', 'false', { timeout: 15_000 });
    await page.locator('#tn-joint').selectOption(JOINT);
    await expect(page.locator('#tn-joint-note')).toContainText('channel 1');

    // ---- 4. checked locally: a negative gain sends nothing ---------------------
    await page.locator('#tn-gain-kp').fill('-1');
    await page.locator('#tn-apply').click();
    await expect(page.locator('#tn-pid-msg')).toContainText("kp: a gain can't be negative");
    await expect(page.locator('#tn-gain-kp')).toHaveAttribute('aria-invalid', 'true');
    expect(frames.sent.filter((m) => m.type === 'hw.gains')).toHaveLength(0);

    // ---- 5. the defaults, never sent before: the backend asks to confirm -------
    for (const [name, value] of Object.entries(DEFAULTS)) await page.locator(`#tn-gain-${name}`).fill(value);
    await page.locator('#tn-apply').click();
    const dialog = page.locator('#tn-confirm');
    await expect(dialog).toBeVisible({ timeout: 15_000 });
    await expect(page.locator('#tn-confirm-list')).toContainText(
      `kp: from unknown, the board's default, to ${DEFAULTS.kp}`,
    );
    await expect(page.locator('#tn-confirm-cancel')).toBeFocused(); // the safe choice
    await axe(page, '#tuning-panel');
    await page.locator('#tn-confirm-send').click();
    await expect(dialog).toBeHidden();
    for (const [name, value] of Object.entries(DEFAULTS)) {
      await expect(page.locator('#tn-applied')).toContainText(`${name} ${Number(value)}`, { timeout: 15_000 });
    }
    await expect(page.locator('#tn-restore-box')).toBeHidden(); // nothing earlier to go back to

    // ---- 5b. a high ki: 10x, not more, so no confirm --------------------------
    for (const [name, value] of Object.entries(HIGH_I)) await page.locator(`#tn-gain-${name}`).fill(value);
    await page.locator('#tn-apply').click();
    await expect(page.locator('#tn-applied')).toContainText(`ki ${Number(HIGH_I.ki)}`, { timeout: 15_000 });
    await expect(dialog).toBeHidden();
    const sentGains = frames.sent.filter((m) => m.type === 'hw.gains');
    expect(sentGains.map((m) => m.confirm ?? false)).toEqual([false, true, false]);
    await expect(page.locator('#tn-restore-note')).toContainText(
      `Before the last change: kp ${Number(DEFAULTS.kp)} · ki ${Number(DEFAULTS.ki)}`,
    );

    // ---- 6. a step with the high ki overshoots > 10 % -------------------------
    const high = await step(page, '5', frames);
    expect(high).toBeGreaterThan(10);
    await expect(page.locator('#tn-metric-overshoot')).toHaveText(
      /^Overshoot \d+(\.\d)? % \(the joint went \d+(\.\d+)?° past the target\)$/,
    );
    await expect(page.locator('#tn-metric-settling')).toContainText('Settling time');
    await expect(page.locator('#tn-step-chart canvas').first()).toBeVisible();

    // ---- 7. the defaults back in one click: < 5 % -----------------------------
    await page.locator('#tn-restore').click();
    await expect(page.locator('#tn-applied')).toContainText(`ki ${Number(DEFAULTS.ki)}`, { timeout: 15_000 });
    expect(frames.sent.filter((m) => m.type === 'hw.gains').at(-1)!.gains).toEqual({
      ki: Number(DEFAULTS.ki),
      i_max: Number(DEFAULTS.i_max),
    });
    await expect(page.locator('#tn-gain-ki')).toHaveValue(String(Number(DEFAULTS.ki)));
    await expect(page.locator('#tn-restore-box')).toBeHidden(); // it doesn't offer the bad gains back
    const calm = await step(page, '-5', frames);
    console.log(`overshoot: ${high.toFixed(1)} % with the high ki, ${calm.toFixed(1)} % with the defaults`);
    expect(calm).toBeLessThan(5);
    await axe(page, '#tuning-panel');

    // ---- 8. record 2 s: it stops by itself; download the CSV ------------------
    const autoStops = () =>
      frames.received.filter(
        (m) =>
          m.type === 'hw.recording' &&
          m.re === undefined &&
          (m.recording as { recording: boolean }).recording === false,
      ).length;
    await page.locator('#tn-rec-seconds').fill('2');
    await page.locator('#tn-rec-start').click();
    await expect(page.locator('#tn-rec-list li').first()).toContainText('recording…');
    await expect.poll(autoStops, { timeout: 15_000 }).toBe(1);
    const first = page.locator('#tn-rec-list li').first();
    await expect(first).not.toContainText('recording…');
    const link = first.locator('a', { hasText: 'Download CSV' });
    const [download] = await Promise.all([page.waitForEvent('download'), link.click()]);
    expect(download.suggestedFilename()).toMatch(/\.csv$/);
    const lines = (await readFile((await download.path())!, 'utf8')).trimEnd().split('\n');
    const header = lines.findIndex((l) => !l.startsWith('#'));
    expect(lines[header]).toBe(CSV_HEADER);
    expect(lines.length - header - 1).toBeGreaterThan(100); // 2 s of two joints

    // ---- 9. fit the position model to the step's recording → R² --------------
    const lastStep = frames.received.filter((m) => m.type === 'hw.step_result').at(-1)!;
    const stepRecording = (lastStep.recording as { id: string }).id;
    await page.locator('#tn-fit-model').selectOption('dc_motor');
    await page.locator('#tn-fit-recording').selectOption(stepRecording);
    await page.locator('#tn-fit-run').click();
    await expect(page.locator('#tn-fit-r2')).toContainText('R² =', { timeout: 30_000 });
    expect(Number.isFinite(Number(await page.locator('#tn-fit-r2').getAttribute('data-r2')))).toBe(true);
    await expect(page.locator('#tn-fit-params li')).not.toHaveCount(0);
    await expect(page.locator('#tn-fit-chart canvas').first()).toBeVisible();
    await axe(page, '#tuning-panel');
    await page.locator('#btn-theme-toggle').click(); // light
    await axe(page, '#tuning-panel');

    // ---- 10. keyboard: every control in the Tab order -------------------------
    const walk = await tabWalk(page);
    for (const id of [
      'tn-toggle',
      'tn-joint',
      ...PLANT_GAINS.map((n) => `tn-gain-${n}`),
      'tn-apply',
      'tn-step-delta',
      'tn-step-run',
      'tn-rec-seconds',
      'tn-rec-start',
      'tn-rec-stop',
      'tn-fit-model',
      'tn-fit-recording',
      'tn-fit-run',
    ]) {
      expect(walk).toContain(id);
    }
    expect(walk.some((id) => id.startsWith('tn-rec-csv-'))).toBe(true);

    // ---- 11. a fresh board: the panel forgets every gain (P5-H2) --------------
    // The high ki goes on, then the device is replaced. The backend forgets what it
    // sent (and a real board reboots), so nothing of the old board may be shown,
    // prefilled or resent.
    for (const [name, value] of Object.entries(HIGH_I)) await page.locator(`#tn-gain-${name}`).fill(value);
    await page.locator('#tn-apply').click();
    await expect(page.locator('#tn-applied')).toContainText(`ki ${Number(HIGH_I.ki)}`, { timeout: 15_000 });
    fake.stop();
    await expect(page.locator('#tn-empty')).toBeVisible({ timeout: 15_000 });
    fake = await TcpFake.start('--plant');
    await page.locator('#tn-empty-action').click();
    await expect(page.locator('dialog.cw')).toBeVisible();
    await connectOverTcp(page, fake);
    await page.locator('#tn-joint').selectOption(JOINT);
    await expect(page.locator('#tn-applied')).toContainText('Nothing applied from this tab yet');
    for (const name of PLANT_GAINS) await expect(page.locator(`#tn-gain-${name}`)).toHaveValue('');
    await expect(page.locator('#tn-restore-box')).toBeHidden();
    await page.locator('#tn-gain-kd').fill('0.05');
    await page.locator('#tn-apply').click();
    await expect(page.locator('#tn-confirm')).toBeVisible({ timeout: 15_000 });
    await expect(page.locator('#tn-confirm-list li')).toHaveCount(1);
    await expect(page.locator('#tn-confirm-list')).toContainText("kd: from unknown, the board's default");
    expect(frames.sent.filter((m) => m.type === 'hw.gains').at(-1)!.gains).toEqual({ kd: 0.05 });

    // The device goes away while the dialog is open: it closes by itself and sends nothing (P5-H4).
    const sentBefore = frames.sent.filter((m) => m.type === 'hw.gains').length;
    fake.stop();
    await expect(page.locator('#tn-confirm')).toBeHidden({ timeout: 15_000 });
    await expect(page.locator('#tn-pid-msg')).toContainText('Not sent: Elbow is no longer mapped');
    expect(frames.sent.filter((m) => m.type === 'hw.gains')).toHaveLength(sentBefore);

    // ---- 12. Basic hides it again ----------------------------------------------
    await view.click();
    await expect(panel).toBeHidden();
    expect(errors).toEqual([]);
  } finally {
    fake?.stop();
    await ctx.close();
  }
});
