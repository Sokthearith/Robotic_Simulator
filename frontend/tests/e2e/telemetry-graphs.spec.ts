/**
 * Phase 5 P5-T7 (Phase 5 plan, Step 5): the telemetry dock against
 * the in-process FakeDevice.
 *
 * Basic mode hides the dock; Advanced shows it collapsed. Open it: the empty
 * state's next action opens the connect wizard. Connect, map `two_link_arm`,
 * enable the motors: the dock shows ≥ 2 s of the shoulder (target dashed,
 * position solid, error chart). Pause freezes the charts and the values text
 * (still readable); Export CSV downloads a file whose header and row count
 * match what the page reports; the median `setData` (with uPlot's draw) is
 * under 8 ms; axe finds nothing in the dock (dark and light); every control
 * is reachable by keyboard, `P` pauses and resumes, the separator resizes.
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';
import { readFile } from 'node:fs/promises';

const ROBOT = 'two_link_arm'; // two joints: shoulder, elbow
const CSV_HEADER = 't,joint,channel,pos,vel,cur,err,out,target';

type Frame = { type: string; [key: string]: unknown };

interface Stats {
  setDataMs: number[];
  medianMs: number;
  spanS: Record<string, number>;
  points: Record<string, number>;
  xRange: Record<string, [number, number]>;
  paused: boolean;
  zoomed: boolean;
}

/** Every WebSocket frame the page received (not the 30-60 Hz streams), parsed. */
function recordFrames(page: Page): { received: Frame[] } {
  const frames = { received: [] as Frame[] };
  page.on('websocket', (ws) => {
    ws.on('framereceived', (f) => {
      try {
        const m = JSON.parse(String(f.payload)) as Frame;
        if (m.type !== 'state' && m.type !== 'hw.telemetry') frames.received.push(m);
      } catch {
        // not JSON
      }
    });
  });
  return frames;
}

async function axe(page: Page, include: string): Promise<void> {
  const result = await new AxeBuilder({ page }).include(include).analyze();
  // axe finishes in a blank page of the same context, leaving this one in the background
  // (throttled animation frames): bring it back first (as the other specs do).
  await page.bringToFront();
  expect(result.violations.map((v) => `${v.id}: ${v.help} (${v.nodes.map((n) => n.target).join(', ')})`)).toEqual([]);
}

async function stats(page: Page): Promise<Stats> {
  return page.evaluate(() => JSON.parse(JSON.stringify(window.__robosimGraphStats)) as Stats);
}

/** The ids of the dock's controls a Tab walk reaches, starting from the first one. */
async function tabWalk(page: Page): Promise<string[]> {
  await page.locator('#tg-resize').focus();
  const seen: string[] = [];
  for (let i = 0; i < 30; i++) {
    const id = await page.evaluate(() => {
      const el = document.activeElement;
      return el && document.getElementById('telemetry-dock')?.contains(el) ? el.id || el.tagName : null;
    });
    if (id === null) break;
    seen.push(id);
    await page.keyboard.press('Tab');
  }
  return seen;
}

test('telemetry dock: Advanced only, live graphs, pause, zoom, export CSV, keyboard (in-process FakeDevice)', async ({
  browser,
}) => {
  const ctx = await browser.newContext({ acceptDownloads: true });
  try {
    const page = await ctx.newPage();
    const frames = recordFrames(page);
    const errors: string[] = [];
    page.on('pageerror', (e) => errors.push(String(e)));
    await page.goto(`/?robot=${ROBOT}#/lab`); // the dock and the panel live in the Lab place (Phase 8)
    await expect(page.locator('#joint-telemetry-grid > div')).toHaveCount(2, { timeout: 20_000 });

    // ---- 1. Basic by default: no dock. Advanced: the dock, collapsed -----------
    const dock = page.locator('#telemetry-dock');
    const view = page.locator('#btn-view');
    await expect(view).toHaveAttribute('aria-pressed', 'false');
    await expect(dock).toBeHidden();
    await expect(page.locator('html')).toHaveAttribute('data-view', 'basic');
    await view.click();
    await expect(view).toHaveAttribute('aria-pressed', 'true');
    await expect(page.locator('html')).toHaveAttribute('data-view', 'advanced');
    await expect(dock).toBeVisible();
    const toggle = page.locator('#tg-toggle');
    await expect(toggle).toHaveAttribute('aria-expanded', 'false');
    await expect(page.locator('#tg-body')).toBeHidden();

    // ---- 2. open it: the empty state, whose action opens the wizard ------------
    await toggle.focus();
    await page.keyboard.press('Enter');
    await expect(toggle).toHaveAttribute('aria-expanded', 'true');
    await expect(page.locator('#tg-empty')).toContainText('No telemetry yet.');
    await axe(page, '#telemetry-dock');
    await page.locator('#tg-empty-action').click();
    const wizard = page.locator('dialog.cw');
    await expect(wizard).toBeVisible();
    await page.locator('#cw-port-fake').check();
    await page.locator('#cw-next').click(); // Connect
    await expect(wizard).toContainText('Channels');
    await page.locator('#cw-next').click(); // Next: map joints
    await expect(wizard).toContainText('shoulder');
    await page.locator('#cw-next').click(); // Save mapping
    await expect(page.locator('#cw-next')).toHaveText(/Done/);
    // Set zero here on each joint: Enable motors waits for it (SAFETY.md rule 8).
    for (const joint of ['shoulder', 'elbow']) {
      await page.locator(`#cw-zero-${joint}`).click();
      await expect(page.locator(`#cw-zeroed-${joint}`)).toHaveText('Zero set');
    }
    await page.locator('#cw-next').click(); // Done (opened like "Connect a device": the mode stays)
    await expect(wizard).toBeHidden();
    // Telemetry already flows with the motors off and in simulation mode.
    await expect(page.locator('#tg-card-shoulder')).toBeVisible();
    await page.locator('#btn-hw').click(); // a device is connected: straight to hardware mode
    await expect(page.locator('#mode-badge')).toHaveText('Hardware', { timeout: 15_000 }); // slow on a busy machine

    // ---- 3. enable the motors: ≥ 2 s of the first mapped joint -----------------
    const enable = page.locator('#btn-enable');
    await expect(page.locator('#btn-enable-label')).toHaveText('Enable motors');
    await expect(enable).toHaveAttribute('aria-disabled', 'false');
    await enable.click();
    await expect.poll(() => frames.received.some((m) => m.type === 'hw.motion' && m.enabled === true)).toBe(true);
    const card = page.locator('#tg-card-shoulder');
    await expect(card).toBeVisible();
    await expect(page.locator('#tg-card-elbow')).toHaveCount(0); // default: the first mapped joint only
    await expect(page.locator('#tg-joint-shoulder')).toBeChecked();
    // FakeDevice streams pos, vel, cur, err, out: target, position and error are drawn.
    await expect(card.locator('.tg-chart')).toHaveCount(2);
    await expect(page.locator('#tg-val-shoulder-target')).toHaveText(/^[+-]\d+\.\d°$/);
    await expect(page.locator('#tg-val-shoulder-pos')).toHaveText(/^[+-]\d+\.\d°$/);
    await expect(page.locator('#tg-val-shoulder-err')).toHaveText(/^[+-]\d+\.\d\d°$/);
    await expect(page.locator('#tg-extra-cur')).toBeVisible(); // `cur` is listed by FakeDevice
    await expect
      .poll(async () => (await stats(page)).spanS.shoulder ?? 0, { timeout: 15_000 })
      .toBeGreaterThanOrEqual(2);

    // ---- 4. Pause freezes it; values stay readable -----------------------------
    const pause = page.locator('#tg-pause');
    await pause.click();
    await expect(pause).toHaveText('Resume');
    await expect(pause).toHaveAttribute('aria-pressed', 'true');
    const frozen = await stats(page);
    const values = await card.locator('.tg-legend').innerText();
    expect(values).toMatch(/Position\s*[+-]\d+\.\d°/);
    await page.waitForTimeout(1500);
    const later = await stats(page);
    expect(later.points.shoulder).toBe(frozen.points.shoulder);
    expect(later.spanS.shoulder).toBe(frozen.spanS.shoulder);
    expect(await card.locator('.tg-legend').innerText()).toBe(values);
    expect(later.paused).toBe(true);
    await axe(page, '#telemetry-dock'); // paused, with charts

    // ---- 5. Export CSV: header and row count match the page --------------------
    const [download] = await Promise.all([page.waitForEvent('download'), page.locator('#tg-export').click()]);
    expect(download.suggestedFilename()).toMatch(/^telemetry-.*\.csv$/);
    const text = await readFile((await download.path())!, 'utf8');
    const lines = text.trimEnd().split('\n');
    const header = lines.findIndex((l) => !l.startsWith('#'));
    expect(lines[header]).toBe(CSV_HEADER);
    const rows = lines.slice(header + 1);
    const reported = Number(await page.locator('#tg-status').getAttribute('data-rows'));
    expect(rows.length).toBe(reported);
    expect(rows.length).toBe(frozen.points.shoulder);
    expect(rows.length).toBeGreaterThan(50);
    await expect(page.locator('#tg-status')).toContainText(`Exported ${reported} rows`);
    for (const row of rows) {
      const cells = row.split(',');
      expect(cells).toHaveLength(9);
      expect(cells[1]).toBe('shoulder');
      expect(cells[2]).toBe('0');
      expect(Number(cells[8])).toBeCloseTo(Number(cells[3]) + Number(cells[6]), 12); // target = pos + err
    }

    // ---- 6. zoom: Zoom in halves the window, Reset zoom restores it -----------
    const [from, to] = (await stats(page)).xRange.shoulder!;
    expect(to - from).toBeCloseTo(10, 6); // the 10 s window
    await page.locator('#tg-zoom-in').click();
    expect((await stats(page)).zoomed).toBe(true);
    const zoomedRange = (await stats(page)).xRange.shoulder!;
    expect(zoomedRange[0]).toBeCloseTo(to - 5, 6);
    expect(zoomedRange[1]).toBeCloseTo(to, 6);
    const [zoomed] = await Promise.all([page.waitForEvent('download'), page.locator('#tg-export').click()]);
    const zoomedRows = (await readFile((await zoomed.path())!, 'utf8')).split('\n').filter((l) => /^\d/.test(l));
    // Exactly the rows of the first export inside the zoomed span.
    const inZoom = rows.filter((r) => {
      const t = Number(r.split(',')[0]);
      return t >= zoomedRange[0] && t <= zoomedRange[1];
    });
    expect(zoomedRows).toEqual(inZoom);
    expect(zoomedRows.length).toBe(Number(await page.locator('#tg-status').getAttribute('data-rows')));
    await page.locator('#tg-zoom-reset').click();
    expect((await stats(page)).zoomed).toBe(false);
    await expect(page.locator('#tg-zoom-reset')).toBeDisabled();

    // ---- 7. P resumes (and pauses), ignored while typing ----------------------
    await pause.focus();
    await page.keyboard.press('p');
    await expect(pause).toHaveText('Pause');
    await expect.poll(async () => (await stats(page)).points.shoulder).not.toBe(frozen.points.shoulder);
    await page.keyboard.press('P');
    await expect(pause).toHaveText('Resume');
    await page.keyboard.press('p');
    await expect(pause).toHaveText('Pause');

    // ---- 8. the median chart update is under 8 ms ------------------------------
    // Poll rather than wait a fixed time: the update count follows the frame rate, which drops under load.
    await expect.poll(async () => (await stats(page)).setDataMs.length, { timeout: 15_000 }).toBeGreaterThanOrEqual(50);
    const perf = await stats(page);
    console.log(
      `median setData ${perf.medianMs.toFixed(3)} ms over ${perf.setDataMs.length} updates (${perf.points.shoulder} points, ${perf.spanS.shoulder?.toFixed(1)} s shown)`,
    );
    expect(perf.medianMs).toBeLessThan(8);

    // ---- 9. keyboard: every control in the Tab order; resize and joints by keys
    const walk = await tabWalk(page);
    for (const id of [
      'tg-resize',
      'tg-toggle',
      'tg-joint-shoulder',
      'tg-joint-elbow',
      'tg-extra-vel',
      'tg-extra-cur',
      'tg-extra-out',
      'tg-pause',
      'tg-zoom-in',
      'tg-export',
      'tg-charts',
    ]) {
      expect(walk).toContain(id);
    }
    const resize = page.locator('#tg-resize');
    const h0 = Number(await resize.getAttribute('aria-valuenow'));
    await resize.focus();
    await page.keyboard.press('ArrowUp');
    await expect(resize).toHaveAttribute('aria-valuenow', String(h0 + 20));
    await page.keyboard.press('ArrowDown');
    await expect(resize).toHaveAttribute('aria-valuenow', String(h0));
    // Space is STOP while a device is connected: Enter ticks a box. Ticked while
    // paused, a joint shows its window of that moment, not an empty chart.
    await pause.click();
    await expect(pause).toHaveText('Resume');
    await page.locator('#tg-joint-elbow').focus();
    await page.keyboard.press('Enter');
    await expect(page.locator('#tg-joint-elbow')).toBeChecked();
    await expect(page.locator('#tg-joint-elbow')).toBeFocused(); // focus survives the redraw
    await expect(page.locator('#tg-card-elbow')).toBeVisible();
    await expect.poll(async () => (await stats(page)).points.elbow ?? 0).toBeGreaterThan(0);
    await expect(page.locator('#tg-val-elbow-pos')).not.toHaveText('—');
    await pause.click();
    await expect(pause).toHaveText('Pause');
    await page.locator('#tg-extra-cur').focus();
    await page.keyboard.press('Enter');
    await expect(page.locator('#tg-val-shoulder-cur')).toHaveText(/^\d+\.\d\d A$/);
    await expect(card.locator('.tg-chart')).toHaveCount(3);
    await axe(page, '#telemetry-dock'); // live, two joints, an extra chart

    // ---- 10. light theme: still no axe violations -----------------------------
    await page.locator('#btn-theme-toggle').click();
    await expect(page.locator('html')).not.toHaveClass(/dark/);
    await expect(page.locator('#tg-card-shoulder')).toBeVisible();
    await axe(page, '#telemetry-dock');

    // ---- 11. Basic hides the dock again -----------------------------------------
    await view.click();
    await expect(view).toHaveAttribute('aria-pressed', 'false');
    await expect(dock).toBeHidden();
    // ... and remembers Advanced across a reload? Basic now, so Basic after it.
    expect(await page.evaluate(() => localStorage.getItem('robosim.ui.advanced'))).toBe('false');

    // Leave the motors off for the next test.
    await page.locator('#btn-stop').click();
    await expect.poll(() => frames.received.filter((m) => m.type === 'hw.motion').at(-1)?.enabled).toBe(false);
    expect(errors).toEqual([]);
  } finally {
    await ctx.close();
  }
});
