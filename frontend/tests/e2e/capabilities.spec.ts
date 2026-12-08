/**
 * P4-T9 (docs/PLAN-phase-4.md): the wizard follows what the device can do
 * (its CAPABILITIES), never the board's name. A FakeDevice describes a
 * smaller board: no `set_zero`, and channel 1 does speed control only.
 *
 * - ② shows each channel in plain words, and which can't drive a joint.
 * - ③ won't map a joint to channel 1, says why, and sends nothing.
 * - ④ shows no *Set zero here*, with the reason instead, and the motors don't
 *   wait for zeros it can't set (SAFETY.md rule 8 asks only boards with `set_zero`).
 * - axe finds nothing on each screen.
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';
import { TcpFake } from './tcpFake';

const ROBOT = 'two_link_arm'; // shoulder, elbow

async function axe(page: Page, include: string): Promise<void> {
  const result = await new AxeBuilder({ page }).include(include).analyze();
  // axe leaves this page in the background (it finishes in a blank page): bring it back.
  await page.bringToFront();
  expect(result.violations.map((v) => `${v.id}: ${v.help} (${v.nodes.map((n) => n.target).join(', ')})`)).toEqual([]);
}

test('a board without set_zero and a speed-only channel: the wizard says so and offers only what works', async ({
  page,
}) => {
  const fake = await TcpFake.start('--channels', '3', '--features', '', '--control', '1=velocity');
  try {
    const maps: unknown[] = [];
    page.on('websocket', (ws) =>
      ws.on('framesent', (f) => {
        const m = JSON.parse(String(f.payload)) as { type?: string };
        if (m.type === 'hw.map') maps.push(m);
      }),
    );
    const errors: string[] = [];
    page.on('pageerror', (e) => errors.push(String(e)));
    // The network notice was read before in this browser.
    await page.addInitScript(() => localStorage.setItem('robosim.wizard.networkNoticeRead', 'yes'));
    await page.goto(`/?robot=${ROBOT}`);
    await expect(page.locator('#joint-telemetry-grid > div')).toHaveCount(2, { timeout: 20_000 });

    const wizard = page.locator('dialog.cw');
    await page.locator('#btn-hw').click();
    await page.locator('#cw-network-summary').click();
    await page.locator('#cw-net-host').fill(`${fake.host}:${fake.port}`);
    await page.locator('#cw-net-use').click();
    await page.locator('#cw-next').click(); // Connect

    // ---- ② what each channel can do, in plain words -------------------------
    await expect(wizard).toContainText('What each channel can do');
    await expect(page.locator('#cw-caps-ch-0')).toContainText('closed-loop stepper');
    await expect(page.locator('#cw-caps-ch-0')).toContainText('position and speed');
    await expect(page.locator('#cw-caps-ch-0')).toContainText('Yes');
    await expect(page.locator('#cw-caps-ch-1')).toContainText("Channel 1 can't hold a position");
    await expect(wizard.locator('dl.cw-facts')).toContainText('nothing extra');
    await axe(page, 'dialog.cw');
    await page.locator('#cw-next').click(); // Next: map joints

    // ---- ③ elbow on channel 1 is refused before anything is sent ------------
    await expect(page.locator('#cw-ch-elbow option[value="1"]')).toHaveText("Channel 1 (can't hold a position)");
    await page.locator('#cw-ch-elbow').selectOption('1');
    await page.locator('#cw-next').click(); // Save mapping
    await expect(wizard).toContainText("Channel 1 can't hold a position (it only does speed control).");
    expect(maps).toEqual([]);
    await axe(page, 'dialog.cw');
    await page.locator('#cw-ch-elbow').selectOption('2');
    await page.locator('#cw-next').click(); // Save mapping → ④
    await expect(page.locator('#cw-next')).toHaveText(/Done/);
    expect(maps).toHaveLength(2);

    // ---- ④ no Set zero here, and why ----------------------------------------
    await expect(page.locator('#cw-zero-shoulder')).toHaveCount(0);
    await expect(page.locator('#cw-zero-none-shoulder')).toContainText("This board can't set its zero itself");
    await expect(page.locator('#cw-zeroed-shoulder')).toHaveCount(0);
    await axe(page, 'dialog.cw');

    // ---- ④ it can't set a zero, so the motors don't wait for one -------------
    await expect(page.locator('#cw-motors-reason')).toHaveCount(0);
    const motors = page.locator('#cw-motors');
    await expect(motors).toBeEnabled();
    await motors.click(); // hardware mode, then hw.enable
    await expect(motors).toHaveText('Turn motors off');
    await expect(page.locator('#mode-badge')).toHaveText('Hardware');
    await motors.click();
    await expect(motors).toHaveText('Turn on motors for testing');
    expect(errors).toEqual([]);
  } finally {
    fake.stop();
  }
});
