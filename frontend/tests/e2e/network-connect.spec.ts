/**
 * P4-T9 (docs/PLAN-phase-4.md): connecting a board over the network
 * (ADR-0010) from the wizard. A FakeDevice listens on TCP like a Wi-Fi board.
 *
 * - Before the first network connect in a browser, the wizard says that anyone
 *   on the network could connect, and sends nothing until it is read.
 * - Then map, turn the motors on, jog a joint and press STOP, all over TCP.
 * - Another computer already connected: the device answers `# busy`, and the
 *   wizard says so in plain words (HW_BUSY).
 * - The address is remembered: after a reload it is offered under *Recent*,
 *   and the notice isn't shown again.
 * - axe finds nothing on each screen.
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';
import net from 'node:net';
import { TcpFake } from './tcpFake';

const ROBOT = 'two_link_arm';

async function openApp(page: Page): Promise<void> {
  await page.goto(`/?robot=${ROBOT}`);
  await expect(page.locator('#joint-telemetry-grid > div')).toHaveCount(2, { timeout: 20_000 });
}

async function axe(page: Page, include: string): Promise<void> {
  const result = await new AxeBuilder({ page }).include(include).analyze();
  // axe leaves this page in the background (it finishes in a blank page): bring it back.
  await page.bringToFront();
  expect(result.violations.map((v) => `${v.id}: ${v.help} (${v.nodes.map((n) => n.target).join(', ')})`)).toEqual([]);
}

/** Every WebSocket frame the page sent, parsed. */
function recordSent(page: Page): { type: string; transport?: string }[] {
  const sent: { type: string; transport?: string }[] = [];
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

/** Another computer, connected to the device: it holds the one client slot. */
async function holdDevice(fake: TcpFake): Promise<net.Socket> {
  const socket = net.connect(fake.port, fake.host);
  await new Promise<void>((resolve, reject) => {
    socket.once('connect', resolve);
    socket.once('error', reject);
  });
  return socket;
}

test('connect a board over the network: the notice, a busy device, and a recent address', async ({ page }) => {
  const fake = await TcpFake.start();
  let other: net.Socket | null = null;
  try {
    const sent = recordSent(page);
    const errors: string[] = [];
    page.on('pageerror', (e) => errors.push(String(e)));
    await openApp(page);
    const wizard = page.locator('dialog.cw');
    const tcpConnects = () => sent.filter((m) => m.type === 'hw.connect' && m.transport === 'tcp').length;

    // ---- ① type the address ------------------------------------------------
    await page.locator('#btn-hw').click();
    await expect(wizard).toBeVisible();
    await page.locator('#cw-network-summary').click();
    await page.locator('#cw-net-host').fill('http://robot.local');
    await page.locator('#cw-net-use').click();
    await expect(page.locator('#cw-net-help')).toContainText('without http://');
    await expect(page.locator('#cw-next')).toBeDisabled();
    await page.locator('#cw-net-host').fill(fake.host);
    await page.locator('#cw-net-port').fill(String(fake.port));
    await page.locator('#cw-net-host').press('Enter');
    await expect(page.locator('#cw-net-help')).toContainText(`Chosen: ${fake.host}:${fake.port}`);
    // Editing the field drops the old choice: Connect never goes to an address the field doesn't show.
    await page.locator('#cw-net-port').press('End');
    await page.locator('#cw-net-port').pressSequentially('9');
    await expect(page.locator('#cw-next')).toBeDisabled();
    await expect(page.locator('#cw-net-help')).not.toContainText('Chosen');
    await expect(page.locator('#cw-net-port')).toBeFocused();
    await expect(page.locator('#cw-net-port')).toHaveValue(`${fake.port}9`);
    await page.locator('#cw-net-port').press('Backspace');
    await page.locator('#cw-net-use').click();
    await expect(page.locator('#cw-net-help')).toContainText(`Chosen: ${fake.host}:${fake.port}`);
    await axe(page, 'dialog.cw');

    // ---- the notice first: nothing is sent until it is read ----------------
    other = await holdDevice(fake);
    await page.locator('#cw-next').click(); // Connect
    const notice = page.locator('#cw-net-notice');
    await expect(notice).toBeVisible();
    await expect(notice).toContainText(
      'Anyone on this network could connect to this device. Use it only on a network you trust, and keep the E-stop within reach.',
    );
    await expect(page.locator('#cw-net-cancel')).toBeFocused(); // the safe choice, like Skip tests
    await expect(page.locator('#cw-next')).toBeDisabled();
    expect(tcpConnects()).toBe(0);
    await axe(page, 'dialog.cw');

    // ---- another computer holds the device: HW_BUSY in plain words ---------
    await page.locator('#cw-net-accept').click();
    const alert = wizard.locator('.cw-alerts [role="alert"]');
    await expect(alert).toContainText(`Another computer is connected to the device at ${fake.host}:${fake.port}.`);
    await expect(alert).toContainText('HW_BUSY');
    expect(tcpConnects()).toBe(1);
    await axe(page, 'dialog.cw');

    // ---- it lets go: connect, no notice this time --------------------------
    other.destroy();
    other = null;
    await page.locator('#cw-next').click();
    await expect(wizard).toContainText(`Network · ${fake.host}:${fake.port}`);
    await expect(wizard).toContainText('Firmware');
    await expect(page.locator('#cw-net-notice')).toHaveCount(0);
    expect(tcpConnects()).toBe(2);
    await axe(page, 'dialog.cw');

    // ---- map, motors on, move a joint, STOP: all over the network ----------
    await page.locator('#cw-next').click(); // Next: map joints
    await expect(wizard).toContainText('shoulder');
    await page.locator('#cw-next').click(); // Save mapping
    await expect(wizard).toContainText('First give each joint its zero');
    expect(sent.filter((m) => m.type === 'hw.map')).toHaveLength(2);
    // Set zero here on each joint first: the motors wait for it (SAFETY.md rule 8).
    for (const joint of ['shoulder', 'elbow']) {
      await page.locator(`#cw-zero-${joint}`).click();
      await expect(page.locator(`#cw-zeroed-${joint}`)).toHaveText('Zero set');
    }
    const motors = page.locator('#cw-motors');
    await expect(motors).toBeEnabled();
    await motors.click(); // hardware mode, then hw.enable
    await expect(motors).toHaveText('Turn motors off');
    await expect(page.locator('#cw-jog-now-shoulder')).not.toHaveText('—');
    await page.locator('#cw-jog-plus-shoulder').click();
    await expect(page.locator('#cw-yes-shoulder')).toBeVisible({ timeout: 10_000 }); // it moved, and arrived
    await expect(page.locator('#cw-jog-change-shoulder')).toHaveText(/^\+(4\.[5-9]|5\.[0-5])°$/);
    const stops = sent.filter((m) => m.type === 'hw.stop').length;
    await page.locator('#cw-stop').click();
    await expect.poll(() => sent.filter((m) => m.type === 'hw.stop').length).toBe(stops + 1);
    await expect(motors).toHaveText('Turn on motors for testing'); // STOP turned them off
    await axe(page, 'dialog.cw');

    // ---- disconnect and reload: the address is under Recent, the notice stays read
    await page.locator('#cw-back').click(); // ③
    await page.locator('#cw-back').click(); // ②
    await page.locator('#cw-disconnect').click();
    await expect(page.locator('#cw-net-host')).toBeAttached(); // back on ①
    await page.reload();
    await expect(page.locator('#joint-telemetry-grid > div')).toHaveCount(2, { timeout: 20_000 });
    await page.locator('#btn-hw').click();
    await expect(wizard).toBeVisible();
    await expect(page.locator('#cw-recent-0')).toHaveText(`${fake.host}:${fake.port}`);
    await page.locator('#cw-recent-0').click();
    await page.locator('#cw-next').click();
    await expect(wizard).toContainText(`Network · ${fake.host}:${fake.port}`);
    await expect(page.locator('#cw-net-notice')).toHaveCount(0);
    expect(errors).toEqual([]);
  } finally {
    other?.destroy();
    fake.stop();
  }
});
