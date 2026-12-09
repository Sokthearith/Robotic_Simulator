/**
 * P6-T10 (Phase 6 plan Step 5, Done-when 5): the hardware setup in the
 * Hardware place (`/#/hardware/setup`, Phase 8; also Build's Hardware tab).
 *
 * 1. From the catalog (no board connected): the owner's bench (FireBeetle 2
 *    ESP32-E, MCP2515 CS 5, SPI 18/19/23, 250 kbit/s, 8 MHz; ODrive node 2;
 *    gear 100). Pin problems show in plain words next to their field (the
 *    flash chip, a pin used twice, the strapping pin); the saved profile is
 *    the backend's golden `owner_bench.json` (which `use_profile` loads:
 *    `test_hw_catalog.py`), and the downloaded sketch equals
 *    `backend/tests/data/sketch/owner_bench.ino`.
 * 2. From a connected FakeDevice: each channel offers only the drivers and
 *    encoders its CAPABILITIES list, and the page sends the device nothing.
 *
 * axe finds nothing on either. Run the backend with ROBOTIC_SIMULATOR_HOME set
 * to keep the saved profile out of your own folder.
 */
import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';
import { existsSync, readFileSync } from 'node:fs';
import { TcpFake } from './tcpFake';

const repo = new URL('../../../', import.meta.url);
const golden = (name: string): string => readFileSync(new URL(`backend/tests/data/sketch/${name}`, repo), 'utf-8');
const BACKEND = `127.0.0.1:${process.env.BACKEND_PORT ?? '8000'}`;

async function axe(page: Page): Promise<void> {
  const result = await new AxeBuilder({ page }).include('#editor-hardware').analyze();
  await page.bringToFront(); // axe leaves the page in the background (see wizard-jog.spec.ts)
  expect(result.violations.map((v) => `${v.id}: ${v.help} (${v.nodes.map((n) => n.target).join(', ')})`)).toEqual([]);
}

async function openSetup(page: Page, robot: string): Promise<void> {
  await page.goto('/#/hardware/setup');
  await expect(page.locator('#hws-robot option')).not.toHaveCount(0, { timeout: 20_000 });
  await page.locator('#hws-robot').selectOption(robot);
  await expect(page.locator('#hws-j-shoulder-card')).toBeVisible();
  await expect(page.locator('#hws-j-elbow-card')).toBeVisible();
}

const optionValues = (page: Page, id: string): Promise<string[]> =>
  page.locator(`#${id} option`).evaluateAll((els) => els.map((e) => (e as HTMLOptionElement).value));

test("the owner's bench from the catalog: problems in plain words, the golden profile and sketch", async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));
  await openSetup(page, 'two_link_arm');
  await expect(page.locator('#hws-live')).toContainText('No board connected');
  await expect(page.locator('#hws-b1-live')).toHaveCount(0);

  // ---- the board ------------------------------------------------------------
  await page.locator('#hws-b1-name').fill('bench');
  await page.locator('#hws-b1-board').selectOption('firebeetle2_esp32e');
  await expect(page.locator('#hws-b1-board-hint')).toContainText("owner's bench board");
  await page.locator('#hws-b1-link').selectOption('usb');
  await page.locator('#hws-b1-port').fill('auto');
  await page.locator('#hws-b1-vidpid').fill('1A86:7523');
  await page.locator('#hws-b1-baud').fill('921600');
  await page.locator('#hws-b1-can').selectOption('mcp2515');
  await page.locator('#hws-b1-bitrate').selectOption('250000');
  await page.locator('#hws-b1-crystal').selectOption('8000000');
  await page.locator('#hws-b1-transceiver').selectOption('MCP2515');
  await expect(page.locator('#hws-b1-can-pin-cs')).toHaveValue('5'); // the board's default
  await expect(page.locator('#hws-b1-can-pin-sck')).toHaveText('GPIO 18');
  await expect(page.locator('#hws-b1-can-pin-miso')).toHaveText('GPIO 19');
  await expect(page.locator('#hws-b1-can-pin-mosi')).toHaveText('GPIO 23');

  // ---- the shoulder: an ODrive on CAN node 2, 100:1 --------------------------
  await page.locator('#hws-j-shoulder-driver').selectOption('odrive_can');
  await expect(page.locator('#hws-j-shoulder-encoder')).toHaveValue('odrive');
  await page.locator('#hws-j-shoulder-motor-node_id').fill('');
  await expect(page.locator('#hws-j-shoulder-motor-node_id-problems')).toContainText('needs its CAN node id');
  await expect(page.locator('#hws-j-shoulder-motor-node_id')).toHaveAttribute('aria-invalid', 'true');
  await page.locator('#hws-j-shoulder-motor-node_id').fill('2');
  await page.locator('#hws-j-shoulder-gear').fill('100');
  await page.locator('#hws-j-shoulder-direction').selectOption('1');

  // ---- problems next to their field -------------------------------------------
  // A pin used by the flash chip:
  await page.locator('#hws-b1-can-pin-cs').selectOption('6');
  await expect(page.locator('#hws-b1-can-pin-cs-problems')).toContainText('GPIO 6 is used by the flash chip: pick another pin');
  await expect(page.locator('#hws-status')).toContainText('to fix');
  await page.locator('#hws-b1-can-pin-cs').selectOption('5');
  // The strapping pin (a warning) and the module's 5 V MISO line:
  await expect(page.locator('#hws-b1-can-pin-cs-problems')).toContainText('GPIO 5 is a strapping pin');
  await expect(page.locator('#hws-b1-can-problems')).toContainText('SO (MISO) line puts out 5 V');
  // A pin used twice: the elbow's stepper on the CAN module's CS pin.
  await page.locator('#hws-j-elbow-driver').selectOption('step_dir');
  await page.locator('#hws-j-elbow-encoder').selectOption('quadrature');
  await page.locator('#hws-j-elbow-pin-step').selectOption('5');
  await expect(page.locator('#hws-j-elbow-pin-step-problems')).toContainText('GPIO 5 is already used by MCP2515 CS');
  await expect(page.locator('#hws-j-elbow-pin-dir-problems')).toContainText('choose a pin');
  await axe(page); // with problems on show

  // The bench has no second drive: the elbow stays in simulation.
  await page.locator('#hws-j-elbow-board').selectOption('');
  await expect(page.locator('#hws-j-elbow-card')).toContainText('not wired');
  await expect(page.locator('#hws-status')).toHaveText('Ready, with 2 warnings to read');
  await expect(page.locator('#hws-j-elbow-pin-step')).toHaveCount(0);
  await axe(page);

  // ---- Save profile ------------------------------------------------------------
  await page.locator('#hws-profile-name').fill('e2e_owner_bench');
  const put = page.waitForRequest((r) => r.method() === 'PUT' && r.url().includes('/api/editor/profiles/e2e_owner_bench'));
  const answer = page.waitForResponse((r) => r.request().method() === 'PUT' && r.url().includes('/api/editor/profiles/'));
  await page.locator('#hws-save').click();
  expect((await put).postDataJSON()).toEqual({ profile: JSON.parse(golden('owner_bench.json')) });
  const saved = (await (await answer).json()) as { name: string; file: string; problems: unknown[] };
  expect(saved.name).toBe('e2e_owner_bench');
  expect(saved.problems).toHaveLength(2); // the warnings, as above
  await expect(page.locator('#hws-result')).toContainText('Saved the profile “e2e_owner_bench”');
  if (existsSync(saved.file)) expect(readFileSync(saved.file, 'utf-8')).toContain('gear_ratio: 100');

  // ---- Download sketch -----------------------------------------------------------
  const download = page.waitForEvent('download');
  await page.locator('#hws-sketch-b1').click();
  const file = await download;
  expect(file.suggestedFilename()).toBe('two_link_arm_bench.ino');
  expect(readFileSync((await file.path())!, 'utf-8')).toBe(golden('owner_bench.ino'));
  await expect(page.locator('#hws-result')).toContainText('Downloaded two_link_arm_bench.ino');

  // A board with its own firmware build has no sketch, and says so.
  await page.locator('#hws-b1-board').selectOption('arduino_mega2560');
  await expect(page.locator('#hws-sketch-b1')).toHaveAttribute('aria-disabled', 'true');
  await expect(page.locator('#hws-sketch-b1-why')).toContainText('runs its own firmware build');
  for (const button of await page.locator('#editor-hardware button').all()) {
    expect((await button.boundingBox())!.height).toBeGreaterThanOrEqual(44);
  }
  expect(errors).toEqual([]);
});

test("a connected FakeDevice: each channel offers only what its CAPABILITIES list, and nothing is sent to it", async ({
  page,
}) => {
  // Channel 0 reports an ODrive, channel 1 a closed-loop stepper.
  const fake = await TcpFake.start(
    '--channels',
    '2',
    '--motor',
    '0=odrive_can',
    '--encoder',
    '0=odrive',
    '--motor',
    '1=stepper_closed_loop',
    '--encoder',
    '1=quadrature',
  );
  // Another tab (here a bare WebSocket) connects the device, as the simulator's wizard does.
  const other = new WebSocket(`ws://${BACKEND}/ws`);
  try {
    const device = await new Promise<string>((resolve, reject) => {
      const timer = setTimeout(() => reject(new Error('the FakeDevice did not connect')), 15_000);
      other.onopen = () => {
        other.send(JSON.stringify({ v: 1, id: 'h', type: 'session.hello', client: 'e2e', version: '0' }));
        other.send(JSON.stringify({ v: 1, id: 'c', type: 'hw.connect', transport: 'tcp', host: fake.host, port: fake.port }));
      };
      other.onmessage = (ev) => {
        const msg = JSON.parse(String(ev.data)) as { type: string; re?: string; device?: string; message?: string };
        if (msg.type === 'error') reject(new Error(msg.message));
        if (msg.type === 'hw.device' && msg.re === 'c') {
          clearTimeout(timer);
          resolve(msg.device!);
        }
      };
    });

    const sent: string[] = [];
    // Phase 8: the setup lives in the app (#/hardware/setup), so the page has the app's own socket too,
    // and Vite's: only what goes to the backend counts, and none of it may be a device command.
    page.on('websocket', (ws) => {
      if (!new URL(ws.url()).pathname.startsWith('/ws')) return;
      ws.on('framesent', (f) => sent.push((JSON.parse(String(f.payload)) as { type: string }).type));
    });
    await openSetup(page, 'two_link_arm');
    await expect(page.locator('#hws-live')).toContainText(`Connected: ${device}`);
    await expect(page.locator('#hws-live')).toContainText('2 channels');
    await expect(page.locator('#hws-b1-live')).toHaveValue(device);

    await expect(page.locator('#hws-j-shoulder-channel')).toHaveValue('0');
    expect(await optionValues(page, 'hws-j-shoulder-channel')).toEqual(['0', '1']);
    expect(await optionValues(page, 'hws-j-shoulder-driver')).toEqual(['odrive_can']);
    expect(await optionValues(page, 'hws-j-shoulder-encoder')).toEqual(['odrive']);
    expect(await optionValues(page, 'hws-j-elbow-driver')).toEqual(['step_dir']);
    expect(await optionValues(page, 'hws-j-elbow-encoder')).toEqual(['quadrature']);
    // The ODrive on channel 0 gives the board a CAN bus by itself.
    await expect(page.locator('#hws-b1-can')).not.toHaveValue('');
    // Swap the joints: the drivers follow the channels.
    await page.locator('#hws-j-shoulder-channel').selectOption('1');
    expect(await optionValues(page, 'hws-j-shoulder-driver')).toEqual(['step_dir']);
    await expect(page.locator('#hws-j-shoulder-channel option[value="1"]')).toHaveText('Channel 1 (used by elbow)');
    await axe(page);

    // Back to the catalog: everything again.
    await page.locator('#hws-b1-live').selectOption('');
    expect(await optionValues(page, 'hws-j-shoulder-driver')).toEqual(['odrive_can', 'step_dir', 'pwm_hbridge', 'rc_servo', 'encoder_only']);
    expect(await optionValues(page, 'hws-j-shoulder-channel')).toHaveLength(8);

    // The page only listened.
    expect(sent.filter((type) => type.startsWith('hw.'))).toEqual([]);

    // The device goes away: the page says so.
    other.send(JSON.stringify({ v: 1, id: 'd', type: 'hw.disconnect', device }));
    await expect(page.locator('#hws-live')).toContainText('No board connected');
    await expect(page.locator('#hws-b1-live')).toHaveCount(0);
  } finally {
    other.close();
    fake.stop();
  }
});
