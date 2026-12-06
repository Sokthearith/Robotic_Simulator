/**
 * Phase 1.5 Step 5 acceptance: two browser tabs with different robots don't
 * affect each other. Each tab runs the real `WsClient` (served by Vite)
 * against the real backend through the dev-server proxy.
 */
import { expect, test, type Page } from '@playwright/test';
import type { SessionRobotLoaded, StateMessage } from '../../src/api/messages';

interface TabWs {
  loaded: SessionRobotLoaded;
  sessionId: string | null;
}

/** Open the app in `page`, connect a WsClient and load `robot`. */
async function connect(page: Page, robot: string): Promise<TabWs> {
  await page.goto('/');
  return page.evaluate(async (robot) => {
    const path = '/src/api/ws.ts';
    const { WsClient } = await import(/* @vite-ignore */ path);
    const client = new WsClient({ client: 'e2e' });
    const states: StateMessage[] = [];
    client.on('state', (s: StateMessage) => states.push(s));
    client.connect();
    const loaded: SessionRobotLoaded = await client.loadRobot(robot);
    Object.assign(window, { __ws: { client, states } });
    return { loaded, sessionId: client.sessionId as string | null };
  }, robot);
}

/** The states this tab has received so far. */
const states = (page: Page) =>
  page.evaluate(() => (window as unknown as { __ws: { states: StateMessage[] } }).__ws.states);

test('two tabs with different robots have separate sessions', async ({ browser }) => {
  const ctx = await browser.newContext();
  const [a, b] = [await ctx.newPage(), await ctx.newPage()];

  const tabA = await connect(a, 'two_link_arm');
  const tabB = await connect(b, 'scara');
  expect(tabA.loaded.joint_order).toEqual(['shoulder', 'elbow']);
  expect(tabB.loaded.joint_order).toHaveLength(4);
  expect(tabA.sessionId).not.toBe(tabB.sessionId);

  // Both tabs got their own home state.
  await expect.poll(async () => (await states(b)).length).toBeGreaterThan(0);
  const bBefore = await states(b);

  // Move tab A; it streams states until the arm arrives.
  const target = [0.5, -0.5];
  await a.evaluate((q) => {
    const ws = (window as unknown as { __ws: { client: { send(m: unknown): boolean } } }).__ws;
    ws.client.send({ type: 'joints.command', q });
  }, target);
  await expect
    .poll(async () => {
      const last = (await states(a)).at(-1)!;
      return last.qd.every((v) => v === 0) && last.q.every((v, i) => Math.abs(v - target[i]!) < 1e-9);
    })
    .toBe(true);
  const aStates = await states(a);
  expect(aStates.length).toBeGreaterThan(3); // the move was streamed, not teleported
  expect(aStates.every((s) => s.q.length === 2)).toBe(true);

  // Tab B saw nothing of it: same states, still at the SCARA's home.
  const bAfter = await states(b);
  expect(bAfter).toEqual(bBefore);
  expect(bAfter.at(-1)!.q).toEqual(tabB.loaded.home);

  await ctx.close();
});
