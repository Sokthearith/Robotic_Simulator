/** Plain HTTP calls. Everything live goes over the WebSocket (`ws.ts`). */

/** The browser self-test report. Only accepted when the backend runs with `--report`. */
export async function postReport(report: unknown): Promise<{ ok: boolean }> {
  const resp = await fetch('/api/report', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(report),
  });
  if (!resp.ok) throw new Error(`/api/report -> HTTP ${resp.status}`);
  return (await resp.json()) as { ok: boolean };
}
