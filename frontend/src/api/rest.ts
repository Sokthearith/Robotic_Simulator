import type { FkRequest, IkRequest, LegacyConfig, SolverResult } from './messages';

async function postJSON<T>(url: string, payload: unknown): Promise<T> {
  const resp = await fetch(url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(payload),
  });
  if (!resp.ok) throw new Error(`${url} -> HTTP ${resp.status}`);
  return (await resp.json()) as T;
}

export async function getConfig(): Promise<LegacyConfig> {
  const resp = await fetch('/api/config');
  if (!resp.ok) throw new Error(`/api/config -> HTTP ${resp.status}`);
  return (await resp.json()) as LegacyConfig;
}

export const solveIk = (req: IkRequest): Promise<SolverResult> => postJSON('/api/ik', req);

export const solveFk = (req: FkRequest): Promise<SolverResult> => postJSON('/api/fk', req);

/** Only accepted when the backend runs with `--report`. */
export const postReport = (report: unknown): Promise<{ ok: boolean }> =>
  postJSON('/api/report', report);
