/**
 * The editor's file actions over REST (P6-T7): open a robot as a draft, export
 * URDF with its warnings, read a picked file, start a download. The editor's
 * other calls (save, import, preview) are in `api/rest.ts`.
 */
import type { EditorDraft } from '../../api/messages';
import { RestError, urdfUrl } from '../../api/rest';

/** A robot file as a draft: `GET /api/editor/robots/{name}/draft` (P6-T6). */
export interface OpenedDraft {
  name: string;
  source: 'builtin' | 'user';
  robot: EditorDraft;
}

async function failure(resp: Response, url: string): Promise<RestError> {
  let detail = `GET ${url} -> HTTP ${resp.status}`;
  try {
    const data = (await resp.json()) as { detail?: unknown };
    if (typeof data.detail === 'string') detail = data.detail;
  } catch {
    // not JSON: keep the status line
  }
  return new RestError(resp.status, detail, url);
}

export async function openDraft(name: string, fetcher: typeof fetch = fetch): Promise<OpenedDraft> {
  const url = `/api/editor/robots/${encodeURIComponent(name)}/draft`;
  const resp = await fetcher(url);
  if (!resp.ok) throw await failure(resp, url);
  return (await resp.json()) as OpenedDraft;
}

/** A saved robot as URDF, and what URDF can't say exactly (the `X-Urdf-Warnings` header). */
export async function exportUrdf(name: string, fetcher: typeof fetch = fetch): Promise<{ text: string; warnings: string[] }> {
  const url = urdfUrl(name);
  const resp = await fetcher(url);
  if (!resp.ok) throw await failure(resp, url);
  let warnings: string[] = [];
  try {
    const parsed: unknown = JSON.parse(resp.headers.get('X-Urdf-Warnings') ?? '[]');
    if (Array.isArray(parsed)) warnings = parsed.map(String);
  } catch {
    // a malformed header: the file is still good
  }
  return { text: await resp.text(), warnings };
}

/** Let the browser save `text` as `filename` (a download, no server round trip). */
export function download(filename: string, text: string, type = 'application/xml'): void {
  const url = URL.createObjectURL(new Blob([text], { type }));
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  a.hidden = true;
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 10_000);
}

/** The largest URDF the editor reads (the backend refuses bodies over 2 MB). */
export const MAX_URDF_BYTES = 2 * 1024 * 1024 - 1024;
