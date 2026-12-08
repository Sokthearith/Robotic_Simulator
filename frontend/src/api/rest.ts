/**
 * Plain HTTP calls. Everything live goes over the WebSocket (`ws.ts`).
 *
 * The robot editor's calls (Phase 6, docs/PLAN-phase-6.md) are typed by
 * `messages.ts`; their routes live in `backend/.../api/editor/` and answer
 * 501 until their task lands. Kinematics stay in the backend (ADR-0001): the
 * editor sends a draft and draws the frames that come back.
 */
import type {
  EditorDraft,
  EditorPreview,
  EditorProblem,
  HardwareCatalogJson,
  PinProblem,
  SavedProfileJson,
  SketchJson,
  UrdfImportResult,
} from './messages';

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

// ---------------------------------------------------------------------------
// Robot editor (Phase 6)

/** An editor request the backend refused. `message` is its plain-words `detail`. */
export class RestError extends Error {
  constructor(
    readonly status: number,
    message: string,
    readonly url: string,
  ) {
    super(message);
    this.name = 'RestError';
  }
}

/** A hardware profile as JSON (`hardware-profile/0.1`, its `board` blocks included). */
export type ProfileJson = Record<string, unknown>;

async function send(method: string, url: string, body?: unknown): Promise<Response> {
  const resp = await fetch(url, {
    method,
    ...(body === undefined
      ? {}
      : { headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) }),
  });
  if (!resp.ok) {
    let detail = `${method} ${url} -> HTTP ${resp.status}`;
    try {
      const data = (await resp.json()) as { detail?: unknown };
      if (typeof data.detail === 'string') detail = data.detail;
    } catch {
      // not JSON: keep the status line
    }
    throw new RestError(resp.status, detail, url);
  }
  return resp;
}

async function json<T>(method: string, url: string, body?: unknown): Promise<T> {
  return (await (await send(method, url, body)).json()) as T;
}

const robot = (name: string): string => `/api/editor/robots/${encodeURIComponent(name)}`;

/** The problems of a draft (`[]`: it loads). P6-T6. */
export async function validateDraft(draft: EditorDraft): Promise<EditorProblem[]> {
  return (await json<{ problems: EditorProblem[] }>('POST', '/api/editor/validate', { robot: draft })).problems;
}

/** The draft's frames at joint values `q` (SI, `joint_order`; the home pose if omitted). P6-T6. */
export async function previewDraft(draft: EditorDraft, q?: readonly number[]): Promise<EditorPreview> {
  return json<EditorPreview>('POST', '/api/editor/preview', q === undefined ? { robot: draft } : { robot: draft, q });
}

/** Save a draft as the user robot `name` (ROBOT_DESCRIPTION.md §13). P6-T6. */
export async function saveRobot(name: string, draft: EditorDraft): Promise<void> {
  await send('PUT', robot(name), { robot: draft });
}

/** Delete the user robot `name`. P6-T6. */
export async function deleteRobot(name: string): Promise<void> {
  await send('DELETE', robot(name));
}

/** A URDF file as a draft, with a warning for each element that didn't carry over. P6-T6. */
export async function importUrdf(urdf: string): Promise<UrdfImportResult> {
  return json<UrdfImportResult>('POST', '/api/editor/urdf/import', { urdf });
}

/** Where robot `name` downloads as URDF (a link's `href`). P6-T6. */
export function urdfUrl(name: string): string {
  return `${robot(name)}.urdf`;
}

/** Robot `name` as URDF text. P6-T6. */
export async function fetchUrdf(name: string): Promise<string> {
  return (await send('GET', urdfUrl(name))).text();
}

/** Where a mesh of robot `name` is served (`path` under its `meshes/`, slashes kept). P6-T5. */
export function meshUrl(name: string, path: string): string {
  const parts = path.split('/').map(encodeURIComponent).join('/');
  return `/api/robots/${encodeURIComponent(name)}/meshes/${parts}`;
}

/** The boards, drivers and encoders the hardware setup offers. P6-T9. */
export async function fetchHardwareCatalog(): Promise<HardwareCatalogJson> {
  return json<HardwareCatalogJson>('GET', '/api/editor/hardware/catalog');
}

/** The pin problems of a profile (`[]`: none). P6-T9. */
export async function checkProfile(profile: ProfileJson): Promise<PinProblem[]> {
  return (await json<{ problems: PinProblem[] }>('POST', '/api/editor/hardware/check', { profile })).problems;
}

/** Save a hardware profile as `name` in the user folder; the reply says where. P6-T9. */
export async function saveProfile(name: string, profile: ProfileJson): Promise<SavedProfileJson> {
  return json<SavedProfileJson>('PUT', `/api/editor/profiles/${encodeURIComponent(name)}`, { profile });
}

/** The Arduino sketch of a profile's board (ADR-0015); `device` picks one when several have a board. P6-T9. */
export async function makeSketch(profile: ProfileJson, device?: string): Promise<SketchJson> {
  return json<SketchJson>('POST', '/api/editor/hardware/sketch', device === undefined ? { profile } : { profile, device });
}
