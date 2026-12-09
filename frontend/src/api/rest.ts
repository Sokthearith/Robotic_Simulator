/**
 * Plain HTTP calls. Everything live goes over the WebSocket (`ws.ts`).
 *
 * The robot editor's calls (Phase 6, docs/PLAN-phase-6.md) are typed by
 * `messages.ts`; their routes live in `backend/.../api/editor/`. Kinematics
 * stay in the backend (ADR-0001): the editor sends a draft and draws the
 * frames that come back.
 */
import type {
  BuilderCatalogJson,
  BuilderPartsResult,
  CadAttachRequest,
  CadAttachResult,
  CatalogBoardJson,
  DraftStatsJson,
  EditorDraft,
  EditorPreview,
  EditorProblem,
  HardwareCatalogJson,
  OpenedDraft,
  PinProblem,
  PinRoleJson,
  SavedDraftJson,
  SavedProfileJson,
  SketchJson,
  UrdfExport,
  UrdfImportResult,
  WiringJson,
  WorkspaceJson,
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

/** A hardware profile as JSON (`hardware-profile/0.1` or `/0.2`, its `board` blocks included). */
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

/** A built-in or user robot file as a draft, to start from or to edit again. P6-T6. */
export async function openDraft(name: string): Promise<OpenedDraft> {
  return json<OpenedDraft>('GET', `${robot(name)}/draft`);
}

/** Save a draft as the user robot `name` (ROBOT_DESCRIPTION.md §13). P6-T6. */
export async function saveRobot(name: string, draft: EditorDraft): Promise<void> {
  await send('PUT', robot(name), { robot: draft });
}

/** Delete the user robot `name`. P6-T6. */
export async function deleteRobot(name: string): Promise<void> {
  await send('DELETE', robot(name));
}

/**
 * A URDF file as a draft, with a warning for each element that didn't carry
 * over. P6-T6. Phase 7 (ADR-0021): `meshes` are the STL, OBJ or GLB files it
 * names, base64 by file name; the backend converts them to GLB in the user
 * folder and lists them in the reply's `meshes`.
 */
export async function importUrdf(urdf: string, meshes: Record<string, string> = {}): Promise<UrdfImportResult & { meshes?: string[] }> {
  return json<UrdfImportResult & { meshes?: string[] }>(
    'POST',
    '/api/editor/urdf/import',
    Object.keys(meshes).length ? { urdf, meshes } : { urdf },
  );
}

/** Where robot `name` downloads as URDF (a link's `href`). P6-T6. */
export function urdfUrl(name: string): string {
  return `${robot(name)}.urdf`;
}

/**
 * Robot `name` as URDF text, and what URDF can't say exactly: the
 * `X-Urdf-Warnings` header, a JSON array of strings (a malformed one is
 * ignored: the file is still good). P6-T6.
 */
export async function fetchUrdf(name: string): Promise<UrdfExport> {
  const resp = await send('GET', urdfUrl(name));
  let warnings: string[] = [];
  try {
    const parsed: unknown = JSON.parse(resp.headers.get('X-Urdf-Warnings') ?? '[]');
    if (Array.isArray(parsed)) warnings = parsed.map(String);
  } catch {
    // a malformed header: keep the file
  }
  return { text: await resp.text(), warnings };
}

/** Where a mesh of robot `name` is served (`path` under its `meshes/`, slashes kept). P6-T5. */
export function meshUrl(name: string, path: string): string {
  const parts = path.split('/').map(encodeURIComponent).join('/');
  return `/api/robots/${encodeURIComponent(name)}/meshes/${parts}`;
}

// ---------------------------------------------------------------------------
// Hardware setup v2 (Phase 7, area E): the catalog's driver models and the
// wiring diagram. Mirrors backend/.../hardware/catalog.py (`to_json`) and
// hardware/wiring.py; extra fields on top of `messages.ts`'s Phase 6 types.

/** How the board reaches the motor: `motor` none (encoder only), a module (RC servo) or a separate driver. */
export interface ArchitectureJson {
  id: string;
  title: string;
  chain: string[];
  blurb: string;
  motor: 'none' | 'module' | 'driver';
}

export interface MotorKindJson {
  id: string;
  title: string;
  blurb: string;
  needs_driver: boolean;
}

/** A voltage range, V; null: not given (`note` says where to look). */
export interface VoltsJson {
  pin: string | null;
  min: number | null;
  max: number | null;
  note: string | null;
}

export interface LogicJson extends VoltsJson {
  /** The board's 3.3 V may power it. */
  from_mcu: boolean;
  /** The lowest voltage its inputs read as high (a 5 V-logic driver needs a level shifter). */
  input_high_min: number | null;
}

/** A pin the board drives for a driver model, with the driver's name for it. */
export interface SignalJson extends PinRoleJson {
  bus?: string | null;
  driver_pin?: string | null;
  kind?: 'pwm' | 'digital' | null;
}

/** A driver board, servo, or "no motor": the profile's `driver_model`. */
export interface DriverModelJson {
  id: string;
  title: string;
  vendor: string;
  architecture: string;
  motor_kind: string | null;
  /** The firmware driver (`drivers[].id`) that runs it; null: planned (`planned` says why). */
  firmware: string | null;
  planned: string | null;
  /** The model a channel without `driver_model` means (its firmware driver's generic entry). */
  default: boolean;
  logic: LogicJson | null;
  motor_supply: VoltsJson | null;
  signals: SignalJson[];
  outputs: string[];
  tie_offs: { pin: string; to: string }[];
  motor_feedback: Record<string, { title: string; pins: string[] }>;
  servo: { min_us: number; max_us: number; range_deg: number } | null;
  pwm_hz: number | null;
  notes: string[];
  source: string | null;
  /** What was checked against the source; false: nothing (a generic entry). */
  verified: string | false;
}

/** One architecture × motor kind: `reason` is why it is blocked, or null. */
export interface PairJson {
  architecture: string;
  motor_kind: string;
  reason: string | null;
}

/** The Phase 7 catalog: Phase 6's, plus architectures, motor kinds, driver models and their table. */
export type HardwareCatalogV2Json = Omit<HardwareCatalogJson, 'boards'> & {
  boards: (CatalogBoardJson & { logic_v?: number })[];
  architectures?: ArchitectureJson[];
  motor_kinds?: MotorKindJson[];
  models?: DriverModelJson[];
  pairs?: PairJson[];
};

/** A box of the wiring diagram; `col`/`row` place it (the board is column 0, supplies row -1, encoders row 1). */
export interface WiringNodeJson {
  id: string;
  kind: string;
  label: string;
  pins: string[];
  col: number;
  row: number;
  note: string | null;
}

/** `POST /api/editor/hardware/wiring`: one channel's wiring (`from`/`to` are `"<node id>:<pin>"`). */
export interface WiringV2Json extends Omit<WiringJson, 'nodes'> {
  title: string;
  architecture: string | null;
  nodes: WiringNodeJson[];
}

/** The boards, drivers, encoders and (Phase 7) driver models the hardware setup offers. P6-T9. */
export async function fetchHardwareCatalog(): Promise<HardwareCatalogV2Json> {
  return json<HardwareCatalogV2Json>('GET', '/api/editor/hardware/catalog');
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

// ---------------------------------------------------------------------------
// Phase 7 (docs/PLAN-phase-7.md). Each route answers 501 until its task lands:
// the call then rejects with a `RestError` whose message names the task.

/** `n` reachable points of robot `name` (fixed seed: the same points every time). P7-T4. */
export async function fetchWorkspace(name: string, n = 3000): Promise<WorkspaceJson> {
  return json<WorkspaceJson>('GET', `/api/robots/${encodeURIComponent(name)}/workspace?n=${n}`);
}

/** Where the last move's samples download as CSV (a link's `href`). P7-T3. */
export const MOTION_CSV_URL = '/api/motion/last.csv';

/** The templates, modules, tools, bases, styles and paint the builder offers. P7-T12. */
export async function fetchBuilderCatalog(): Promise<BuilderCatalogJson> {
  return json<BuilderCatalogJson>('GET', '/api/editor/builder/catalog');
}

/** The draft with its `part` visuals and fitted `capsule` collisions, and design warnings. P7-T12. */
export async function builderParts(draft: EditorDraft): Promise<BuilderPartsResult> {
  return json<BuilderPartsResult>('POST', '/api/editor/builder/parts', { robot: draft });
}

/** A v7.4 builder JSON file as a `robot-description/0.2` draft. P7-T12. */
export async function importV74(builder: unknown): Promise<BuilderPartsResult> {
  return json<BuilderPartsResult>('POST', '/api/editor/builder/import-v74', { builder });
}

/** Save a draft for *Try in the simulator*; open `/?robot=<reply.name>`. P7-T12. */
export async function saveTryDraft(name: string, draft: EditorDraft): Promise<SavedDraftJson> {
  return json<SavedDraftJson>('PUT', `/api/editor/drafts/${encodeURIComponent(name)}`, { robot: draft });
}

/** The stat bars of a draft: DOF, reach, horizontal reach, vertical range. P7-T12. */
export async function draftStats(draft: EditorDraft): Promise<DraftStatsJson> {
  return json<DraftStatsJson>('POST', '/api/editor/stats', { robot: draft });
}

/** One channel's wiring diagram as data (Phase 7, area E). */
export async function fetchWiring(profile: ProfileJson, device: string, channel: number): Promise<WiringV2Json> {
  return json<WiringV2Json>('POST', '/api/editor/hardware/wiring', { profile, device, channel });
}

/** Put CAD (STEP) parts on the saved user robot `name`; the backend places them and saves it (ADR-0032). */
export async function attachCad(name: string, request: CadAttachRequest): Promise<CadAttachResult> {
  return json<CadAttachResult>('POST', `/api/editor/robots/${encodeURIComponent(name)}/cad`, request);
}
