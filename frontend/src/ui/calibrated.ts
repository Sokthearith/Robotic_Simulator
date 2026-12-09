/**
 * The "✓ calibrated" marks (Phase 7 area G, P7-T26; ADR-0027).
 *
 * `hw.calib.save` writes a `calibrated` block to each joint's channel in the
 * hardware profile, and answers `hw.profile_saved` with what it wrote in
 * plain words (`"shoulder: gear ratio, gains, calibrated"`). This module
 * keeps the joints whose line says `calibrated`, shows them in the status bar
 * through the shell's hook (`calibratedJoints`) and in the calibration
 * wizard. The marks belong to the loaded robot: a new robot clears them.
 *
 * Picked up by `ui/sim/index.ts` when this file exists.
 */
import type { HwProfileSaved, RobotModelJson } from '../api/messages';
import type { WsClient } from '../api/ws';
import type { SimToolContext, SimToolHandle } from './sim';

/** The joints a `hw.profile_saved` marks as calibrated. */
export function calibratedFrom(msg: Pick<HwProfileSaved, 'saved'>): string[] {
  const out: string[] = [];
  for (const line of msg.saved) {
    const at = line.indexOf(':');
    if (at <= 0) continue;
    const joint = line.slice(0, at).trim();
    const what = line
      .slice(at + 1)
      .split(',')
      .map((w) => w.trim().toLowerCase());
    if (what.includes('calibrated') && !out.includes(joint)) out.push(joint);
  }
  return out;
}

type Listener = (joints: readonly string[]) => void;

export class CalibratedMarks {
  private joints: string[] = [];
  private robot: string | null = null;
  private readonly listeners = new Set<Listener>();

  constructor(client: Pick<WsClient, 'on'>) {
    client.on('hw.profile_saved', (m) => this.add(calibratedFrom(m)));
  }

  get list(): readonly string[] {
    return this.joints;
  }

  has(joint: string): boolean {
    return this.joints.includes(joint);
  }

  subscribe(listener: Listener): () => void {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  /** A new robot: its joints aren't the old one's, even when the names match. */
  setRobot(name: string): void {
    if (name === this.robot) return;
    this.robot = name;
    this.set([]);
  }

  add(joints: readonly string[]): void {
    const next = [...this.joints];
    for (const j of joints) if (!next.includes(j)) next.push(j);
    if (next.length !== this.joints.length) this.set(next);
  }

  private set(joints: string[]): void {
    this.joints = joints;
    for (const l of this.listeners) l(this.joints);
  }
}

const STORES = new WeakMap<object, CalibratedMarks>();

/** The one marks store of this client. */
export function marksFor(client: Pick<WsClient, 'on'>): CalibratedMarks {
  let store = STORES.get(client);
  if (!store) STORES.set(client, (store = new CalibratedMarks(client)));
  return store;
}

export function mount(ctx: SimToolContext): SimToolHandle {
  const marks = marksFor(ctx.ws);
  ctx.shellView.setHooks({ calibratedJoints: () => marks.list });
  // Redraw the status bar now rather than at its next refresh.
  marks.subscribe(() => ctx.shellView.setHooks({}));
  return { setRobot: (model: RobotModelJson) => marks.setRobot(model.name) };
}
