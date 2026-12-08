/**
 * Plays a program through the backend (`program.run`, `program.stop`) and
 * follows it (`program.progress`, `program.done`). No DOM: the panel draws
 * `RunState` (tests/unit/program.test.ts plays the backend).
 *
 * A program the backend refuses comes back either as `program.checked` with
 * `ok: false` or as an error (`COLLISION` with the first contact, `SIM_ONLY`
 * on hardware, ...). Both become a `refused` state naming the waypoint
 * whose segment is at fault, when there is one.
 */
import type {
  PlanCollisionJson,
  ProgramChecked,
  ProgramCollisionDetails,
  ProgramDone,
  ProgramJson,
  ProgramProgress,
} from '../../../api/messages';
import { WsRequestError, type WsClient } from '../../../api/ws';

export type RunState =
  | { kind: 'idle' }
  | { kind: 'starting' }
  | { kind: 'playing'; t: number; duration: number; segment: number; cycle: number }
  | { kind: 'refused'; message: string; segment: number | null }
  | { kind: 'done'; reason: ProgramDone['reason']; t: number; message: string | null };

export type RunnerClient = Pick<WsClient, 'request' | 'on'> & Partial<Pick<WsClient, 'onStatus'>>;

/** `"upper_arm and floor"`, `"upper_arm and floor; link_2 and base"`. */
export function pairWords(pairs: readonly (readonly [string, string])[]): string {
  return pairs.map(([a, b]) => `${a} and ${b}`).join('; ');
}

/** The sentence for a collision found while planning. */
export function collisionWords(c: Pick<PlanCollisionJson, 'pairs' | 't' | 'segment'>): string {
  const where = c.segment === undefined ? '' : ` on the way to waypoint ${c.segment + 1}`;
  return `Refused: ${pairWords(c.pairs) || 'parts'} would touch${where}, ${c.t.toFixed(2)} s into the program.`;
}

/** A refused `program.checked` as a state. */
export function refusedFromChecked(reply: ProgramChecked): RunState {
  if (reply.collision) {
    return { kind: 'refused', message: collisionWords(reply.collision), segment: reply.collision.segment ?? reply.segment ?? null };
  }
  const where = reply.segment === undefined ? '' : ` (waypoint ${reply.segment + 1})`;
  return { kind: 'refused', message: `Refused${where}: ${reply.reason ?? 'the program cannot be played.'}`, segment: reply.segment ?? null };
}

/** `s` ending in a full stop. */
export function sentence(s: string): string {
  const t = s.trim();
  return /[.!?]$/.test(t) ? t : `${t}.`;
}

function isProgramCollision(d: unknown): d is ProgramCollisionDetails {
  return !!d && typeof d === 'object' && Array.isArray((d as ProgramCollisionDetails).pairs) && typeof (d as ProgramCollisionDetails).t === 'number';
}

/** A refused request (`WsRequestError`) as a state. */
export function refusedFromError(err: unknown): RunState {
  if (err instanceof WsRequestError) {
    if (err.code === 'COLLISION' && isProgramCollision(err.detailData)) {
      return { kind: 'refused', message: collisionWords(err.detailData), segment: err.detailData.segment ?? null };
    }
    const hint = err.hint ? ` ${sentence(err.hint)}` : '';
    return { kind: 'refused', message: `Refused: ${sentence(err.message)}${hint}`, segment: null };
  }
  return { kind: 'refused', message: `Refused: ${err instanceof Error ? err.message : String(err)}`, segment: null };
}

export class ProgramRunner {
  private s: RunState = { kind: 'idle' };
  private readonly off: (() => void)[];

  constructor(
    private readonly client: RunnerClient,
    private readonly onChange: (state: RunState) => void,
  ) {
    this.off = [
      client.on('program.progress', (m) => this.onProgress(m)),
      client.on('program.done', (m) => this.onDone(m)),
    ];
    // The backend stops a program when its session ends: so does the panel.
    const offStatus = client.onStatus?.((status) => {
      if (status === 'closed' && this.playing) {
        this.set({ kind: 'done', reason: 'error', t: 0, message: 'the connection to the backend was lost' });
      }
    });
    if (offStatus) this.off.push(offStatus);
  }

  get state(): RunState {
    return this.s;
  }

  get playing(): boolean {
    return this.s.kind === 'playing' || this.s.kind === 'starting';
  }

  /** Check and play `program` in the simulator; resolves once it starts (or is refused). */
  async play(program: ProgramJson, loop: boolean): Promise<void> {
    this.set({ kind: 'starting' });
    try {
      const reply = await this.client.request({ type: 'program.run', program, ...(loop ? { loop } : {}) });
      if (!reply.ok) {
        this.set(refusedFromChecked(reply));
        return;
      }
      // program.progress may already have arrived: keep it.
      if (this.s.kind === 'starting') this.set({ kind: 'playing', t: 0, duration: reply.duration, segment: 0, cycle: 0 });
    } catch (err) {
      this.set(refusedFromError(err));
    }
  }

  async stop(): Promise<void> {
    try {
      await this.client.request({ type: 'program.stop' });
    } catch (err) {
      // Nothing was playing (or the link is gone): the program is not running either way.
      if (this.playing) this.set({ kind: 'done', reason: 'stopped', t: 0, message: err instanceof Error ? err.message : null });
    }
  }

  /** Forget a refusal or a finished run (e.g. the program was edited). */
  clear(): void {
    if (!this.playing) this.set({ kind: 'idle' });
  }

  dispose(): void {
    for (const off of this.off) off();
  }

  private onProgress(m: ProgramProgress): void {
    this.set({ kind: 'playing', t: m.t, duration: m.duration, segment: m.segment, cycle: m.cycle ?? 0 });
  }

  private onDone(m: ProgramDone): void {
    this.set({ kind: 'done', reason: m.reason, t: m.t, message: m.message ?? null });
  }

  private set(s: RunState): void {
    this.s = s;
    this.onChange(s);
  }
}
