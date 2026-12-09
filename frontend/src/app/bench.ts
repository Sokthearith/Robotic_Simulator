/**
 * The bench confirmation (Phase 7 area G, ADR-0029, SAFETY.md rule 11).
 *
 * Calibration moves, automatic tuning and the motor lab's test patterns move
 * real motors with no person choosing each target. The backend allows them
 * only after the user confirms, in this session, that the motors are on the
 * bench (off the mechanism, or the joint free to turn) and the E-stop is in
 * reach (`hw.bench.confirm`). It sends `hw.bench {confirmed: false, reason}`
 * when the confirmation is cleared (a reconnect, a fault, a new robot), and a
 * new connection starts unconfirmed.
 *
 * One store per WebSocket client (`benchFor`), shared by the calibration
 * wizard and the motor lab. No DOM; unit-tested in `tests/unit/bench.test.ts`.
 */
import type { HwBench } from '../api/messages';
import type { WsClient } from '../api/ws';

export type BenchClient = Pick<WsClient, 'on' | 'onStatus' | 'request'>;

export interface BenchState {
  confirmed: boolean;
  /** Why it was cleared, in the backend's words (null: never confirmed, or confirmed). */
  reason: string | null;
}

type Listener = (s: Readonly<BenchState>) => void;

export class BenchConfirmation {
  private s: BenchState = { confirmed: false, reason: null };
  private readonly listeners = new Set<Listener>();

  constructor(private readonly client: BenchClient) {
    client.on('hw.bench', (m) => this.onBench(m));
    client.onStatus((status) => {
      // A new (or lost) session has no confirmation (ADR-0029: asked again after a reconnect).
      if (this.s.confirmed) this.set({ confirmed: false, reason: status === 'open' ? 'the page reconnected to the backend' : 'the connection to the backend was lost' });
    });
  }

  get state(): Readonly<BenchState> {
    return this.s;
  }

  get confirmed(): boolean {
    return this.s.confirmed;
  }

  subscribe(listener: Listener): () => void {
    this.listeners.add(listener);
    return () => this.listeners.delete(listener);
  }

  /** Send `hw.bench.confirm`: both answers must be yes. Rejects with the server's error. */
  async confirm(): Promise<boolean> {
    const reply = await this.client.request({ type: 'hw.bench.confirm', on_bench: true, estop_in_reach: true });
    this.onBench(reply);
    return reply.confirmed;
  }

  private onBench(m: HwBench): void {
    this.set({ confirmed: m.confirmed, reason: m.confirmed ? null : (m.reason ?? null) });
  }

  private set(s: BenchState): void {
    if (s.confirmed === this.s.confirmed && s.reason === this.s.reason) return;
    this.s = s;
    for (const l of this.listeners) l(this.s);
  }
}

const STORES = new WeakMap<object, BenchConfirmation>();

/** The one bench store of this client. */
export function benchFor(client: BenchClient): BenchConfirmation {
  let store = STORES.get(client);
  if (!store) STORES.set(client, (store = new BenchConfirmation(client)));
  return store;
}

/** The bench rules in plain words (SAFETY.md rule 11), for every place that moves motors on the bench. */
export const BENCH_LIMITS_WORDS =
  'Every test move goes at most 15° (or 15 mm) from where it starts, at no more than 25 % of the joint’s top speed.';
