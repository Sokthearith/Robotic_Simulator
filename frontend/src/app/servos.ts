/**
 * *Enable motors* with RC servo joints (Phase 7 area G, P7-T20; ADR-0026,
 * SAFETY.md rule 12).
 *
 * An RC servo has no position the board can read: the first pulse after
 * enable makes it jump to its saved **park angle**. So the backend refuses
 * every `hw.enable` of a robot with servos with `CONFIRM_NEEDED`, `details:
 * {servos: {joint: park angle}}`, until the request names each servo and the
 * angle the user was shown (`confirm_servos`). Nothing moves before that.
 *
 * `enableWithServos` sends `hw.enable`; on that refusal it asks the user
 * (`ask`, the servo dialog) and, on yes, sends it again with exactly the angles
 * shown. Every enable asks again: the answer is never remembered. Used by the
 * shell's *Enable motors* and by the connect wizard's step ④. No DOM.
 */
import type { HwMotion, ServoConfirmDetails } from '../api/messages';
import { WsRequestError, type WsClient } from '../api/ws';

/** Shows the servos and their park angles (rad or m); resolves true when the user confirms. */
export type ServoAsk = (servos: Readonly<Record<string, number>>) => Promise<boolean>;

/** The servos a `CONFIRM_NEEDED` from `hw.enable` names, or null for any other error. */
export function servoDetails(err: unknown): Record<string, number> | null {
  if (!(err instanceof WsRequestError) || err.code !== 'CONFIRM_NEEDED') return null;
  const data = err.detailData as Partial<ServoConfirmDetails> | undefined;
  const servos = data && typeof data === 'object' && !Array.isArray(data) ? data.servos : undefined;
  if (!servos || typeof servos !== 'object') return null;
  const out: Record<string, number> = {};
  for (const [joint, park] of Object.entries(servos)) {
    if (typeof park !== 'number' || !Number.isFinite(park)) return null;
    out[joint] = park;
  }
  return Object.keys(out).length ? out : null;
}

/** The user said no to the servo dialog: the motors stay off. */
export class ServoEnableCancelled extends WsRequestError {
  constructor() {
    super('CONFIRM_NEEDED', 'the motors stay off: the servo check was cancelled');
    this.name = 'ServoEnableCancelled';
  }
}

/**
 * `hw.enable`, and once more with `confirm_servos` when the backend asks and
 * the user agrees. Rejects like `request`, or with `ServoEnableCancelled`.
 */
export async function enableWithServos(
  client: Pick<WsClient, 'request'>,
  ask: ServoAsk | null | undefined,
): Promise<HwMotion> {
  try {
    return await client.request({ type: 'hw.enable' });
  } catch (err) {
    const servos = servoDetails(err);
    if (!servos || !ask) throw err;
    if (!(await ask(servos))) throw new ServoEnableCancelled();
    return client.request({ type: 'hw.enable', confirm_servos: servos });
  }
}
