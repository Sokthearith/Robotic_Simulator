/**
 * The servo dialog before *Enable motors* (Phase 7 area G, P7-T20; ADR-0026,
 * SAFETY.md rule 12).
 *
 * An RC servo can't tell the board where it is, so the first pulse after
 * enable makes it jump to its saved park angle. Before every enable of a
 * robot with servos the backend refuses with `CONFIRM_NEEDED` and the servos'
 * park angles; this dialog names each one and its angle, and the enable is
 * sent again with `confirm_servos` only when the user presses *Turn the
 * motors on* (`app/servos.ts`). *Cancel* has the focus. A STOP, a lost device
 * or a lost connection while it is open closes it, and nothing is sent.
 */
import type { HardwareShell } from '../../app/hardware';
import type { WsClient } from '../../api/ws';
import { fallbackUnits, type JointUnits } from '../tuning/units';
import { callout, h, term } from './dom';
import { amount } from './model';

/** The dialog's lines: `gripper: jumps to 45°`, in the joint's display unit. */
export function servoLines(
  servos: Readonly<Record<string, number>>,
  unitsOf: (joint: string) => JointUnits,
): { joint: string; label: string; park: string }[] {
  return Object.entries(servos).map(([joint, park]) => {
    const u = unitsOf(joint);
    return { joint, label: u.label, park: amount(park, u, 1) };
  });
}

export class ServoDialog {
  readonly dialog: HTMLDialogElement;
  private readonly list: HTMLElement;
  private resolve: ((yes: boolean) => void) | null = null;
  private unitsOf: (joint: string) => JointUnits = fallbackUnits;

  constructor(
    hardware: Pick<HardwareShell, 'state' | 'subscribe'>,
    ws: Pick<WsClient, 'onStatus'>,
  ) {
    this.list = h('ul', { id: 'servo-list', class: 'g-servo-list' });
    const cancel = h('button', { id: 'servo-cancel', type: 'button', class: 'g-btn', onclick: () => this.finish(false) }, 'Cancel');
    this.dialog = h(
      'dialog',
      { id: 'servo-dialog', class: 'g-dialog', 'aria-labelledby': 'servo-title', 'aria-describedby': 'servo-why' },
      h('h2', { id: 'servo-title', class: 'g-dialog-title' }, 'Servos will jump when the motors turn on'),
      h(
        'p',
        { id: 'servo-why' },
        'This robot has ',
        term(
          'RC servos',
          'A hobby servo turns to the angle its pulses ask for. It has no sensor the board can read, so the board never knows where it really is.',
        ),
        '. When the motors turn on, each one jumps straight to its park angle, at its own full speed. After that it moves under the speed limit like the other joints.',
      ),
      this.list,
      callout(
        'warn',
        'Keep hands, cables and objects away from these joints. Keep STOP (Space) and the E-stop within reach.',
      ),
      h(
        'div',
        { class: 'g-actions g-dialog-actions' },
        cancel,
        h(
          'button',
          { id: 'servo-confirm', type: 'button', class: 'g-btn g-btn-primary', onclick: () => this.finish(true) },
          'Turn the motors on',
        ),
      ),
    );
    this.dialog.addEventListener('cancel', (ev) => {
      ev.preventDefault();
      this.finish(false);
    });
    document.body.append(this.dialog);

    // A STOP, a device that went away or a lost connection: the question is stale.
    let lastStop = hardware.state.lastStop;
    hardware.subscribe((s) => {
      if (s.lastStop !== lastStop) {
        lastStop = s.lastStop;
        this.finish(false);
      }
      if (s.devices.length === 0) this.finish(false);
    });
    ws.onStatus((status) => {
      if (status !== 'open') this.finish(false);
    });
  }

  setUnits(unitsOf: (joint: string) => JointUnits): void {
    this.unitsOf = unitsOf;
  }

  /** Ask; resolves true when the user confirms. Asking again while open answers the first with no. */
  ask(servos: Readonly<Record<string, number>>): Promise<boolean> {
    this.finish(false);
    this.list.replaceChildren(
      ...servoLines(servos, this.unitsOf).map((l) =>
        h(
          'li',
          { 'data-joint': l.joint },
          h('strong', {}, l.label),
          ' jumps to its park angle ',
          h('span', { class: 'g-mono', id: `servo-park-${l.joint.replace(/[^\w-]/g, '_')}` }, l.park),
        ),
      ),
    );
    return new Promise<boolean>((resolve) => {
      this.resolve = resolve;
      if (!this.dialog.open) this.dialog.showModal();
      (this.dialog.querySelector('#servo-cancel') as HTMLButtonElement | null)?.focus();
    });
  }

  private finish(yes: boolean): void {
    const resolve = this.resolve;
    this.resolve = null;
    if (this.dialog.open) this.dialog.close();
    resolve?.(yes);
  }
}
