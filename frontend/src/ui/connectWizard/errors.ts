/** What the backend refused, in plain words first (UI_DESIGN.md: beginner-first); its own words go in the details. */
import { WsRequestError } from '../../api/ws';
import { sentence } from '../../app/motion';
import { NO_SET_ZERO } from '../capabilities';
import { DEFAULT_TCP_PORT, formatAddress } from './address';
import type { PortChoice, TestState, WizardError } from './types';

export function toWizardError(err: unknown): WizardError {
  if (err instanceof WsRequestError) {
    return {
      code: err.code,
      message: err.message,
      ...(err.hint ? { hint: err.hint } : {}),
      ...(err.details?.length ? { details: err.details } : {}),
    };
  }
  return {
    code: 'ERROR',
    message: err instanceof Error ? err.message : String(err),
  };
}

/**
 * A failed connect in plain words. Over the network the usual causes are a
 * wrong address, a board that is off or on another network, and another
 * computer already connected (ADR-0010: one client at a time).
 */
export function connectError(err: unknown, choice: PortChoice): WizardError {
  const e = toWizardError(err);
  if (choice.kind !== 'tcp') return e;
  const where = formatAddress(choice);
  const words = (message: string, hint: string): WizardError => ({
    code: e.code,
    message,
    hint,
    details: [e.message, ...(e.details ?? [])],
  });
  switch (e.code) {
    case 'HW_BUSY':
      return words(
        `Another computer is connected to the device at ${where}.`,
        'A network board serves one computer at a time. Disconnect it there, or restart the board, then try again.',
      );
    case 'HW_TIMEOUT':
      return words(
        `No answer from ${where} within 2 seconds.`,
        'Check the address, that the board is powered, and that it is on the same network as this computer.',
      );
    case 'HW_NOT_CONNECTED':
      return words(
        `Couldn't connect to ${where}.`,
        `Check the address and the port (${DEFAULT_TCP_PORT} unless your board says otherwise). The details say what went wrong.`,
      );
    default:
      return e;
  }
}

type TestAction = 'enable' | 'disable' | 'jog' | 'flip' | 'zero';

/** Step ④ is turning the motors off itself, so their going off is no surprise. */
export function turningOff(t: TestState): boolean {
  return t.busy === 'motors-off' || t.busy === 'flip';
}

/** How to zero the joints, for the motors that wait for it (SAFETY.md rule 8). */
export const ZERO_FIRST_HINT =
  'With the motors off, move each joint by hand to its zero position, then press Set zero here on its row below.';

export const ZERO_NEEDS_OFF: WizardError = {
  code: 'HW_NOT_READY',
  message: 'A zero can only be set with the motors off.',
  hint: 'Turn the motors off, then press Set zero here again.',
};

/** Plain words first; what the backend said goes in the details (UI_DESIGN.md: beginner-first). */
export function plainError(err: unknown, action: TestAction): WizardError {
  const e = toWizardError(err);
  const words = (message: string, hint?: string): WizardError => ({
    code: e.code,
    message,
    ...(hint ? { hint } : {}),
    details: [e.message, ...(e.details ?? [])],
  });
  switch (e.code) {
    case 'HW_NOT_READY':
      if (action === 'enable')
        return words(
          "The motors can't be turned on yet.",
          'Every joint needs a channel, and a position reading inside its limits. The details say what is missing.',
        );
      if (action === 'jog') return words("The joint can't move: the motors are off.", 'Turn the motors on first.');
      if (action === 'zero') return words(ZERO_NEEDS_OFF.message, ZERO_NEEDS_OFF.hint);
      return words("That isn't possible right now.");
    case 'HW_NOT_HOMED':
      // The backend's words name the joints; it asks the board, so a restart that lost a zero shows here.
      return {
        code: e.code,
        message: sentence(e.message),
        hint: e.hint ? sentence(e.hint) : ZERO_FIRST_HINT,
      };
    case 'HW_FAULT':
      return words(
        'The board reports a fault, so the motors stay off.',
        'Close this window, check the robot, then press Clear fault in the red banner and try again.',
      );
    case 'HW_BUSY':
      return words(
        'Another window or tab controls this device.',
        'Test it from that tab. You can still press STOP here.',
      );
    case 'HW_NOT_CONNECTED':
      return words("The device isn't connected anymore.", 'Go back to step 1 and connect it again.');
    case 'OUT_OF_LIMITS':
      return action === 'zero'
        ? words("That zero is outside the joint's limits.")
        : words('That move would go past the joint limit, so nothing moved.', 'Jog the other way.');
    case 'COLLISION':
      return words('That move would make the robot hit itself or the floor, so nothing moved.', 'Jog the other way.');
    case 'HW_TIMEOUT':
      return words("The board didn't answer in time.", 'Check the cable and the link, then try again.');
    case 'NOT_SUPPORTED':
      return action === 'zero' ? words(NO_SET_ZERO) : words("This board can't do that, so nothing was sent.", e.hint);
    case 'DISCONNECTED':
      return words('The connection to the backend was lost.', 'Wait for it to reconnect, then try again.');
    default:
      return e;
  }
}
