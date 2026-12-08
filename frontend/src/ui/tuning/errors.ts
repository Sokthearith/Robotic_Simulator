/**
 * The tuning requests' refusals in plain words (P5-T8; WEBSOCKET_API.md §6).
 * The code and the backend's text stay available; this is what the panel
 * says. Pure, no DOM (tests/unit/tuningGains.test.ts).
 */
import { detailLines, type ErrorDetails } from '../../api/messages';
import { refusalWords } from '../../app/motion';

/** Which request was refused. */
export type TuningAction = 'gains' | 'step' | 'record' | 'fit';

export interface TuningError {
  code: string;
  message: string;
  hint?: string;
  details?: ErrorDetails;
}

function sentence(text: string): string {
  const t = text.trim();
  if (!t) return t;
  const s = t[0]!.toUpperCase() + t.slice(1);
  return /[.!?…]$/.test(s) ? s : `${s}.`;
}

const NOTHING = 'Nothing was sent.';

export function tuningErrorWords(e: TuningError, action: TuningAction): string {
  const lines = detailLines(e.details);
  const details = lines.length ? ` (${lines.join('; ')})` : '';
  const hint = e.hint ? ` ${sentence(e.hint)}` : '';
  switch (e.code) {
    case 'NOT_AVAILABLE':
      return `This version of the backend can't do that yet. ${NOTHING} Update the app to use tuning.`;
    case 'HW_BUSY':
      return `Another tab or computer controls this device. ${NOTHING} Tune it from the tab that connected it.`;
    case 'NOT_SUPPORTED':
      return `This board can't do that: ${sentence(e.message + details)} ${NOTHING}${hint}`;
    case 'HW_NOT_READY':
      if (action === 'step') return refusalWords({ code: e.code, message: e.message });
      if (action === 'gains') {
        return `Not sent: ${sentence(e.message)} Map the joint to a channel in the connect wizard first.`;
      }
      return `Not ready: ${sentence(e.message)}${hint}`;
    case 'BAD_MESSAGE':
      if (action === 'fit') return `Couldn't fit a model: ${sentence(e.message + details)}${hint}`;
      return `The backend refused it: ${sentence(e.message + details)}${hint}`;
    case 'TIMEOUT':
      return "The backend didn't answer in time. Check that it is still running, then try again.";
    case 'DISCONNECTED':
    case 'CLOSED':
      return 'The connection to the backend was lost. It reconnects by itself: try again in a moment.';
    case 'OUT_OF_LIMITS':
    case 'COLLISION':
    case 'HW_FAULT':
    case 'HW_NOT_CONNECTED':
    case 'HW_TIMEOUT':
      return refusalWords(e);
    default:
      return `${sentence(e.message + details)}${hint}`;
  }
}
