/**
 * The Connect wizard (UI_DESIGN.md §5): ① choose a port → ② identify the
 * board → ③ map joints to channels → ④ test and enable (Phase 3).
 *
 * Two parts:
 * - `ConnectWizard` (`wizard.ts`): the state machine. It talks to the backend
 *   only through the WebSocket client (`hw.ports.list`, `hw.connect`,
 *   `hw.map`, `hw.disconnect`, `hw.stop`; in step ④ `session.set_mode`,
 *   `hw.enable`, `hw.disable`, `hw.jog`, `hw.set_zero`) and is unit-tested
 *   with a fake client. Step ④ hands over to the app shell through backend
 *   events only: the `session.mode` and `hw.motion` replies reach every
 *   listener of the client, so the shell sees hardware mode and enabled
 *   motors like any other change.
 * - `ConnectWizardView` (`view/`): a modal dialog that renders that state. A
 *   modal makes the rest of the page inert, so the dialog has its **own STOP
 *   button** whenever a device is connected (SAFETY.md rule 10).
 *
 * The wizard knows capabilities, never board types (CLAUDE.md): a port's
 * `hint` is shown as a guess, and nothing depends on it.
 *
 * | File                  | What                                                    |
 * |-----------------------|---------------------------------------------------------|
 * | `types.ts`            | the wizard's state, its steps and constants             |
 * | `address.ts`          | network addresses (ADR-0010) and what the browser remembers |
 * | `device.ts`           | a device in words; the robot file's mapping             |
 * | `errors.ts`           | backend errors in plain words                           |
 * | `format.ts`           | SI values in display units                              |
 * | `wizard.ts`           | `ConnectWizard`                                         |
 * | `view/view.ts`        | `ConnectWizardView`: the dialog, its frame, focus, live numbers |
 * | `view/portStep.ts` … `testStep.ts` | one file per step                          |
 * | `view/dom.ts`         | the element builder and small shared parts              |
 *
 * Other modules import from this file only.
 */
import './connectWizard.css';

export { ConnectWizard } from './wizard';
export { ConnectWizardView } from './view/view';
export {
  BAUD_RATES,
  DEFAULT_BAUD,
  JOG_ANGLE,
  JOG_LENGTH,
  MAX_FAKE_CHANNELS,
  SETTLE_TIMEOUT_MS,
  STEPS,
  type JogResult,
  type MapRow,
  type PortChoice,
  type TestBusy,
  type TestRow,
  type TestState,
  type WizardClient,
  type WizardError,
  type WizardState,
  type WizardStep,
} from './types';
export {
  DEFAULT_TCP_PORT,
  MAX_RECENT,
  NETWORK_NOTICE,
  NO_MEMORY,
  browserMemory,
  formatAddress,
  parseNetAddress,
  type NetAddress,
  type WizardMemory,
} from './address';
export { deviceName, deviceWhere } from './device';
export { formatValue, readoutText } from './format';
