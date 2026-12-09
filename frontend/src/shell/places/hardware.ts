/**
 * The Hardware place (Phase 8 S3, ADR-0031, docs/UI_DESIGN.md §2, §5–§6):
 *
 * - **Devices** (`devices.ts`): a card per connected device and the button
 *   that opens the connect wizard.
 * - **Motors**: the steps before *Enable motors* and the hardware note,
 *   shared with the Lab (`shell/motors.ts`).
 * - **Hardware setup** (`hardwareSetup.ts`, `#/hardware/setup`).
 *
 * Nothing here knows a board (CLAUDE.md): devices are listed by what they report.
 */
import type { HardwareShell } from '../../app/hardware';
import type { ConnectWizard } from '../../ui/connectWizard';
import { byId } from '../../ui/dom';
import { drawIcons } from '../../ui/icons';
import type { Router } from '../router';
import { DeviceList } from './devices';
import { HardwareSetup } from './hardwareSetup';
import './hardware.css';

export interface HardwarePlaceDeps {
  hardware: HardwareShell;
  wizard: ConnectWizard;
  router: Router;
  /** Mounts the robot editor (once) and resolves when `#editor-hardware` exists. */
  loadEditor(): Promise<unknown>;
}

export function mountHardwarePlace({ hardware, wizard, router, loadEditor }: HardwarePlaceDeps): void {
  drawIcons();
  byId('hw-connect').addEventListener('click', () => wizard.open());
  new DeviceList(hardware, wizard);
  new HardwareSetup(router, loadEditor);
}
