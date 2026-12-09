/** The Connect wizard's state: its steps, what the user chose, the mapping rows (step ③) and the test rows (step ④). */
import type { DisplayUnit, HwDevice, HwStatus, JointJson, JointMapping, Mode, PortEntry } from '../../api/messages';
import type { WsClient } from '../../api/ws';
import type { ZeroedChannel } from '../../app/motion';
import type { NetAddress } from './address';

/** The part of `WsClient` the wizard uses (tests pass a fake). */
export type WizardClient = Pick<WsClient, 'request' | 'send' | 'on'>;

export type WizardStep = 'port' | 'identify' | 'map' | 'test';

export const STEPS: readonly { id: WizardStep; title: string }[] = [
  { id: 'port', title: 'Choose a port' },
  { id: 'identify', title: 'Identify' },
  { id: 'map', title: 'Map joints' },
  { id: 'test', title: 'Test & enable' },
];

/** Serial speeds offered; the protocol default is 921600 (ADR-0007). */
export const BAUD_RATES = [115_200, 230_400, 460_800, 921_600] as const;
export const DEFAULT_BAUD = 921_600;
/** A simulated device has 1 to 7 channels (one TELEMETRY line must hold them). */
export const MAX_FAKE_CHANNELS = 7;

/**
 * What to connect to. `serial`: a port (`typed`: a path the user entered, e.g. a
 * pseudo-terminal, kept even when the port list doesn't show it). `tcp`: a board
 * on the network (ADR-0010). `fake`: the simulated device.
 */
export type PortChoice =
  { kind: 'serial'; port: string; typed?: boolean } | { kind: 'tcp'; host: string; port: number } | { kind: 'fake' };

export interface WizardError {
  code: string;
  message: string;
  hint?: string;
  /** What the backend said, for the curious and for bug reports. */
  details?: string[];
}

/** One jog step: 5° for a revolute joint, 5 mm for a prismatic one (SI). */
export const JOG_ANGLE = (5 * Math.PI) / 180;
export const JOG_LENGTH = 0.005;
/** A jog counts as finished once the measured position is this close to its target (SI). */
export const SETTLE_ANGLE = (0.25 * Math.PI) / 180;
export const SETTLE_LENGTH = 0.00025;
/** After this long the result is shown even if the target wasn't reached. */
export const SETTLE_TIMEOUT_MS = 3000;

/** The last jog of a joint in step ④. Positions are SI and measured. */
export interface JogResult {
  delta: number;
  /** Measured just before the jog. */
  before: number;
  /** The commanded position after the jog. */
  target: number;
  /** The measured position reached the target (or stopped trying). */
  settled: boolean;
}

/** One mapped joint in step ④. */
export interface TestRow {
  joint: string;
  label: string;
  unit: DisplayUnit;
  prismatic: boolean;
  direction: 1 | -1;
  jog: JogResult | null;
  /** The user saw it move the right way. */
  checked: boolean;
  /** What just happened on this row, in plain words. */
  note: string | null;
  error: WizardError | null;
  /** Set zero was asked for with the motors on: offer to turn them off. */
  zeroNeedsOff: boolean;
}

export type TestBusy = 'motors-on' | 'motors-off' | 'jog' | 'flip' | 'zero' | 'finish';

export interface TestState {
  /** The session's mode, from `session.mode` and `state`. */
  mode: Mode;
  /** The motors are enabled (`hw.motion`, `state`). */
  enabled: boolean;
  /** Measured joint positions in `joints` order (SI), from `state` in hardware mode. */
  measured: number[] | null;
  rows: TestRow[];
  busy: null | TestBusy;
  error: WizardError | null;
  /** Something that happened without the user asking, e.g. STOP turned the motors off. */
  notice: string | null;
  /** The latest result, read out by screen readers. */
  announce: string;
  /** Skip tests was pressed: the warning and its confirm button are shown. */
  confirmSkip: boolean;
}

export function initialTest(): TestState {
  return {
    mode: 'simulation',
    enabled: false,
    measured: null,
    rows: [],
    busy: null,
    error: null,
    notice: null,
    announce: '',
    confirmSkip: false,
  };
}

/** One joint in step ③. Values are SI (rad or m); the view converts for display. */
export interface MapRow {
  joint: string;
  label: string;
  unit: DisplayUnit;
  /** `null`: not connected to any channel. */
  channel: number | null;
  gear_ratio: number;
  direction: 1 | -1;
  zero_offset: number;
  /** Prefilled from the robot file's `hardware` block. */
  fromRobotFile: boolean;
  /** The joint is mapped on another device; saving with no channel here leaves that mapping alone. */
  otherDevice: string | null;
  error: string | null;
}

export interface WizardState {
  open: boolean;
  step: WizardStep;
  ports: PortEntry[];
  /** True once `hw.ports.list` has answered at least once. */
  portsListed: boolean;
  choice: PortChoice | null;
  baud: number;
  fakeChannels: number;
  /** Network: the address fields as typed. */
  netHost: string;
  netPort: string;
  /** Why the typed address can't be used, in plain words; null when it can (or nothing is typed). */
  netError: string | null;
  /** Network addresses connected to before, most recent first. */
  recent: NetAddress[];
  /** The network notice (ADR-0010) was read in this browser. */
  netNoticeRead: boolean;
  /** The notice is showing: Connect waits until it is read. */
  netNotice: boolean;
  busy: null | 'ports' | 'connecting' | 'mapping' | 'disconnecting';
  error: WizardError | null;
  /** Something that happened without the user asking, e.g. the device went away. */
  notice: string | null;
  /** The device the wizard works with. */
  device: HwDevice | null;
  /** Every connected device this tab knows about (for "use a connected device"). */
  devices: HwDevice[];
  link: HwStatus | null;
  joints: JointJson[];
  rows: MapRow[];
  /** The mapping the backend holds for this tab (`hw.mapping`). */
  mapped: JointMapping[];
  /** Step ④: test and enable. */
  test: TestState;
  /**
   * Joints zeroed with *Set zero here* (`hw.zeroed`) since their device connected. The motors can't
   * be enabled until every joint whose device can set a zero is (SAFETY.md rule 8).
   */
  zeroed: ZeroedChannel[];
}
