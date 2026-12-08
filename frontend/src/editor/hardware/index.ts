/**
 * The per-joint hardware setup (P6-T10; docs/PLAN-phase-6.md Step 5,
 * ADR-0019, docs/HARDWARE_SETUP.md).
 *
 * `mount(root, state)` builds the view inside `root` (`#editor-hardware` on
 * `editor.html`): a card per board (catalog board, link, transport, CAN back
 * end, bit rate, crystal, transceiver, CAN pins) and a card per joint (board,
 * channel, driver, encoder, CAN node id and other settings, pins, gear ratio,
 * direction). Every option is catalog data (`GET /api/editor/hardware/catalog`):
 * this code names no board. When a device is connected (`hw.device` with its
 * `CAPABILITIES`, over the existing WebSocket; nothing is sent to it), a board
 * linked to it offers only what each channel reports.
 *
 * Each change is checked by the backend (`POST …/check`, debounced); the
 * problems show in plain words next to their field. *Save profile* writes the
 * profile to the user folder (`PUT /api/editor/profiles/{name}`); *Download
 * sketch* saves the board's Arduino sketch (`POST …/sketch`). The page follows
 * the editor's shared selection: the selected joint's card is highlighted, and
 * working in a card selects its joint.
 *
 * The data and the rules are in `model.ts` (pure, unit-tested); this file only
 * draws them and wires the events.
 */
import {
  CircleAlert,
  CircleCheck,
  Cpu,
  Download,
  Info,
  Plug,
  Plus,
  Save,
  Trash2,
  TriangleAlert,
  createElement,
  type IconNode,
} from 'lucide';
import type { HardwareCatalogJson, HwDevice, PinProblem, PinRoleJson, RobotSummary, ServerMessage } from '../../api/messages';
import { checkProfile, fetchHardwareCatalog, makeSketch, saveProfile } from '../../api/rest';
import { WsClient } from '../../api/ws';
import { fetchRobotList, fetchRobotModel, movingJoints } from '../../robots/description';
import type { EditorState } from '../selection';
import './hardware.css';
import {
  NAME_RULE,
  addBoard,
  boardNeedsCan,
  boardOf,
  buildProfile,
  canBackendOf,
  channelCaps,
  channelChoices,
  driverChoices,
  driverOf,
  encoderChoices,
  encoderOf,
  followDevices,
  initialState,
  jointPinRoles,
  linkDevice,
  localProblems,
  pinLabel,
  removeBoard,
  routeProblem,
  setBoardId,
  setCanBackend,
  setJointBoard,
  setJointChannel,
  setJointDriver,
  tally,
  updateBoard,
  updateJoint,
  type BoardSetup,
  type JointInfo,
  type JointSetup,
  type LiveDevice,
  type Pin,
  type ProblemPlace,
  type ProfileIndex,
  type SetupState,
  type TransportSetup,
} from './model';

type TransportSerial = Extract<TransportSetup, { type: 'serial' }>;

/** The part of the WebSocket client the setup uses: it only listens. */
export interface LiveSource {
  on<T extends ServerMessage['type']>(type: T, handler: (msg: Extract<ServerMessage, { type: T }>) => void): () => void;
  connect?(): void;
  close?(): void;
}

/** The backend calls, replaceable in tests. */
export interface HardwareApi {
  catalog: typeof fetchHardwareCatalog;
  check: typeof checkProfile;
  save: typeof saveProfile;
  sketch: typeof makeSketch;
  robots: () => Promise<RobotSummary[]>;
  joints: (robot: string) => Promise<JointInfo[]>;
}

export interface HardwareOptions {
  api?: Partial<HardwareApi>;
  /** Where connected devices come from (default: a WebSocket client of its own; `null`: none). */
  live?: LiveSource | null;
  /** How long to wait after a change before asking the backend to check (ms). */
  checkDelayMs?: number;
}

export interface HardwareHandle {
  destroy(): void;
}

const defaultApi: HardwareApi = {
  catalog: fetchHardwareCatalog,
  check: checkProfile,
  save: saveProfile,
  sketch: makeSketch,
  robots: fetchRobotList,
  joints: async (robot) => movingJoints(await fetchRobotModel(robot)),
};

// ---------------------------------------------------------------------------
// DOM helpers

type Child = Node | string | null | false | undefined;
type Attrs = Record<string, string | number | boolean | null | undefined | ((ev: Event) => void)>;

function h<K extends keyof HTMLElementTagNameMap>(tag: K, attrs: Attrs = {}, ...children: Child[]): HTMLElementTagNameMap[K] {
  const el = document.createElement(tag);
  for (const [key, value] of Object.entries(attrs)) {
    if (value === null || value === undefined || value === false) continue;
    if (typeof value === 'function') el.addEventListener(key.slice(2), value);
    else if (key === 'class') el.className = String(value);
    else el.setAttribute(key, value === true ? '' : String(value));
  }
  for (const child of children) if (child !== null && child !== false && child !== undefined) el.append(child);
  return el;
}

function icon(node: IconNode, size = 16): SVGElement {
  const svg = createElement(node);
  svg.setAttribute('width', String(size));
  svg.setAttribute('height', String(size));
  svg.setAttribute('aria-hidden', 'true');
  svg.classList.add('hws-icon');
  return svg;
}

const LEVEL_WORD: Record<PinProblem['level'], string> = { error: 'Problem', warning: 'Warning', info: 'Note' };
const LEVEL_ICON: Record<PinProblem['level'], IconNode> = { error: CircleAlert, warning: TriangleAlert, info: Info };

const hz = (value: number): string => (value >= 1e6 ? `${value / 1e6} MHz` : `${value / 1e3} kHz`);
const bitrate = (value: number): string => (value >= 1e6 ? `${value / 1e6} Mbit/s` : `${value / 1e3} kbit/s`);
const plural = (n: number, word: string): string => `${n} ${word}${n === 1 ? '' : 's'}`;

/** Save text as a file in the browser's downloads. */
function download(filename: string, text: string): void {
  const url = URL.createObjectURL(new Blob([text], { type: 'text/plain' }));
  const a = h('a', { href: url, download: filename, hidden: true });
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

// ---------------------------------------------------------------------------
// The view

/** The setup mounted on each element, so mounting again replaces it. */
const mounted = new WeakMap<HTMLElement, HardwareHandle>();

/** Build the hardware setup inside `root`. Mounting twice on one element replaces the first. */
export function mount(root: HTMLElement, editor: EditorState, options: HardwareOptions = {}): HardwareHandle {
  mounted.get(root)?.destroy();
  const api: HardwareApi = { ...defaultApi, ...options.api };
  const checkDelay = options.checkDelayMs ?? 250;
  const stops: (() => void)[] = [];
  let destroyed = false;

  let catalog: HardwareCatalogJson | null = null;
  let setup: SetupState | null = null;
  let profileName = '';
  const live = new Map<string, LiveDevice>();
  /** Boards the user switched to the catalog while a device was connected. */
  const optedOut = new Set<string>();
  let problems: PinProblem[] = [];
  let problemIndex: ProfileIndex = { devices: [], channels: [] };
  let checkTimer: ReturnType<typeof setTimeout> | null = null;
  let checkSeq = 0;

  // ---- the frame: built once ----------------------------------------------
  const status = h('p', { class: 'hws-status', id: 'hws-status', role: 'status' });
  const liveBox = h('div', { class: 'hws-live', id: 'hws-live' });
  const robotSelect = h('select', { id: 'hws-robot', class: 'hws-input', 'aria-describedby': 'hws-robot-hint hws-robot-problems' });
  const robotProblems = h('ul', { id: 'hws-robot-problems', class: 'hws-problems' });
  const nameInput = h('input', {
    id: 'hws-profile-name',
    class: 'hws-input',
    type: 'text',
    autocomplete: 'off',
    spellcheck: 'false',
    'aria-describedby': 'hws-profile-name-hint',
  });
  const general = h('ul', { id: 'hws-general', class: 'hws-problems hws-general' });
  const boardsBox = h('div', { class: 'hws-boards', id: 'hws-boards' });
  const jointsBox = h('div', { class: 'hws-joints', id: 'hws-joints' });
  const result = h('p', { class: 'hws-result', id: 'hws-result', role: 'status' });
  const actions = h('div', { class: 'hws-action-buttons', id: 'hws-actions' });
  const body = h(
    'div',
    { class: 'hws' },
    h('div', { class: 'hws-head' }, h('h2', { class: 'section-title' }, 'Hardware setup'), status),
    h(
      'p',
      { class: 'hws-intro' },
      'For each joint, pick the board channel, motor driver, encoder and pins. Every change is checked, and problems show in plain words next to the field. Then save a hardware profile and download the board’s sketch.',
    ),
    liveBox,
    h(
      'div',
      { class: 'hws-top' },
      h(
        'div',
        { class: 'hws-field' },
        h('label', { for: 'hws-robot', class: 'hws-label' }, 'Robot'),
        robotSelect,
        h('p', { class: 'hws-hint', id: 'hws-robot-hint' }, 'The robot this hardware drives (a saved robot file).'),
        robotProblems,
      ),
      h(
        'div',
        { class: 'hws-field' },
        h('label', { for: 'hws-profile-name', class: 'hws-label' }, 'Profile name'),
        nameInput,
        h('p', { class: 'hws-hint', id: 'hws-profile-name-hint' }, 'Lower-case letters, digits, _ or -. Saved in your user folder.'),
      ),
    ),
    general,
    h(
      'section',
      { class: 'hws-section', 'aria-labelledby': 'hws-boards-title' },
      h('h3', { id: 'hws-boards-title', class: 'hws-h3' }, 'Boards'),
      boardsBox,
    ),
    h(
      'section',
      { class: 'hws-section', 'aria-labelledby': 'hws-joints-title' },
      h('h3', { id: 'hws-joints-title', class: 'hws-h3' }, 'Joints'),
      jointsBox,
    ),
    h('div', { class: 'hws-actions' }, actions, result),
  );

  function say(message: string, tone: 'info' | 'busy' | 'ok' | 'warn' | 'error' = 'info'): void {
    status.textContent = message;
    status.dataset['tone'] = tone;
  }

  function tell(message: string, tone: 'ok' | 'warn' | 'error' | 'info' = 'info'): void {
    result.textContent = message;
    result.dataset['tone'] = tone;
  }

  // ---- fields, and where problems go ---------------------------------------
  /** Problem slots by place key (`board:b1:can.pins.cs`, `joint:shoulder:driver`, `board:b1:` for the card). */
  let slots = new Map<string, { list: HTMLUListElement; control: HTMLElement | null }>();

  const placeKey = (place: ProblemPlace): string =>
    place.scope === 'board'
      ? `board:${place.key}:${place.field}`
      : place.scope === 'joint'
        ? `joint:${place.joint}:${place.field}`
        : place.scope;

  function field(id: string, place: string, label: string, control: HTMLElement, hint?: string | null, extraClass = ''): HTMLElement {
    const list = h('ul', { id: `${id}-problems`, class: 'hws-problems' });
    const hintEl = hint ? h('p', { class: 'hws-hint', id: `${id}-hint` }, hint) : null;
    control.setAttribute('aria-describedby', [hintEl ? `${id}-hint` : '', `${id}-problems`].filter(Boolean).join(' '));
    slots.set(place, { list, control });
    return h(
      'div',
      { class: `hws-field ${extraClass}`.trim() },
      h('label', { for: id, class: 'hws-label' }, label),
      control,
      hintEl,
      list,
    );
  }

  function cardSlot(place: string, id: string): HTMLUListElement {
    const list = h('ul', { id, class: 'hws-problems hws-card-problems' });
    slots.set(place, { list, control: null });
    return list;
  }

  function select(id: string, choices: [string, string][], value: string, onChange: (value: string) => void): HTMLSelectElement {
    const el: HTMLSelectElement = h(
      'select',
      { id, class: 'hws-input', onchange: () => onChange(el.value) },
      ...choices.map(([v, label]) => h('option', { value: v, selected: v === value }, label)),
    );
    return el;
  }

  function textInput(id: string, value: string, onInput: (value: string) => void, attrs: Attrs = {}): HTMLInputElement {
    const el: HTMLInputElement = h('input', {
      id,
      class: 'hws-input',
      type: 'text',
      autocomplete: 'off',
      spellcheck: 'false',
      value,
      oninput: () => onInput(el.value),
      ...attrs,
    });
    return el;
  }

  const numberInput = (id: string, value: string, onInput: (value: string) => void, attrs: Attrs = {}): HTMLInputElement =>
    textInput(id, value, onInput, { inputmode: 'decimal', class: 'hws-input num', ...attrs });

  /** A pin field: the board's pins (each with why to think twice), or a number when the catalog has none. */
  function pinField(id: string, place: string, role: PinRoleJson, boardId: string, value: Pin, onChange: (pin: Pin) => void): HTMLElement {
    const board = catalog ? boardOf(catalog, boardId) : undefined;
    if (role.fixed !== null) {
      const fixed = h('output', { id, class: 'hws-fixed num' }, pinLabel(board, role.fixed));
      return field(id, place, role.title, fixed, 'Always this pin with the simple Arduino API.');
    }
    const hint = role.required ? null : 'Optional.';
    if (!board || board.pins.length === 0) {
      const input = numberInput(id, value === null ? '' : String(value), (text) => {
        const n = Number(text);
        onChange(text.trim() === '' || !Number.isInteger(n) ? null : n);
      });
      return field(id, place, role.title, input, hint);
    }
    const choices: [string, string][] = [['', role.required ? 'Pick a pin' : 'Not used']];
    if (value !== null && !board.pins.some((p) => p.pin === value)) choices.push([String(value), `GPIO ${value} (not on this board)`]);
    for (const pin of board.pins) choices.push([String(pin.pin), pinLabel(board, pin.pin)]);
    const control = select(id, choices, value === null ? '' : String(value), (v) => onChange(v === '' ? null : Number(v)));
    return field(id, place, role.title, control, hint);
  }

  // ---- changes -------------------------------------------------------------
  /** Take a new setup: redraw when the choices themselves changed (`redraw`), then check it again. */
  function commit(next: SetupState, redraw: boolean): void {
    setup = next;
    if (redraw) render();
    scheduleCheck();
  }

  function scheduleCheck(): void {
    if (checkTimer !== null) clearTimeout(checkTimer);
    checkTimer = setTimeout(() => void runCheck(), checkDelay);
  }

  async function runCheck(): Promise<PinProblem[] | null> {
    checkTimer = null;
    if (!catalog || !setup) return null;
    const seq = ++checkSeq;
    const { profile, index } = buildProfile(catalog, setup);
    say('Checking…', 'busy');
    try {
      const found = await api.check(profile);
      if (seq !== checkSeq || destroyed) return null;
      problems = found;
      problemIndex = index;
      showProblems();
      return found;
    } catch (err) {
      if (seq === checkSeq) say(`Couldn’t check the setup: ${(err as Error).message}`, 'error');
      return null;
    }
  }

  function showProblems(): void {
    for (const { list, control } of slots.values()) {
      list.replaceChildren();
      control?.removeAttribute('aria-invalid');
    }
    general.replaceChildren();
    robotProblems.replaceChildren();
    if (!setup) return;
    const placed: { place: ProblemPlace; problem: PinProblem }[] = [
      ...localProblems(setup),
      ...problems.map((problem) => ({ place: routeProblem(problem, problemIndex), problem })),
    ];
    for (const { place, problem } of placed) {
      let list: HTMLUListElement = general;
      let control: HTMLElement | null = null;
      if (place.scope === 'robot') list = robotProblems;
      else if (place.scope !== 'general') {
        const slot = slots.get(placeKey(place)) ?? slots.get(placeKey({ ...place, field: '' }));
        if (slot) {
          list = slot.list;
          control = slot.control;
        }
      }
      list.append(
        h(
          'li',
          { class: 'hws-problem', 'data-level': problem.level },
          icon(LEVEL_ICON[problem.level]),
          h('span', { class: 'hws-sr' }, `${LEVEL_WORD[problem.level]}: `),
          h('span', {}, problem.message),
        ),
      );
      if (problem.level === 'error' && control) control.setAttribute('aria-invalid', 'true');
    }
    const count = tally(placed.map((p) => p.problem));
    if (count.errors > 0) {
      say(`${plural(count.errors, 'problem')} to fix${count.warnings ? `, ${plural(count.warnings, 'warning')}` : ''}`, 'error');
    } else if (count.warnings > 0) {
      say(`Ready, with ${plural(count.warnings, 'warning')} to read`, 'warn');
    } else {
      say('No problems: ready to save', 'ok');
    }
  }

  // ---- drawing ---------------------------------------------------------------
  function renderLive(): void {
    const devices = [...live.values()].filter((d) => d.capabilities);
    liveBox.dataset['on'] = String(devices.length > 0);
    if (devices.length === 0) {
      liveBox.replaceChildren(
        h(
          'p',
          { class: 'hws-live-line' },
          icon(Plug),
          h(
            'span',
            {},
            'No board connected: the lists show everything in the catalog. Connect a board in the simulator to see only what it can do.',
          ),
        ),
      );
      return;
    }
    liveBox.replaceChildren(
      ...devices.map((d) => {
        const n = d.capabilities!.channels.length;
        const about = d.board ? ` (${d.board}${d.fw ? `, firmware ${d.fw}` : ''})` : '';
        return h(
          'p',
          { class: 'hws-live-line', 'data-device': d.id },
          icon(CircleCheck),
          h(
            'span',
            {},
            `Connected: ${d.id}${about}, ${plural(n, 'channel')}. A board set to it offers only the drivers and encoders it reports.`,
          ),
        );
      }),
    );
  }

  function renderBoard(board: BoardSetup, index: number): HTMLElement {
    const cat = catalog!;
    const s = setup!;
    const id = (part: string): string => `hws-${board.key}-${part}`;
    const at = (f: string): string => `board:${board.key}:${f}`;
    const entry = boardOf(cat, board.boardId);
    const backend = canBackendOf(cat, board.can.backend);
    const devices = [...live.values()].filter((d) => d.capabilities);
    const cur = (): BoardSetup => setup!.boards.find((b) => b.key === board.key) ?? board;
    const change = (patch: Partial<BoardSetup>, redraw = false): void => commit(updateBoard(setup!, board.key, patch), redraw);

    const titleName = h('span', { class: 'num' }, board.name || '?');
    const title = h('h4', { class: 'hws-card-title', id: id('title') }, icon(Cpu), `Board ${index + 1}: `, titleName);
    const nameEl = textInput(id('name'), board.name, (v) => {
      titleName.textContent = v || '?';
      change({ name: v });
    });

    const fields: HTMLElement[] = [
      field(id('name'), at('name'), 'Name', nameEl, 'The device’s name in the profile.'),
      field(
        id('board'),
        at('board'),
        'Board',
        select(
          id('board'),
          cat.boards.map((b) => [b.id, b.title]),
          board.boardId,
          (v) => commit(setBoardId(cat, setup!, board.key, v), true),
        ),
        entry ? entry.notes : null,
        'hws-wide',
      ),
    ];
    if (devices.length > 0 || board.live !== null) {
      const choices: [string, string][] = [['', 'The catalog (everything)']];
      for (const d of devices) choices.push([d.id, `The connected board ${d.id}`]);
      const control = select(id('live'), choices, board.live ?? '', (v) => {
        if (v === '') optedOut.add(board.key);
        else optedOut.delete(board.key);
        commit(linkDevice(cat, setup!, board.key, v === '' ? null : v, live), true);
      });
      fields.push(field(id('live'), at('live'), 'Options from', control, 'What the driver and encoder lists offer.'));
    }
    const links = cat.links.filter((l) => entry?.links.includes(l.id) ?? true);
    fields.push(
      field(
        id('link'),
        at('link'),
        'Link',
        select(
          id('link'),
          links.map((l) => [l.id, l.title]),
          board.link,
          (v) => change({ link: v }, true),
        ),
        cat.links.find((l) => l.id === board.link)?.notes ?? null,
      ),
    );
    if (board.transport.type === 'serial') {
      const t = (): TransportSerial => {
        const now = cur().transport;
        return now.type === 'serial' ? now : { type: 'serial', port: 'auto', vidPid: '', baud: '' };
      };
      fields.push(
        field(
          id('port'),
          at('transport'),
          'Serial port',
          textInput(id('port'), board.transport.port, (v) => change({ transport: { ...t(), port: v } })),
          '“auto” finds it by its USB ID.',
        ),
        field(
          id('vidpid'),
          at('transport.match_vid_pid'),
          'USB ID (VID:PID)',
          textInput(id('vidpid'), board.transport.vidPid, (v) => change({ transport: { ...t(), vidPid: v } }), { placeholder: '1A86:7523' }),
          'Optional; needed for “auto”.',
        ),
        field(
          id('baud'),
          at('transport.baud'),
          'Baud',
          numberInput(id('baud'), board.transport.baud, (v) => change({ transport: { ...t(), baud: v } })),
        ),
      );
    } else {
      fields.push(h('p', { class: 'hws-hint hws-wide' }, 'Transport: the simulated device (FakeDevice).'));
    }

    // The CAN bus
    const canChoices: [string, string][] = [['', 'None']];
    for (const c of cat.can_backends) if (entry?.can_backends.includes(c.id)) canChoices.push([c.id, c.title]);
    const canHint = backend
      ? backend.notes
      : boardNeedsCan(cat, s, board.key)
        ? 'A joint on this board drives its motor over CAN.'
        : 'Only drivers on a CAN bus need one.';
    const canFields: HTMLElement[] = [
      field(
        id('can'),
        at('can.backend'),
        'CAN back end',
        select(id('can'), canChoices, board.can.backend ?? '', (v) => commit(setCanBackend(cat, setup!, board.key, v === '' ? null : v), true)),
        canHint,
        'hws-wide',
      ),
    ];
    if (backend) {
      canFields.push(
        field(
          id('bitrate'),
          at('can.bitrate'),
          'Bit rate',
          select(
            id('bitrate'),
            cat.bitrates.map((b) => [String(b), bitrate(b)]),
            String(board.can.bitrate),
            (v) => change({ can: { ...cur().can, bitrate: Number(v) } }),
          ),
        ),
      );
      if (backend.crystals_hz.length > 0) {
        canFields.push(
          field(
            id('crystal'),
            at('can.crystal_hz'),
            'Crystal',
            select(
              id('crystal'),
              backend.crystals_hz.map((c) => [String(c), hz(c)]),
              String(board.can.crystal ?? ''),
              (v) => change({ can: { ...cur().can, crystal: Number(v) } }),
            ),
            'Printed on the module’s metal can.',
          ),
        );
      }
      const transceivers = cat.transceivers.filter((t) => t.backend === backend.id);
      if (transceivers.length > 0) {
        canFields.push(
          field(
            id('transceiver'),
            at('can.transceiver'),
            'Transceiver',
            select(
              id('transceiver'),
              [['', 'Not given'], ...transceivers.map((t): [string, string] => [t.id, t.title])],
              board.can.transceiver,
              (v) => change({ can: { ...cur().can, transceiver: v } }, true),
            ),
            transceivers.find((t) => t.id === board.can.transceiver)?.warning ?? 'Optional: the chip, for its warnings.',
          ),
        );
      }
      for (const role of backend.pin_roles) {
        canFields.push(
          pinField(id(`can-pin-${role.role}`), at(`can.pins.${role.role}`), role, board.boardId, board.can.pins[role.role] ?? null, (pin) =>
            change({ can: { ...cur().can, pins: { ...cur().can.pins, [role.role]: pin } } }),
          ),
        );
      }
      if (backend.warning) canFields.push(h('p', { class: 'hws-callout hws-wide' }, icon(TriangleAlert), h('span', {}, backend.warning)));
    }

    const remove =
      s.boards.length > 1
        ? h(
            'button',
            {
              type: 'button',
              class: 'hws-button hws-button-quiet',
              id: id('remove'),
              onclick: () => {
                optedOut.delete(board.key);
                commit(removeBoard(setup!, board.key), true);
              },
            },
            icon(Trash2),
            `Remove board ${index + 1}`,
          )
        : null;

    return h(
      'fieldset',
      { class: 'hws-card hws-board', id: id('card') },
      h('legend', { class: 'hws-sr' }, `Board ${index + 1}`),
      h('div', { class: 'hws-card-head' }, title, remove),
      cardSlot(at(''), id('problems')),
      h('div', { class: 'hws-grid' }, ...fields),
      h('h5', { class: 'hws-h5' }, 'CAN bus'),
      h('div', { class: 'hws-grid' }, ...canFields),
    );
  }

  function renderJoint(joint: JointSetup): HTMLElement {
    const cat = catalog!;
    const s = setup!;
    const id = (part: string): string => `hws-j-${joint.joint}-${part}`;
    const at = (f: string): string => `joint:${joint.joint}:${f}`;
    const board = s.boards.find((b) => b.key === joint.board);
    const cur = (): JointSetup => setup!.joints.find((j) => j.joint === joint.joint) ?? joint;
    const change = (patch: Partial<JointSetup>, redraw = false): void => commit(updateJoint(setup!, joint.joint, patch), redraw);

    const boardChoices: [string, string][] = [['', 'Not wired (simulation only)']];
    for (const b of s.boards) boardChoices.push([b.key, b.name || '?']);
    const fields: HTMLElement[] = [
      field(
        id('board'),
        at('board'),
        'Board',
        select(id('board'), boardChoices, joint.board ?? '', (v) => commit(setJointBoard(cat, setup!, joint.joint, v === '' ? null : v, live), true)),
      ),
    ];

    if (board) {
      const caps = channelCaps(board, joint.channel, live);
      const taken = new Map(s.joints.filter((j) => j.board === board.key && j.joint !== joint.joint).map((j) => [j.channel, j.joint]));
      fields.push(
        field(
          id('channel'),
          at('channel'),
          'Channel',
          select(
            id('channel'),
            channelChoices(board, live).map((c) => [String(c), taken.has(c) ? `Channel ${c} (used by ${taken.get(c)})` : `Channel ${c}`]),
            String(joint.channel),
            (v) => commit(setJointChannel(cat, setup!, joint.joint, Number(v), live), true),
          ),
        ),
      );
      const drivers = driverChoices(cat, caps);
      if (drivers.length === 0) {
        const motor = caps?.motor.join(', ') || 'none';
        const encoder = caps?.encoder.join(', ') || 'none';
        fields.push(
          h(
            'p',
            { class: 'hws-callout hws-wide', id: id('no-driver') },
            icon(TriangleAlert),
            h(
              'span',
              {},
              `Channel ${joint.channel} reports motor ${motor} and encoder ${encoder}: no driver in the catalog works with that. Pick another channel.`,
            ),
          ),
        );
      } else {
        const driver = driverOf(cat, joint.driver);
        fields.push(
          field(
            id('driver'),
            at('driver'),
            'Motor driver',
            select(
              id('driver'),
              drivers.map((d) => [d.id, d.title]),
              joint.driver,
              (v) => commit(setJointDriver(cat, setup!, joint.joint, v, live), true),
            ),
            driver?.notes ?? null,
            'hws-wide',
          ),
          field(
            id('encoder'),
            at('encoder'),
            'Encoder',
            select(
              id('encoder'),
              encoderChoices(cat, joint.driver, caps).map((e) => [e.id, e.title]),
              joint.encoder,
              (v) => change({ encoder: v, encoderSettings: {} }, true),
            ),
            null,
            'hws-wide',
          ),
        );
        for (const setting of driver?.settings ?? []) {
          const sid = id(`motor-${setting.name}`);
          const input = numberInput(sid, joint.motor[setting.name] ?? '', (v) => change({ motor: { ...cur().motor, [setting.name]: v } }), {
            inputmode: 'numeric',
          });
          fields.push(field(sid, at(`motor.${setting.name}`), setting.title, input, `${setting.min} to ${setting.max}${setting.required ? '' : ', optional'}`));
        }
        for (const setting of encoderOf(cat, joint.encoder)?.settings ?? []) {
          const sid = id(`enc-${setting.name}`);
          const input = numberInput(
            sid,
            joint.encoderSettings[setting.name] ?? '',
            (v) => change({ encoderSettings: { ...cur().encoderSettings, [setting.name]: v } }),
            { inputmode: 'numeric' },
          );
          fields.push(field(sid, at(`encoder.${setting.name}`), setting.title, input, `${setting.min} to ${setting.max}${setting.required ? '' : ', optional'}`));
        }
        for (const role of jointPinRoles(cat, joint)) {
          fields.push(
            pinField(id(`pin-${role.role}`), at(`pins.${role.role}`), role, board.boardId, joint.pins[role.role] ?? null, (pin) =>
              change({ pins: { ...cur().pins, [role.role]: pin } }),
            ),
          );
        }
      }
      const unit = joint.type === 'prismatic' ? 'Motor turns per metre' : 'Motor turns per joint turn';
      fields.push(
        field(id('gear'), at('gear_ratio'), 'Gear ratio', numberInput(id('gear'), joint.gear, (v) => change({ gear: v })), `${unit}: 100 for 100:1.`),
        field(
          id('direction'),
          at('direction'),
          'Direction',
          select(
            id('direction'),
            [
              ['1', 'Normal (+1)'],
              ['-1', 'Reversed (−1)'],
            ],
            String(joint.direction),
            (v) => change({ direction: v === '-1' ? -1 : 1 }),
          ),
          'Reversed when the motor turns the other way.',
        ),
      );
    }

    const selected = editor.selection.get()?.name === joint.joint;
    return h(
      'fieldset',
      {
        class: `hws-card hws-joint${selected ? ' is-selected' : ''}${board ? '' : ' is-unwired'}`,
        id: id('card'),
        'data-joint': joint.joint,
        onfocusin: () => {
          if (editor.selection.get()?.name !== joint.joint) editor.selection.set({ name: joint.joint, source: 'hardware' });
        },
      },
      h('legend', { class: 'hws-sr' }, `Joint ${joint.joint}`),
      h(
        'div',
        { class: 'hws-card-head' },
        h(
          'h4',
          { class: 'hws-card-title', id: id('title') },
          h('span', { class: 'num' }, joint.joint),
          h('span', { class: 'hws-badge' }, joint.type),
          board ? null : h('span', { class: 'hws-badge hws-badge-quiet' }, 'not wired'),
        ),
      ),
      cardSlot(at(''), id('problems')),
      h('div', { class: 'hws-grid' }, ...fields),
    );
  }

  function renderActions(): void {
    const s = setup!;
    const cat = catalog!;
    const buttons: HTMLElement[] = [
      h(
        'button',
        { type: 'button', class: 'hws-button hws-button-primary', id: 'hws-save', onclick: () => void onSave() },
        icon(Save),
        'Save profile',
      ),
    ];
    const wired = s.boards.filter((b) => s.joints.some((j) => j.board === b.key));
    for (const board of wired) {
      const entry = boardOf(cat, board.boardId);
      const can = entry?.sketch === true;
      const why = `${entry?.title ?? 'This board'} runs its own firmware build, so there is no sketch to download.`;
      buttons.push(
        h(
          'button',
          {
            type: 'button',
            class: 'hws-button',
            id: `hws-sketch-${board.key}`,
            'aria-disabled': can ? null : 'true',
            'aria-describedby': can ? null : `hws-sketch-${board.key}-why`,
            onclick: () => (can ? void onSketch(board) : tell(why, 'warn')),
          },
          icon(Download),
          wired.length > 1 ? `Download sketch for ${board.name}` : 'Download sketch',
        ),
      );
      if (!can) buttons.push(h('p', { class: 'hws-hint', id: `hws-sketch-${board.key}-why` }, why));
    }
    actions.replaceChildren(...buttons);
  }

  function render(): void {
    if (!catalog || !setup) return;
    const active = document.activeElement;
    const focused = active instanceof HTMLElement && body.contains(active) ? active.id : '';
    slots = new Map();
    renderLive();
    boardsBox.replaceChildren(
      ...setup.boards.map((b, i) => renderBoard(b, i)),
      h(
        'button',
        { type: 'button', class: 'hws-button hws-button-quiet', id: 'hws-add-board', onclick: () => commit(addBoard(catalog!, setup!), true) },
        icon(Plus),
        'Add another board',
      ),
    );
    jointsBox.replaceChildren(...setup.joints.map((j) => renderJoint(j)));
    renderActions();
    showProblems();
    if (focused) document.getElementById(focused)?.focus();
  }

  // ---- actions ---------------------------------------------------------------
  /** Check now; the number of errors, or null when the check failed. */
  async function freshErrors(): Promise<number | null> {
    if (checkTimer !== null) clearTimeout(checkTimer);
    const found = await runCheck();
    if (found === null) return null;
    return tally([...found, ...localProblems(setup!).map((p) => p.problem)]).errors;
  }

  async function onSave(): Promise<void> {
    if (!catalog || !setup) return;
    const name = profileName.trim();
    if (!NAME_RULE.test(name)) {
      tell(`“${name}” can’t be a profile name: use 1 to 64 lower-case letters, digits, _ or -.`, 'error');
      nameInput.setAttribute('aria-invalid', 'true');
      nameInput.focus();
      return;
    }
    nameInput.removeAttribute('aria-invalid');
    tell('Saving…');
    const errors = await freshErrors();
    if (errors === null) return tell('The profile isn’t saved: the setup couldn’t be checked.', 'error');
    if (errors > 0) return tell(`The profile isn’t saved: fix the ${plural(errors, 'problem')} marked above first.`, 'error');
    try {
      const saved = await api.save(name, buildProfile(catalog, setup).profile);
      tell(`Saved the profile “${saved.name}” to ${saved.file}.`, 'ok');
    } catch (err) {
      tell(`The profile isn’t saved: ${(err as Error).message}`, 'error');
    }
  }

  async function onSketch(board: BoardSetup): Promise<void> {
    if (!catalog || !setup) return;
    tell('Writing the sketch…');
    const errors = await freshErrors();
    if (errors === null) return tell('No sketch: the setup couldn’t be checked.', 'error');
    if (errors > 0) return tell(`No sketch yet: fix the ${plural(errors, 'problem')} marked above first.`, 'error');
    const { profile, index } = buildProfile(catalog, setup);
    try {
      const sketch = await api.sketch(profile, index.devices.length > 1 ? board.name.trim() : undefined);
      download(sketch.filename, sketch.text);
      tell(`Downloaded ${sketch.filename}. Put it in a folder of the same name, fill in what it marks FILL IN, then upload it.`, 'ok');
    } catch (err) {
      tell(`No sketch: ${(err as Error).message}`, 'error');
    }
  }

  // ---- robots, devices, start-up ----------------------------------------------
  async function loadRobot(name: string): Promise<void> {
    if (!catalog) return;
    say('Loading the robot…', 'busy');
    try {
      const joints = await api.joints(name);
      if (destroyed) return;
      const keepName = profileName !== '' && profileName !== setup?.robot;
      setup = followDevices(catalog, initialState(catalog, name, joints, live), live, optedOut);
      if (!keepName) {
        profileName = name;
        nameInput.value = name;
      }
      problems = [];
      problemIndex = { devices: [], channels: [] };
      render();
      scheduleCheck();
    } catch (err) {
      say(`Couldn’t load the robot ${name}: ${(err as Error).message}`, 'error');
    }
  }

  function onDevice(msg: HwDevice): void {
    if (msg.status === 'connected') {
      live.set(msg.device, {
        id: msg.device,
        board: msg.info?.board ?? null,
        fw: msg.info?.fw ?? null,
        transport: msg.transport,
        capabilities: msg.capabilities ?? null,
      });
    } else {
      live.delete(msg.device);
    }
    if (!catalog) return;
    if (setup) {
      setup = followDevices(catalog, setup, live, optedOut);
      render();
      scheduleCheck();
    } else {
      renderLive();
    }
  }

  robotSelect.addEventListener('change', () => void loadRobot(robotSelect.value));
  nameInput.addEventListener('input', () => {
    profileName = nameInput.value;
    nameInput.removeAttribute('aria-invalid');
  });

  stops.push(
    editor.selection.subscribe((sel) => {
      for (const card of jointsBox.querySelectorAll<HTMLElement>('[data-joint]')) {
        card.classList.toggle('is-selected', card.dataset['joint'] === sel?.name);
      }
    }),
  );

  const own = options.live === undefined;
  const liveSource: LiveSource | null = own ? new WsClient({ client: 'editor-hardware' }) : (options.live ?? null);
  if (liveSource) {
    stops.push(liveSource.on('hw.device', onDevice));
    if (own) {
      liveSource.connect?.();
      stops.push(() => liveSource.close?.());
    }
  }

  async function start(): Promise<void> {
    root.replaceChildren(body);
    renderLive();
    say('Loading the catalog…', 'busy');
    let robots: RobotSummary[];
    try {
      [catalog, robots] = await Promise.all([api.catalog(), api.robots()]);
    } catch (err) {
      say(`Couldn’t load the hardware catalog: ${(err as Error).message}`, 'error');
      return;
    }
    if (destroyed) return;
    const usable = robots.filter((r) => r.problems.length === 0);
    robotSelect.replaceChildren(
      ...robots.map((r) =>
        h(
          'option',
          { value: r.name, disabled: r.problems.length > 0 },
          r.problems.length ? `${r.title} (${r.name}): doesn’t load` : `${r.title} (${r.name})`,
        ),
      ),
    );
    const draftName = editor.draft.get()?.['name'];
    const asked = new URLSearchParams(location.search).get('robot');
    const first = usable.find((r) => r.name === draftName) ?? usable.find((r) => r.name === asked) ?? usable[0];
    if (!first) {
      say('There is no robot to set up yet: save one in the Robot tab first.', 'warn');
      return;
    }
    robotSelect.value = first.name;
    await loadRobot(first.name);
  }

  void start();

  const handle: HardwareHandle = {
    destroy() {
      destroyed = true;
      if (checkTimer !== null) clearTimeout(checkTimer);
      for (const stop of stops) stop();
      root.replaceChildren();
      mounted.delete(root);
    },
  };
  mounted.set(root, handle);
  return handle;
}
