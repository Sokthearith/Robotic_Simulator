/**
 * The Hardware place, and the parts of the Lab place about the motors
 * (Phase 8 S3, ADR-0031, docs/UI_DESIGN.md §2, §5–§6).
 *
 * - **Devices:** one card per connected device, as it describes itself
 *   (CAPABILITIES, never a board name): name, where it is connected,
 *   firmware, channels and how many are mapped, link health, telemetry rate,
 *   who controls it, faults, and *Disconnect* (the backend sends STOP first,
 *   SAFETY.md rule 5).
 * - **Motors:** the steps before *Enable motors* (`ui/readiness.ts`) and the
 *   hardware note (`#hw-motion-note`: why Enable can't be pressed, *Set
 *   zeros*, the speed limit). There is one note; it moves into the panel of
 *   the place shown (Simulate, Hardware, Lab), so its ids stay unique and the
 *   reason is visible wherever Enable motors is. The Lab shows the next step only.
 * - **Hardware setup** (`#/hardware/setup`): the editor's hardware setup
 *   (`editor/hardware/`, one mount, `#editor-hardware`) covers the view. The
 *   same element is the Build place's Hardware tab (`#/build/hardware`); it
 *   moves to whichever place shows it, so its draft and its ids stay one.
 */
import { drawIcons } from '../ui/icons';
import type { App } from '../app/controller';
import type { DeviceEntry, HardwareShell, ShellState } from '../app/hardware';
import type { LinkHealth } from '../api/messages';
import { deviceName, deviceWhere, type ConnectWizard } from '../ui/connectWizard';
import { ReadinessView, readiness } from '../ui/readiness';
import type { Route, Router } from './router';
import './places/hardware.css';
import './places/lab.css';

export interface HardwarePlaceDeps {
  app: App;
  hardware: HardwareShell;
  wizard: ConnectWizard;
  router: Router;
  /** Mounts the robot editor (once) and resolves when `#editor-hardware` exists. */
  loadEditor(): Promise<unknown>;
}

const LINK: Record<LinkHealth, { word: string; tone: 'live' | 'warn' | 'danger' }> = {
  ok: { word: 'Good', tone: 'live' },
  degraded: { word: 'Slow', tone: 'warn' },
  lost: { word: 'Lost', tone: 'danger' },
};
const CONTROL = { you: 'This tab', other: 'Another tab (this one watches)', none: 'Nobody yet' };

function el<K extends keyof HTMLElementTagNameMap>(
  tag: K,
  props: { class?: string; id?: string; text?: string } = {},
  ...children: (Node | string)[]
): HTMLElementTagNameMap[K] {
  const e = document.createElement(tag);
  if (props.class) e.className = props.class;
  if (props.id) e.id = props.id;
  if (props.text !== undefined) e.textContent = props.text;
  e.append(...children);
  return e;
}

const safeId = (id: string): string => id.replace(/[^a-zA-Z0-9_-]/g, '_');

export function mountHardwarePlace(deps: HardwarePlaceDeps): void {
  const { hardware, wizard } = deps;
  drawIcons();
  document.getElementById('hw-connect')!.addEventListener('click', () => wizard.open());

  const actions = {
    connect: () => wizard.open(),
    hardware: () => document.getElementById('btn-hw')?.click(),
    map: () => {
      wizard.open();
      wizard.goTo('map');
    },
  };
  const full = new ReadinessView('hw-ready', actions);
  const compact = new ReadinessView('lab-ready', actions, true);
  document.getElementById('hw-ready-host')?.replaceChildren(full.el);
  document.getElementById('lab-ready-host')?.replaceChildren(compact.el);
  const names = (id: string): string => {
    const d = hardware.state.devices.find((e) => e.device.device === id);
    return d ? deviceName(d.device) : id;
  };
  const devices = new DeviceList(hardware, wizard);
  hardware.subscribe((s) => {
    const r = readiness(s, names);
    full.render(r);
    compact.render(r);
    devices.render(s);
  });

  const note = new NoteMover();
  const setup = new SetupPlace(deps);
  deps.router.subscribe((route) => {
    note.follow(route);
    setup.follow(route);
  });
}

/** The connected devices, one card each; refreshed in place (link, rate) so focus stays put. */
class DeviceList {
  private readonly list = document.getElementById('hw-devices')!;
  private readonly connect = document.getElementById('hw-connect') as HTMLButtonElement;
  private readonly connectLabel = document.getElementById('hw-connect-label');
  private key = '';
  private readonly errors = new Map<string, string>();

  constructor(
    private readonly hardware: HardwareShell,
    private readonly wizard: ConnectWizard,
  ) {
    // The rate is counted over a moving window: refresh it like the status bar does.
    setInterval(() => this.refreshRates(), 1000);
  }

  render(s: Readonly<ShellState>): void {
    const any = s.devices.length > 0;
    this.connect.classList.toggle('btn-primary', !any);
    if (this.connectLabel) this.connectLabel.textContent = any ? 'Open the connect wizard' : 'Connect a device';
    const key = JSON.stringify([
      s.devices.map((d) => [d.device, d.link, d.rttMs !== null ? Math.round(d.rttMs) : null, d.faults.length]),
      s.mapping,
      s.mode,
      [...this.errors],
    ]);
    if (key === this.key) return;
    this.key = key;
    const focused = document.activeElement?.id ?? '';
    if (!any) {
      this.list.replaceChildren(
        el(
          'div',
          { class: 'hw-empty' },
          el('p', { class: 'hw-empty-title', text: 'No device connected' }),
          el('p', {
            class: 'hw-empty-text',
            text:
              s.mode === 'hardware'
                ? 'The connect wizard finds boards on USB or on the network, and maps each joint to a channel.'
                : 'Connect a board with the wizard: it finds boards on USB or on the network. The simulator keeps running meanwhile.',
          }),
        ),
      );
    } else {
      this.list.replaceChildren(...s.devices.map((d) => this.card(d, s)));
      this.refreshRates();
    }
    if (focused) document.getElementById(focused)?.focus();
  }

  private card(entry: DeviceEntry, s: Readonly<ShellState>): HTMLElement {
    const d = entry.device;
    const id = safeId(d.device);
    const mapped = s.mapping.filter((m) => m.device === d.device).length;
    const channels = d.info?.channels ?? d.capabilities?.channels.length ?? null;
    const faults = entry.faults.length;
    const link = entry.link ? LINK[entry.link] : null;
    const status = faults
      ? { word: `${faults} fault${faults === 1 ? '' : 's'}`, tone: 'danger' }
      : link && link.tone !== 'live'
        ? { word: `Link ${link.word.toLowerCase()}`, tone: link.tone }
        : { word: 'Connected', tone: 'live' };

    const title = el('h4', { class: 'hw-card-title', id: `hw-dev-${id}-name` }, deviceName(d));
    const badge = el(
      'span',
      { class: `hw-badge hw-tone-${status.tone}` },
      el('span', { class: 'status-dot', 'text': '' }),
      status.word,
    );
    badge.firstElementChild!.setAttribute('aria-hidden', 'true');
    const facts = el('dl', { class: 'hw-facts' });
    const fact = (term: string, value: Node | string, cls = ''): void => {
      facts.append(el('dt', { text: term }), el('dd', { class: cls }, value));
    };
    fact('Connected by', deviceWhere(d));
    if (d.info) fact('Firmware', d.info.fw, 'num');
    fact('Channels', channels === null ? `${mapped} mapped` : `${channels}, ${mapped} mapped`);
    const rtt = entry.rttMs !== null && entry.link !== 'lost' ? ` · ${entry.rttMs.toFixed(0)} ms` : '';
    fact(
      'Link',
      el(
        'span',
        {},
        el('span', { class: `hw-tone-${link?.tone ?? 'muted'}` }, link ? `${link.word}${rtt}` : 'Checking…'),
        ' · telemetry ',
        el('span', { id: `hw-dev-${id}-rate`, class: 'num' }, '…'),
      ),
    );
    fact('Control', CONTROL[d.control]);
    if (faults) fact('Faults', el('span', { class: 'hw-tone-danger' }, `${faults} latched: see the red banner`));

    const disconnect = el('button', { class: 'btn', id: `hw-dev-${id}-disconnect` });
    disconnect.type = 'button';
    disconnect.append('Disconnect');
    disconnect.setAttribute('aria-describedby', `hw-dev-${id}-name hw-dev-${id}-disconnect-note`);
    disconnect.addEventListener('click', () => void this.disconnect(d.device, disconnect));
    const note = el('p', {
      class: 'hw-card-note',
      id: `hw-dev-${id}-disconnect-note`,
      text: this.errors.get(d.device) ?? 'Its motors stop first.',
    });
    if (this.errors.has(d.device)) note.classList.add('hw-tone-danger');
    const card = el(
      'article',
      { class: 'hw-card', id: `hw-dev-${id}` },
      el('div', { class: 'hw-card-head' }, title, badge),
      facts,
      el('div', { class: 'hw-card-actions' }, disconnect, note),
    );
    card.setAttribute('aria-labelledby', `hw-dev-${id}-name`);
    return card;
  }

  private async disconnect(device: string, button: HTMLButtonElement): Promise<void> {
    if (button.getAttribute('aria-busy') === 'true') return;
    button.setAttribute('aria-busy', 'true');
    button.textContent = 'Disconnecting…';
    const error = await this.wizard.disconnectDevice(device);
    if (error) this.errors.set(device, `Couldn’t disconnect: ${error}`);
    else this.errors.delete(device);
    this.key = '';
    this.render(this.hardware.state);
  }

  private refreshRates(): void {
    for (const d of this.hardware.state.devices) {
      const out = document.getElementById(`hw-dev-${safeId(d.device.device)}-rate`);
      if (!out) continue;
      const hz = this.hardware.telemetryHz(d.device.device);
      const text = hz > 0 ? `${hz} Hz` : 'off';
      if (out.textContent !== text) out.textContent = text;
    }
  }
}

/**
 * The hardware note (`#hw-motion-note`, its place in Simulate is S2's) goes
 * to the panel of the place shown: `[data-motion-slot="hardware|lab"]`, or
 * back home in Simulate.
 */
class NoteMover {
  private readonly note = document.getElementById('hw-motion-note');
  private readonly home = document.createComment(' #hw-motion-note lives here in Simulate ');

  constructor() {
    this.note?.before(this.home);
  }

  follow(route: Route): void {
    if (!this.note) return;
    const slot = document.querySelector<HTMLElement>(`[data-motion-slot="${route.place}"]`);
    if (slot) {
      if (this.note.parentElement !== slot) slot.append(this.note);
    } else if (route.place === 'simulate' && this.home.nextSibling !== this.note) {
      this.home.after(this.note);
    }
  }
}

/** `#/hardware/setup`: the hardware setup covers the view (one mount, shared with Build's Hardware tab). */
class SetupPlace {
  private readonly place = document.getElementById('place-hw-setup')!;
  private readonly body = document.getElementById('hw-setup-body')!;
  private readonly link = document.getElementById('hw-setup-link');

  constructor(private readonly deps: HardwarePlaceDeps) {}

  follow(route: Route): void {
    const shown = route.place === 'hardware' && route.sub === 'setup';
    this.place.hidden = !shown;
    if (shown) this.link?.setAttribute('aria-current', 'page');
    else this.link?.removeAttribute('aria-current');
    document.documentElement.dataset['sub'] = shown ? 'setup' : '';
    if (shown) {
      this.deps.app.paused = true; // the view is covered, like in Build
      void this.deps.loadEditor().then(() => {
        const r = this.deps.router.route;
        if (r.place !== 'hardware' || r.sub !== 'setup') return;
        const setup = document.getElementById('editor-hardware');
        if (setup && setup.parentElement !== this.body) this.body.replaceChildren(setup);
      });
    } else if (route.place === 'build') {
      const setup = document.getElementById('editor-hardware');
      const tab = document.getElementById('panel-hardware');
      if (setup && tab && setup.parentElement !== tab) {
        tab.append(setup);
        this.body.replaceChildren(el('p', { class: 'text-muted', text: 'Loading the hardware setup…' }));
      }
    }
  }
}
