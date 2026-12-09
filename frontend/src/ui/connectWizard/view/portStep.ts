/** Step ①: choose a port (USB, the simulated device, a typed path, or a board on the network) or a connected device. */
import { Cable, CircleHelp, Cpu, FlaskConical, RefreshCw, TriangleAlert, Usb, Wifi } from 'lucide';
import type { PortEntry } from '../../../api/messages';
import { DEFAULT_TCP_PORT, NETWORK_NOTICE, formatAddress, parseNetAddress } from '../address';
import { deviceName, deviceWhere } from '../device';
import { BAUD_RATES, MAX_FAKE_CHANNELS, type WizardState } from '../types';
import type { ConnectWizard } from '../wizard';
import { Disclosures, controlBadge, h, icon } from './dom';

const BOARD_HELP = [
  'Use a USB cable that carries data. Some cables only charge.',
  'Close other programs that use the port, like a serial monitor or the Arduino IDE.',
  'Windows and macOS may need a driver for the USB chip (CP210x or CH340).',
  "On Linux, add yourself to the 'dialout' group, then log out and back in.",
  'Try another USB port, then press Refresh.',
];

export class PortStep {
  constructor(
    private readonly wizard: ConnectWizard,
    private readonly ui: Disclosures,
  ) {}

  /** What the step draws from besides the wizard's state: the fields as typed (see the view's `structure`). */
  structure(): { typedPath: string; net: [string, string] } {
    return { typedPath: this.typedPath, net: [this.netHostText, this.netPortText] };
  }

  private typedPath = '';
  /** The network fields as typed; the wizard checks them on "Use this address" or Enter. */
  private netHostText = '';
  private netPortText = '';

  /** Connect must never go to an address other than the one in the fields: an edit drops the old choice. */
  private dropStaleNetChoice(): void {
    const c = this.wizard.state.choice;
    if (c?.kind !== 'tcp') return;
    const { address } = parseNetAddress(this.netHostText, this.netPortText);
    if (!address || address.host !== c.host || address.port !== c.port) this.wizard.choose(null);
  }

  /** What last opened "Network (Wi-Fi)" by itself; a user who closes it keeps it closed until that changes. */
  private netOpenedFor = '';

  /**
   * A board on Wi-Fi (ADR-0010): its address and port, the recent addresses, and
   * before the first network connect in this browser, the notice that anyone on
   * the network could connect.
   */
  private networkSection(s: Readonly<WizardState>): HTMLElement {
    const chosen = s.choice?.kind === 'tcp' ? s.choice : null;
    const reason = JSON.stringify([chosen, s.netNotice, s.netError, s.recent.length > 0]);
    if ((chosen || s.netNotice || s.netError || s.recent.length > 0) && reason !== this.netOpenedFor)
      this.ui.open.add('cw-network');
    this.netOpenedFor = reason;
    const use = (): void => {
      const host = document.getElementById('cw-net-host');
      const port = document.getElementById('cw-net-port');
      if (host instanceof HTMLInputElement) this.netHostText = host.value;
      if (port instanceof HTMLInputElement) this.netPortText = port.value;
      this.wizard.setNetAddress(this.netHostText, this.netPortText);
    };
    const onEnter = (ev: Event): void => {
      if ((ev as KeyboardEvent).key === 'Enter') {
        ev.preventDefault();
        use();
      }
    };
    const help = s.netError
      ? h(
          'p',
          {
            id: 'cw-net-help',
            class: 'cw-small cw-field-error',
            role: 'alert',
          },
          s.netError,
        )
      : h(
          'p',
          { id: 'cw-net-help', class: 'cw-small' },
          chosen
            ? h('span', {}, 'Chosen: ', h('span', { class: 'cw-mono' }, formatAddress(chosen)), '. Press Connect.')
            : `A name like robot.local or an IP address like 192.168.1.40. The port is ${DEFAULT_TCP_PORT} unless your board says otherwise.`,
        );
    return this.ui.details(
      'cw-network',
      [icon(Wifi, 16), 'Network (Wi-Fi)'],
      h(
        'div',
        { class: 'cw-details-body' },
        h(
          'div',
          { class: 'cw-net-row' },
          h(
            'div',
            { class: 'cw-field cw-grow' },
            h('label', { for: 'cw-net-host' }, 'Address'),
            h('input', {
              id: 'cw-net-host',
              type: 'text',
              class: 'cw-mono',
              spellcheck: 'false',
              autocomplete: 'off',
              inputmode: 'url',
              placeholder: 'robot.local or 192.168.1.40',
              value: this.netHostText,
              'aria-describedby': 'cw-net-help',
              'aria-invalid': s.netError ? 'true' : null,
              oninput: (ev: Event) => {
                this.netHostText = (ev.target as HTMLInputElement).value;
                this.dropStaleNetChoice();
              },
              onkeydown: onEnter,
            }),
          ),
          h(
            'div',
            { class: 'cw-field cw-net-port' },
            h('label', { for: 'cw-net-port' }, 'Port'),
            h('input', {
              id: 'cw-net-port',
              type: 'text',
              class: 'cw-mono',
              inputmode: 'numeric',
              autocomplete: 'off',
              placeholder: String(DEFAULT_TCP_PORT),
              value: this.netPortText,
              oninput: (ev: Event) => {
                this.netPortText = (ev.target as HTMLInputElement).value;
                this.dropStaleNetChoice();
              },
              onkeydown: onEnter,
            }),
          ),
          h(
            'button',
            {
              id: 'cw-net-use',
              type: 'button',
              class: 'cw-button cw-button-small',
              onclick: use,
            },
            'Use this address',
          ),
        ),
        help,
        s.recent.length > 0 &&
          h(
            'div',
            { class: 'cw-recent' },
            h('span', { id: 'cw-recent-label', class: 'cw-small' }, 'Recent:'),
            h(
              'ul',
              { class: 'cw-recent-list', 'aria-labelledby': 'cw-recent-label' },
              ...s.recent.map((a, i) =>
                h(
                  'li',
                  {},
                  h(
                    'button',
                    {
                      id: `cw-recent-${i}`,
                      type: 'button',
                      class: 'cw-button cw-button-small cw-mono',
                      onclick: () => {
                        this.netHostText = a.host;
                        this.netPortText = String(a.port);
                        this.wizard.useRecent(a);
                      },
                    },
                    formatAddress(a),
                  ),
                ),
              ),
            ),
          ),
        s.netNotice &&
          h(
            'div',
            {
              id: 'cw-net-notice',
              class: 'cw-callout cw-callout-warn',
              role: 'alertdialog',
              'aria-labelledby': 'cw-net-notice-title',
              'aria-describedby': 'cw-net-notice-text',
            },
            icon(TriangleAlert),
            h(
              'div',
              {},
              h('p', { id: 'cw-net-notice-title' }, h('strong', {}, 'Before you connect over the network')),
              h('p', { id: 'cw-net-notice-text' }, NETWORK_NOTICE),
              h(
                'div',
                { class: 'cw-actions' },
                h(
                  'button',
                  {
                    id: 'cw-net-accept',
                    type: 'button',
                    class: 'cw-button cw-button-primary',
                    onclick: () => void this.wizard.acceptNetworkNotice(),
                  },
                  'I understand, connect',
                ),
                h(
                  'button',
                  {
                    id: 'cw-net-cancel',
                    type: 'button',
                    class: 'cw-button',
                    onclick: () => this.wizard.dismissNetworkNotice(),
                  },
                  'Cancel',
                ),
              ),
            ),
          ),
      ),
    );
  }

  /** A port the list doesn't show: a pseudo-terminal, a /dev/serial/by-id/… link, COM10… */
  private typedPortField(s: Readonly<WizardState>): HTMLElement {
    const chosen = s.choice?.kind === 'serial' && s.choice.typed ? s.choice.port : null;
    if (chosen) this.ui.open.add('cw-typed-port');
    const use = (): void => {
      const input = document.getElementById('cw-port-path');
      if (input instanceof HTMLInputElement) this.typedPath = input.value;
      this.wizard.choose({ kind: 'serial', port: this.typedPath, typed: true });
    };
    return this.ui.details(
      'cw-typed-port',
      ['Enter a port path'],
      h(
        'div',
        { class: 'cw-field' },
        h('label', { for: 'cw-port-path' }, 'Port path'),
        h(
          'span',
          { class: 'cw-path-row' },
          h('input', {
            id: 'cw-port-path',
            type: 'text',
            class: 'cw-mono',
            spellcheck: 'false',
            autocomplete: 'off',
            placeholder: '/dev/ttyUSB0 or COM3',
            value: this.typedPath,
            'aria-describedby': 'cw-port-path-help',
            oninput: (ev: Event) => {
              this.typedPath = (ev.target as HTMLInputElement).value;
              // Connect must never go to a path other than the one in the field.
              const c = this.wizard.state.choice;
              if (c?.kind === 'serial' && c.typed && c.port !== this.typedPath.trim()) this.wizard.choose(null);
            },
            onkeydown: (ev: Event) => {
              if ((ev as KeyboardEvent).key === 'Enter') {
                ev.preventDefault();
                use();
              }
            },
          }),
          h(
            'button',
            { id: 'cw-port-path-use', type: 'button', class: 'cw-button cw-button-small', onclick: use },
            'Use this path',
          ),
        ),
        h(
          'p',
          { id: 'cw-port-path-help', class: 'cw-small' },
          chosen
            ? h('span', {}, 'Chosen: ', h('span', { class: 'cw-mono' }, chosen), '. Press Connect.')
            : "For a port that isn't listed, like a /dev/serial/by-id/… link or a simulator's pseudo-terminal.",
        ),
      ),
    );
  }

  render(s: Readonly<WizardState>): Node[] {
    const out: Node[] = [
      h(
        'p',
        { class: 'cw-lead' },
        'Pick the USB port your board is plugged into, or type its address if it is on Wi-Fi. No board yet? Try the simulated device: everything works the same.',
      ),
    ];
    if (s.devices.length > 0) {
      out.push(
        h(
          'section',
          { class: 'cw-section', 'aria-labelledby': 'cw-connected-title' },
          h('h3', { id: 'cw-connected-title' }, 'Already connected'),
          ...s.devices.map((d) =>
            h(
              'div',
              { class: 'cw-card cw-card-row' },
              icon(Cpu),
              h(
                'div',
                { class: 'cw-grow' },
                h('strong', {}, deviceName(d)),
                h('p', { class: 'cw-muted' }, deviceWhere(d)),
              ),
              controlBadge(d),
              h(
                'button',
                {
                  id: `cw-use-${d.device}`,
                  type: 'button',
                  class: 'cw-button',
                  onclick: () => this.wizard.useDevice(d.device),
                },
                'Use this device',
              ),
            ),
          ),
        ),
      );
    }

    const choice = s.choice;
    const portOption = (p: PortEntry, i: number): HTMLElement => {
      const inUse = this.wizard.portInUse(p.port);
      const usb = Boolean(p.vid_pid);
      return h(
        'label',
        {
          class: `cw-option${inUse ? ' cw-option-disabled' : ''}`,
          for: `cw-port-${i}`,
        },
        h('input', {
          id: `cw-port-${i}`,
          type: 'radio',
          name: 'cw-port',
          value: p.port,
          checked: choice?.kind === 'serial' && choice.port === p.port,
          disabled: inUse !== null,
          onchange: () => this.wizard.choose({ kind: 'serial', port: p.port }),
        }),
        icon(usb ? Usb : Cable, 20),
        h(
          'span',
          { class: 'cw-option-text' },
          h(
            'span',
            { class: 'cw-option-title' },
            h('span', { class: 'cw-mono' }, p.port),
            inUse && h('span', { class: 'cw-badge' }, 'connected'),
          ),
          p.description && p.description !== p.port && h('span', { class: 'cw-muted' }, p.description),
          (p.hint || p.vid_pid) &&
            h(
              'span',
              { class: 'cw-small' },
              p.hint ? `Looks like: ${p.hint}` : '',
              p.hint && p.vid_pid ? ' · ' : '',
              p.vid_pid ? h('span', { class: 'cw-mono' }, p.vid_pid) : '',
            ),
        ),
      );
    };
    // USB adapters first. Ports without USB ids (on Linux often dozens of built-in /dev/ttyS*)
    // are rarely a board, so they wait behind a disclosure.
    const indexed = s.ports.map((p, i) => ({ p, i }));
    const usbPorts = indexed.filter(({ p }) => p.vid_pid);
    const otherPorts = indexed.filter(({ p }) => !p.vid_pid);
    const radios: Node[] = usbPorts.map(({ p, i }) => portOption(p, i));
    const fakeChosen = choice?.kind === 'fake';
    radios.push(
      h(
        'label',
        { class: 'cw-option cw-option-sim', for: 'cw-port-fake' },
        h('input', {
          id: 'cw-port-fake',
          type: 'radio',
          name: 'cw-port',
          value: 'fake',
          checked: fakeChosen,
          onchange: () => this.wizard.choose({ kind: 'fake' }),
        }),
        icon(FlaskConical, 20),
        h(
          'span',
          { class: 'cw-option-text' },
          h('span', { class: 'cw-option-title' }, 'Simulated device'),
          h(
            'span',
            { class: 'cw-muted' },
            'A virtual board inside the backend. Practise connecting, mapping and STOP without hardware.',
          ),
        ),
        h(
          'span',
          { class: 'cw-inline-field' },
          h('span', { id: 'cw-fake-channels-label', class: 'cw-small' }, 'Channels'),
          h(
            'select',
            {
              id: 'cw-fake-channels',
              'aria-labelledby': 'cw-fake-channels-label',
              onchange: (ev: Event) => {
                this.wizard.setFakeChannels(Number((ev.target as HTMLSelectElement).value));
                this.wizard.choose({ kind: 'fake' });
              },
            },
            ...Array.from({ length: MAX_FAKE_CHANNELS }, (_, i) =>
              h('option', { value: i + 1, selected: s.fakeChannels === i + 1 }, String(i + 1)),
            ),
          ),
        ),
      ),
    );

    const listing = s.busy === 'ports' && !s.portsListed;
    if (choice?.kind === 'serial' && otherPorts.some(({ p }) => p.port === choice.port))
      this.ui.open.add('cw-other-ports');
    out.push(
      h(
        'section',
        {
          class: 'cw-section',
          'aria-labelledby': 'cw-ports-title',
          'aria-busy': s.busy === 'ports' ? 'true' : null,
        },
        h(
          'div',
          { class: 'cw-section-head' },
          h('h3', { id: 'cw-ports-title' }, 'Your board'),
          h(
            'button',
            {
              id: 'cw-refresh',
              type: 'button',
              class: 'cw-button cw-button-small',
              disabled: s.busy !== null,
              onclick: () => void this.wizard.refreshPorts(),
            },
            icon(RefreshCw, 16),
            s.busy === 'ports' ? 'Looking…' : 'Refresh',
          ),
        ),
        listing && h('p', { class: 'cw-muted', role: 'status' }, 'Looking for ports…'),
        s.portsListed &&
          usbPorts.length === 0 &&
          h(
            'p',
            { class: 'cw-empty' },
            'No USB board found. Plug in your board and press Refresh, or try the simulated device.',
          ),
        // The radios are the group, not the section (which also holds Refresh): axe aria-allowed-role.
        h('div', { class: 'cw-options', role: 'radiogroup', 'aria-labelledby': 'cw-ports-title' }, ...radios),
        otherPorts.length > 0 &&
          this.ui.details(
            'cw-other-ports',
            [`Other serial ports (${otherPorts.length})`],
            h(
              'p',
              { class: 'cw-small cw-details-note' },
              "These aren't USB adapters. Built-in serial ports are rarely a board, but yours might use one.",
            ),
            h('div', { class: 'cw-options cw-details-body' }, ...otherPorts.map(({ p, i }) => portOption(p, i))),
          ),
        this.typedPortField(s),
      ),
      this.networkSection(s),
      this.ui.details(
        'cw-settings',
        ['Connection settings'],
        h(
          'div',
          { class: 'cw-field' },
          h('label', { for: 'cw-baud' }, 'Speed (baud)'),
          h(
            'select',
            {
              id: 'cw-baud',
              'aria-describedby': 'cw-baud-help',
              onchange: (ev: Event) => this.wizard.setBaud(Number((ev.target as HTMLSelectElement).value)),
            },
            ...BAUD_RATES.map((b) => h('option', { value: b, selected: s.baud === b }, b.toLocaleString('en'))),
          ),
          h(
            'p',
            { id: 'cw-baud-help', class: 'cw-small' },
            '921,600 is the speed Robotic Simulator firmware uses. Change it only if your board was set up differently.',
          ),
        ),
      ),
      this.ui.details(
        'cw-help',
        [icon(CircleHelp, 16), "Don't see your board?"],
        h('ul', { class: 'cw-tips' }, ...BOARD_HELP.map((tip) => h('li', {}, tip))),
      ),
    );
    return out;
  }
}
