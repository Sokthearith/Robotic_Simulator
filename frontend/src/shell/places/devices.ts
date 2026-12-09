/**
 * The Hardware place's *Devices* (Phase 8 S3, docs/UI_DESIGN.md §5–§6): one
 * card per connected device, as it describes itself (CAPABILITIES, never a
 * board name): name, where it is connected, firmware, channels and how many
 * are mapped, link health, telemetry rate, who controls it, faults, and
 * *Disconnect* (the backend sends STOP first, SAFETY.md rule 5).
 */
import type { LinkHealth } from '../../api/messages';
import type { DeviceEntry, HardwareShell, ShellState } from '../../app/hardware';
import { deviceName, deviceWhere, type ConnectWizard } from '../../ui/connectWizard';
import { byId, el } from '../../ui/dom';

const LINK: Record<LinkHealth, { word: string; tone: 'live' | 'warn' | 'danger' }> = {
  ok: { word: 'Good', tone: 'live' },
  degraded: { word: 'Slow', tone: 'warn' },
  lost: { word: 'Lost', tone: 'danger' },
};
const CONTROL = { you: 'This tab', other: 'Another tab (this one watches)', none: 'Nobody yet' };

const safeId = (id: string): string => id.replace(/[^a-zA-Z0-9_-]/g, '_');

/** The connected devices, one card each; refreshed in place (link, rate) so focus stays put. */
export class DeviceList {
  private readonly list = byId('hw-devices');
  private readonly connect = byId<HTMLButtonElement>('hw-connect');
  private readonly connectLabel = document.getElementById('hw-connect-label');
  private key = '';
  private readonly errors = new Map<string, string>();

  constructor(
    private readonly hardware: HardwareShell,
    private readonly wizard: ConnectWizard,
  ) {
    hardware.subscribe((s) => this.render(s));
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
          el('p', { class: 'hw-empty-title' }, 'No device connected'),
          el(
            'p',
            { class: 'hw-empty-text' },
            s.mode === 'hardware'
              ? 'The connect wizard finds boards on USB or on the network, and maps each joint to a channel.'
              : 'Connect a board with the wizard: it finds boards on USB or on the network. The simulator keeps running meanwhile.',
          ),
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
      el('span', { class: 'status-dot', 'aria-hidden': 'true' }),
      status.word,
    );
    const facts = el('dl', { class: 'hw-facts' });
    const fact = (term: string, value: Node | string, cls = ''): void => {
      facts.append(el('dt', {}, term), el('dd', { class: cls || null }, value));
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

    const disconnect = el(
      'button',
      {
        class: 'btn',
        id: `hw-dev-${id}-disconnect`,
        type: 'button',
        'aria-describedby': `hw-dev-${id}-name hw-dev-${id}-disconnect-note`,
      },
      'Disconnect',
    );
    disconnect.addEventListener('click', () => void this.disconnect(d.device, disconnect));
    const note = el(
      'p',
      { class: 'hw-card-note', id: `hw-dev-${id}-disconnect-note` },
      this.errors.get(d.device) ?? 'Its motors stop first.',
    );
    if (this.errors.has(d.device)) note.classList.add('hw-tone-danger');
    return el(
      'article',
      { class: 'hw-card', id: `hw-dev-${id}`, 'aria-labelledby': `hw-dev-${id}-name` },
      el('div', { class: 'hw-card-head' }, title, badge),
      facts,
      el('div', { class: 'hw-card-actions' }, disconnect, note),
    );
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
