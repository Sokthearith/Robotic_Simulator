/** Step ②: what the connected board says about itself (CAPABILITIES), and its link. */
import { CircleAlert, Eye } from 'lucide';
import { channelProblem, channelWords } from '../../capabilities';
import { deviceName, deviceWhere } from '../device';
import type { WizardState } from '../types';
import { fact, featureList, h, icon, linkPill } from './dom';

export function identifyStep(s: Readonly<WizardState>): Node[] {
  const d = s.device;
  if (!d) return [h('p', { class: 'cw-empty' }, 'No device. Go back and connect one.')];
  const info = d.info;
  const caps = d.capabilities;
  const out: Node[] = [];
  if (d.control === 'other') {
    out.push(
      h(
        'div',
        { class: 'cw-callout cw-callout-info' },
        icon(Eye),
        h(
          'p',
          {},
          'Watching only: another window or tab controls this board. You can follow it here and press STOP at any time.',
        ),
      ),
    );
  }
  out.push(
    h(
      'section',
      { class: 'cw-card cw-device' },
      h(
        'div',
        { class: 'cw-device-head' },
        h(
          'div',
          {},
          h('h3', { class: 'cw-device-name' }, deviceName(d)),
          h('p', { class: 'cw-muted' }, deviceWhere(d)),
        ),
        linkPill(s.link),
      ),
      info &&
        h(
          'dl',
          { class: 'cw-facts' },
          ...fact('Board', info.board),
          ...fact('Firmware', info.fw, true),
          ...fact('Channels', String(info.channels)),
          ...fact('Protocol', `v${info.protocol}`),
          ...(caps ? fact('Watchdog', `${caps.watchdog_ms} ms`, true) : []),
          ...(caps ? fact('Also can', featureList(caps)) : []),
          ...fact('Serial number', info.uid, true),
        ),
    ),
  );
  if (d.faults.length > 0) {
    out.push(
      h(
        'div',
        { class: 'cw-callout cw-callout-danger' },
        icon(CircleAlert),
        h(
          'div',
          {},
          h(
            'p',
            {},
            'The board has a latched fault. It stays until you clear it: close this window, check the robot, then press Clear fault in the red banner.',
          ),
          h(
            'ul',
            { class: 'cw-small' },
            ...d.faults.map((f) =>
              h('li', {}, f.channel === undefined ? `${f.code} (whole board)` : `${f.code} on channel ${f.channel}`),
            ),
          ),
        ),
      ),
    );
  }
  if (caps && caps.channels.length > 0) {
    out.push(
      h(
        'section',
        { class: 'cw-section', 'aria-labelledby': 'cw-caps-title' },
        h('h3', { id: 'cw-caps-title' }, 'What each channel can do'),
        h(
          'div',
          { class: 'cw-table-wrap' },
          h(
            'table',
            { class: 'cw-table' },
            h(
              'thead',
              {},
              h(
                'tr',
                {},
                ...['Channel', 'Motor', 'Encoder', 'Can control', 'Reports', 'For a joint'].map((t) =>
                  h('th', { scope: 'col' }, t),
                ),
              ),
            ),
            h(
              'tbody',
              {},
              ...caps.channels.map((c) => {
                const w = channelWords(c);
                const problem = channelProblem(d, c.ch);
                return h(
                  'tr',
                  { id: `cw-caps-ch-${c.ch}` },
                  h('th', { scope: 'row', class: 'cw-mono' }, String(c.ch)),
                  h('td', {}, w.motor),
                  h('td', {}, w.encoder),
                  h('td', {}, w.control),
                  h('td', {}, w.telemetry, h('span', { class: 'cw-small cw-block' }, w.rate)),
                  h('td', { class: problem ? 'cw-warn-text' : '' }, problem ?? 'Yes'),
                );
              }),
            ),
          ),
        ),
      ),
    );
  }
  if (s.joints.length === 0)
    out.push(h('p', { class: 'cw-muted' }, 'Load a robot to map its joints to these channels.'));
  return out;
}
