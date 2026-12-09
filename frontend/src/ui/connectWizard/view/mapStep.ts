/** Step ③: map each joint to a channel, with gear ratio, direction and zero offset. */
import { CircleAlert } from 'lucide';
import { channelNote } from '../../capabilities';
import { deviceName } from '../device';
import { UNIT } from '../format';
import type { MapRow, WizardState } from '../types';
import type { ConnectWizard } from '../wizard';
import { h, icon } from './dom';

export class MapStep {
  constructor(private readonly wizard: ConnectWizard) {}

  render(s: Readonly<WizardState>): Node[] {
    const channels = this.wizard.channels();
    const fromFile = s.rows.some((r) => r.fromRobotFile);
    const fromBackend = s.mapped.length > 0;
    const note = fromBackend
      ? 'This is the mapping you saved before.'
      : fromFile
        ? "Prefilled from the robot file's hardware settings."
        : 'Suggested: the joints in order on channels 0, 1, 2… Check that it matches your wiring.';
    const out: Node[] = [
      h(
        'p',
        { class: 'cw-lead' },
        'Tell the simulator which motor channel drives each joint. Nothing moves: this only records the wiring.',
      ),
      h('p', { class: 'cw-muted' }, note),
    ];
    const rowsWithErrors = s.rows.filter((r) => r.error);
    if (rowsWithErrors.length > 0 && !s.error) {
      out.push(
        h(
          'div',
          { class: 'cw-callout cw-callout-danger', role: 'alert' },
          icon(CircleAlert),
          h(
            'p',
            {},
            `Fix ${rowsWithErrors.length === 1 ? 'the joint' : `${rowsWithErrors.length} joints`} marked below, then save again.`,
          ),
        ),
      );
    }
    out.push(
      h(
        'div',
        { class: 'cw-table-wrap' },
        h(
          'table',
          { class: 'cw-table cw-map' },
          h(
            'thead',
            {},
            h(
              'tr',
              {},
              h('th', { scope: 'col' }, 'Joint'),
              h('th', { scope: 'col' }, 'Channel'),
              h('th', { scope: 'col' }, 'Gear ratio'),
              h('th', { scope: 'col' }, 'Direction'),
              h('th', { scope: 'col' }, 'Zero offset'),
            ),
          ),
          h('tbody', {}, ...s.rows.flatMap((row) => this.mapRow(row, channels, s.busy !== null))),
        ),
      ),
    );
    return out;
  }

  private mapRow(row: MapRow, channels: number[], busy: boolean): Node[] {
    const id = row.joint.replace(/[^A-Za-z0-9_-]/g, '_');
    const errId = `cw-err-${id}`;
    const unmapped = row.channel === null;
    const unit = UNIT[row.unit];
    const described = row.error ? errId : null;
    const tr = h(
      'tr',
      { class: row.error ? 'cw-row-error' : '' },
      h(
        'th',
        { scope: 'row' },
        h('span', { class: 'cw-joint' }, row.label),
        row.label !== row.joint && h('span', { class: 'cw-mono cw-small' }, row.joint),
        row.fromRobotFile && h('span', { class: 'cw-badge' }, 'robot file'),
        row.otherDevice &&
          row.channel === null &&
          h('span', { class: 'cw-badge' }, `on ${this.otherDeviceName(row.otherDevice)}`),
      ),
      h(
        'td',
        {},
        h(
          'select',
          {
            id: `cw-ch-${id}`,
            'aria-label': `Channel for ${row.label}`,
            'aria-invalid': row.error ? 'true' : null,
            'aria-describedby': described,
            disabled: busy,
            onchange: (ev: Event) => {
              const v = (ev.target as HTMLSelectElement).value;
              this.wizard.setRow(row.joint, {
                channel: v === '' ? null : Number(v),
              });
            },
          },
          h('option', { value: '', selected: unmapped }, 'Not connected'),
          ...channels.map((c) =>
            h(
              'option',
              { value: c, selected: row.channel === c },
              channelNote(this.wizard.state.device, c)
                ? `Channel ${c} (${channelNote(this.wizard.state.device, c)!})`
                : `Channel ${c}`,
            ),
          ),
        ),
      ),
      h(
        'td',
        {},
        h('input', {
          id: `cw-gear-${id}`,
          type: 'number',
          inputmode: 'decimal',
          step: 0.01,
          value: row.gear_ratio,
          'aria-label': `Gear ratio for ${row.label}`,
          'aria-describedby': described,
          disabled: busy || unmapped,
          onchange: (ev: Event) =>
            this.wizard.setRow(row.joint, {
              gear_ratio: (ev.target as HTMLInputElement).valueAsNumber,
            }),
        }),
      ),
      h(
        'td',
        {},
        h(
          'select',
          {
            id: `cw-dir-${id}`,
            'aria-label': `Direction for ${row.label}`,
            disabled: busy || unmapped,
            onchange: (ev: Event) =>
              this.wizard.setRow(row.joint, {
                direction: (ev.target as HTMLSelectElement).value === '-1' ? -1 : 1,
              }),
          },
          h('option', { value: 1, selected: row.direction === 1 }, 'Normal'),
          h('option', { value: -1, selected: row.direction === -1 }, 'Reversed'),
        ),
      ),
      h(
        'td',
        {},
        h(
          'span',
          { class: 'cw-unit-input' },
          h('input', {
            id: `cw-zero-${id}`,
            type: 'number',
            inputmode: 'decimal',
            step: unit.step,
            value: +(row.zero_offset / unit.scale).toFixed(6),
            'aria-label': `Zero offset for ${row.label}, in ${unit.symbol}`,
            'aria-describedby': described,
            disabled: busy || unmapped,
            onchange: (ev: Event) =>
              this.wizard.setRow(row.joint, {
                zero_offset: (ev.target as HTMLInputElement).valueAsNumber * unit.scale,
              }),
          }),
          h('span', { class: 'cw-muted', 'aria-hidden': 'true' }, unit.symbol),
        ),
      ),
    );
    if (!row.error) return [tr];
    return [
      tr,
      h(
        'tr',
        { class: 'cw-row-error-text' },
        h('td', { colspan: 5 }, h('p', { id: errId }, icon(CircleAlert, 16), row.error)),
      ),
    ];
  }

  private otherDeviceName(id: string): string {
    const d = this.wizard.state.devices.find((x) => x.device === id);
    return d ? deviceName(d) : id;
  }
}
