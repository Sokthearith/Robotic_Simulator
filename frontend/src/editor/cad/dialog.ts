/**
 * The *Import STEP* dialog (ADR-0032): one row per CAD part with a link
 * dropdown (or "Leave out"), guessed from the names; the CAD frame (units,
 * up axis, a move in millimetres); "keep generated shapes too". Resolves the
 * choices on **Apply**, null on Cancel or Escape. Native `<dialog>`.
 */
import { Box, Info } from 'lucide';
import { el, icon, uid } from '../table/dom';
import { UNIT_LABEL, guessLink, type CadPartRow, type CadUnit, type RobotLinks } from './model';
import './cad.css';

export interface CadChoices {
  /** The link of each row (same order), or null: left out. */
  links: (string | null)[];
  unit: CadUnit;
  up: 'z' | 'y';
  offsetMm: [number, number, number];
  keepShapes: boolean;
}

const LEAVE_OUT = '';

export function askCadAssignment(file: string, rows: readonly CadPartRow[], robot: RobotLinks, unit: CadUnit | null): Promise<CadChoices | null> {
  const titleId = uid('cad-title');
  const selects = rows.map((row) => {
    const select = el('select', { class: 'ed-input ed-select cad-link', 'data-part': row.path, 'aria-label': `Link for ${row.path}` });
    select.append(el('option', { value: LEAVE_OUT }, 'Leave out'), ...robot.links.map((l) => el('option', { value: l }, l)));
    select.value = guessLink(row.path, robot) ?? LEAVE_OUT;
    return select;
  });
  const tbody = el(
    'tbody',
    {},
    ...rows.map((row, i) =>
      el(
        'tr',
        {},
        el('td', { class: 'cad-path', title: row.path }, row.path),
        el('td', { class: 'cad-tris num' }, row.triangles.toLocaleString()),
        el('td', {}, selects[i]!),
      ),
    ),
  );

  const unitSelect = el('select', { class: 'ed-input ed-select', id: uid('cad-unit') });
  for (const u of ['mm', 'm', 'in'] as const) unitSelect.append(el('option', { value: u }, UNIT_LABEL[u]));
  unitSelect.value = unit ?? 'mm';
  const upSelect = el('select', { class: 'ed-input ed-select', id: uid('cad-up') });
  upSelect.append(el('option', { value: 'z' }, 'Z is up (SOLIDWORKS, Fusion, Onshape)'), el('option', { value: 'y' }, 'Y is up'));
  const offsets = (['x', 'y', 'z'] as const).map((axis) =>
    el('input', { class: 'ed-input ed-num', type: 'number', step: 1, value: 0, 'aria-label': `Move ${axis} (mm)`, 'data-offset': axis }),
  );
  const keep = el('input', { type: 'checkbox', id: uid('cad-keep') });
  const summary = el('p', { class: 'ed-hint', 'aria-live': 'polite' });
  const cancel = el('button', { type: 'button', class: 'ed-btn' }, 'Cancel');
  const apply = el('button', { type: 'submit', class: 'ed-btn ed-btn-primary', 'data-testid': 'cad-apply' }, icon(Box), 'Apply');

  const update = (): void => {
    const on = selects.filter((s) => s.value !== LEAVE_OUT).length;
    apply.disabled = on === 0;
    summary.textContent =
      on === 0
        ? 'Nothing is assigned yet: pick a link for at least one part.'
        : `${on} of ${rows.length} part${rows.length === 1 ? '' : 's'} will be drawn` +
          (on < rows.length ? `; ${rows.length - on} left out.` : '.');
  };
  for (const s of selects) s.addEventListener('change', update);
  update();

  const form = el(
    'form',
    { method: 'dialog', class: 'ed-dialog-body' },
    el('h2', { id: titleId, class: 'ed-dialog-title' }, icon(Box, 18), `Import STEP: ${file}`),
    el(
      'p',
      {},
      'Pick the link each CAD part rides on: it then moves with that link’s joint. ',
      'Parts were matched by name; change any that are wrong, or leave a part out. ',
      el(
        'span',
        { class: 'cad-tip', tabindex: 0, title: 'Model the robot in its zero pose: every joint at 0, as the robot file defines it.' },
        icon(Info, 14),
        el('span', { class: 'ed-sr' }, 'Model the robot in its zero pose'),
      ),
    ),
    el(
      'div',
      { class: 'cad-table-wrap' },
      el(
        'table',
        { class: 'cad-table' },
        el('thead', {}, el('tr', {}, el('th', { scope: 'col' }, 'CAD part'), el('th', { scope: 'col' }, 'Triangles'), el('th', { scope: 'col' }, 'Link'))),
        tbody,
      ),
    ),
    summary,
    el(
      'fieldset',
      { class: 'cad-frame' },
      el('legend', { class: 'ed-label' }, 'CAD frame'),
      el(
        'div',
        { class: 'ed-fields' },
        el(
          'div',
          { class: 'ed-field' },
          el('label', { class: 'ed-label', for: unitSelect.id }, 'Units'),
          unitSelect,
          el('span', { class: 'ed-hint' }, unit ? `The file says ${UNIT_LABEL[unit]}.` : 'The file doesn’t say: millimetres assumed.'),
        ),
        el('div', { class: 'ed-field' }, el('label', { class: 'ed-label', for: upSelect.id }, 'Up axis'), upSelect),
        el('div', { class: 'ed-field' }, el('span', { class: 'ed-label' }, 'Move the CAD by (mm): x y z'), el('div', { class: 'cad-offset' }, ...offsets)),
      ),
    ),
    el('label', { class: 'cad-check', for: keep.id }, keep, ' Keep the generated shapes too'),
    el(
      'p',
      { class: 'ed-hint' },
      'Next: Apply saves the robot with its CAD parts. Open it in the simulator to see them move. ',
      'The CAD’s origin must be the robot’s base, and the robot in its zero pose.',
    ),
    el('div', { class: 'ed-dialog-actions' }, cancel, apply),
  );
  const dialog = el('dialog', { class: 'ed-dialog cad-dialog', 'aria-labelledby': titleId }, form);

  return new Promise((resolve) => {
    let answer: CadChoices | null = null;
    cancel.addEventListener('click', () => dialog.close());
    form.addEventListener('submit', (event) => {
      event.preventDefault();
      answer = {
        links: selects.map((s) => (s.value === LEAVE_OUT ? null : s.value)),
        unit: unitSelect.value as CadUnit,
        up: upSelect.value === 'y' ? 'y' : 'z',
        offsetMm: offsets.map((o) => Number(o.value) || 0) as [number, number, number],
        keepShapes: keep.checked,
      };
      dialog.close();
    });
    dialog.addEventListener('close', () => {
      dialog.remove();
      resolve(answer);
    });
    document.body.append(dialog);
    dialog.showModal();
    (selects[0] ?? apply).focus();
  });
}
