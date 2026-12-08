/**
 * The editor's modal dialogs (P6-T7): "discard your changes?" and "save as".
 * Native `<dialog>` with `showModal()`: focus is trapped and Escape cancels.
 */
import { Save, TriangleAlert } from 'lucide';
import { robotNameProblem } from './draft';
import { el, icon, uid } from './dom';

function open(dialog: HTMLDialogElement): void {
  document.body.append(dialog);
  dialog.showModal();
}

/**
 * Ask before throwing away unsaved changes. Resolves true when the user
 * confirms, false on Cancel or Escape.
 */
export function confirmDiscard(what: string): Promise<boolean> {
  const titleId = uid('ed-confirm-title');
  const textId = uid('ed-confirm-text');
  const cancel = el('button', { type: 'button', class: 'ed-btn', value: 'cancel' }, 'Keep editing');
  const discard = el('button', { type: 'button', class: 'ed-btn ed-btn-danger', value: 'discard' }, 'Discard changes');
  const dialog = el(
    'dialog',
    { class: 'ed-dialog', 'aria-labelledby': titleId, 'aria-describedby': textId },
    el(
      'div',
      { class: 'ed-dialog-body' },
      el('h2', { id: titleId, class: 'ed-dialog-title' }, icon(TriangleAlert, 18), 'Discard your changes?'),
      el('p', { id: textId }, `This robot has changes that aren't saved. ${what} throws them away.`),
      el('div', { class: 'ed-dialog-actions' }, cancel, discard),
    ),
  );
  return new Promise((resolve) => {
    let answer = false;
    cancel.addEventListener('click', () => dialog.close());
    discard.addEventListener('click', () => {
      answer = true;
      dialog.close();
    });
    dialog.addEventListener('close', () => {
      dialog.remove();
      resolve(answer);
    });
    open(dialog);
    cancel.focus();
  });
}

export interface SaveAsOptions {
  /** The name to offer. */
  suggested: string;
  /** Built-in robot names: refused. */
  builtin: ReadonlySet<string>;
  /** The user's robot names: allowed, with a "replaces it" note. */
  mine: ReadonlySet<string>;
}

/** Ask for the name to save under. Resolves the name, or null on Cancel. */
export function askSaveName(options: SaveAsOptions): Promise<string | null> {
  const titleId = uid('ed-saveas-title');
  const inputId = uid('ed-saveas-name');
  const hintId = uid('ed-saveas-hint');
  const input = el('input', {
    id: inputId,
    class: 'ed-input ed-input-wide',
    type: 'text',
    value: options.suggested,
    autocomplete: 'off',
    spellcheck: 'false',
    maxlength: 64,
    'aria-describedby': hintId,
  });
  const hint = el('p', { id: hintId, class: 'ed-hint', 'aria-live': 'polite' });
  const cancel = el('button', { type: 'button', class: 'ed-btn' }, 'Cancel');
  const save = el('button', { type: 'submit', class: 'ed-btn ed-btn-primary' }, icon(Save), 'Save');
  const form = el(
    'form',
    { method: 'dialog', class: 'ed-dialog-body' },
    el('h2', { id: titleId, class: 'ed-dialog-title' }, icon(Save, 18), 'Save as'),
    el(
      'p',
      {},
      'Your robot is saved in your own folder (not in the app), as an ordinary robot file you can open in the simulator.',
    ),
    el('label', { for: inputId, class: 'ed-label' }, 'Robot name'),
    input,
    hint,
    el('div', { class: 'ed-dialog-actions' }, cancel, save),
  );
  const dialog = el('dialog', { class: 'ed-dialog', 'aria-labelledby': titleId }, form);

  const check = (): string | null => {
    const name = input.value.trim();
    const problem =
      robotNameProblem(name) ??
      (options.builtin.has(name) ? `"${name}" is a built-in robot: pick another name for yours.` : null);
    input.setAttribute('aria-invalid', String(problem !== null));
    hint.classList.toggle('ed-hint-bad', problem !== null);
    hint.textContent =
      problem ??
      (options.mine.has(name)
        ? `You already have a robot called "${name}": saving replaces it.`
        : 'Lower-case letters, digits and _, starting with a letter.');
    save.disabled = problem !== null;
    return problem === null ? name : null;
  };
  input.addEventListener('input', check);
  check();

  return new Promise((resolve) => {
    let answer: string | null = null;
    cancel.addEventListener('click', () => dialog.close());
    form.addEventListener('submit', (event) => {
      event.preventDefault();
      const name = check();
      if (name === null) return;
      answer = name;
      dialog.close();
    });
    dialog.addEventListener('close', () => {
      dialog.remove();
      resolve(answer);
    });
    open(dialog);
    input.select();
  });
}
