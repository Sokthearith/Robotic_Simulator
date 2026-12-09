/**
 * Quick jump (docs/UI_DESIGN.md §5): one searchable list of the places, their
 * pages, the robots and the common actions. `Ctrl`+`K` (or `⌘K`, or the search
 * button in the top bar) opens it; type, arrows, `Enter`. It only navigates
 * and presses buttons that are already on the page, so every rule a button
 * carries (disabled, safety checks) still applies.
 */
import { byId, el } from '../ui/dom';
import type { Route } from './router';

interface Command {
  group: 'Go to' | 'Robot' | 'Action';
  label: string;
  /** Extra words the search matches. */
  words?: string;
  run: () => void;
}

interface Deps {
  go: (route: Route) => void;
}

/** Commands whose every search word appears in the label, group or extra words. */
export function matchCommands<T extends { group: string; label: string; words?: string }>(all: readonly T[], query: string): T[] {
  const terms = query.toLowerCase().split(/\s+/).filter(Boolean);
  return all.filter((c) => {
    const text = `${c.group} ${c.label} ${c.words ?? ''}`.toLowerCase();
    return terms.every((t) => text.includes(t));
  });
}

function press(id: string): () => void {
  return () => document.getElementById(id)?.click();
}

function commands({ go }: Deps): Command[] {
  const list: Command[] = [
    { group: 'Go to', label: 'Simulate', words: 'move robot 3d ik fk path', run: () => go({ place: 'simulate', sub: '' }) },
    { group: 'Go to', label: 'Build › Builder', words: 'editor parts template', run: () => go({ place: 'build', sub: 'builder' }) },
    { group: 'Go to', label: 'Build › Robot (D-H table)', words: 'editor dh joints', run: () => go({ place: 'build', sub: 'robot' }) },
    { group: 'Go to', label: 'Build › Diagram', words: 'editor', run: () => go({ place: 'build', sub: 'diagram' }) },
    { group: 'Go to', label: 'Build › Hardware', words: 'editor mapping channels', run: () => go({ place: 'build', sub: 'hardware' }) },
    { group: 'Go to', label: 'Hardware', words: 'devices connect motors', run: () => go({ place: 'hardware', sub: '' }) },
    { group: 'Go to', label: 'Hardware › Setup', words: 'mapping channels', run: () => go({ place: 'hardware', sub: 'setup' }) },
    { group: 'Go to', label: 'Lab', words: 'graphs tuning calibration telemetry', run: () => go({ place: 'lab', sub: '' }) },
  ];
  const robots = byId<HTMLSelectElement>('select-robot-type');
  for (const option of robots.options) {
    if (option.value === robots.value) continue;
    list.push({
      group: 'Robot',
      label: `Load ${option.textContent ?? option.value}`,
      words: 'switch robot',
      run: () => {
        robots.value = option.value;
        robots.dispatchEvent(new Event('change', { bubbles: true }));
      },
    });
  }
  list.push(
    { group: 'Action', label: 'Connect a device', words: 'board serial port wizard', run: press('btn-device') },
    { group: 'Action', label: 'Simulation mode', words: 'switch', run: press('btn-sim') },
    { group: 'Action', label: 'Hardware mode', words: 'switch real robot', run: press('btn-hw') },
    { group: 'Action', label: 'Basic / Advanced tools', words: 'toggle lab', run: press('btn-view') },
    { group: 'Action', label: 'Light / dark theme', words: 'toggle colour color', run: press('btn-theme-toggle') },
    { group: 'Action', label: 'Help and keys', words: 'shortcuts keyboard', run: press('btn-help') },
  );
  return list;
}

export function mountQuickJump(deps: Deps): void {
  const dialog = byId<HTMLDialogElement>('quick-jump');
  const input = byId<HTMLInputElement>('quick-jump-input');
  const listbox = byId('quick-jump-list');
  let shown: Command[] = [];
  let active = 0;

  const mark = (): void => {
    [...listbox.querySelectorAll('[role="option"]')].forEach((node, i) => {
      node.setAttribute('aria-selected', String(i === active));
      if (i === active) {
        input.setAttribute('aria-activedescendant', node.id);
        node.scrollIntoView({ block: 'nearest' });
      }
    });
    if (shown.length === 0) input.removeAttribute('aria-activedescendant');
  };

  const run = (command: Command | undefined): void => {
    if (!command) return;
    dialog.close();
    command.run();
  };

  const render = (all: Command[]): void => {
    shown = matchCommands(all, input.value);
    active = 0;
    listbox.replaceChildren();
    let group = '';
    shown.forEach((command, i) => {
      if (command.group !== group) {
        group = command.group;
        listbox.append(el('li', { class: 'qj-group', role: 'presentation' }, group));
      }
      const item = el('li', { id: `qj-opt-${i}`, class: 'qj-option', role: 'option' }, command.label);
      item.addEventListener('click', () => run(command));
      item.addEventListener('pointermove', () => {
        if (active === i) return;
        active = i;
        mark();
      });
      listbox.append(item);
    });
    if (shown.length === 0) listbox.append(el('li', { class: 'qj-empty', role: 'presentation' }, 'Nothing matches. Try a place, a robot or an action.'));
    mark();
  };

  const open = (): void => {
    if (dialog.open) return;
    const all = commands(deps);
    input.value = '';
    input.oninput = () => render(all);
    dialog.showModal();
    render(all);
  };

  input.addEventListener('keydown', (event) => {
    if (event.key === 'ArrowDown' || event.key === 'ArrowUp') {
      event.preventDefault();
      if (shown.length === 0) return;
      active = (active + (event.key === 'ArrowDown' ? 1 : -1) + shown.length) % shown.length;
      mark();
    } else if (event.key === 'Enter') {
      event.preventDefault();
      run(shown[active]);
    }
  });
  // A click on the backdrop (the dialog itself, not its content) closes it.
  dialog.addEventListener('click', (event) => {
    if (event.target === dialog) dialog.close();
  });
  byId('btn-quick-jump').addEventListener('click', open);
  window.addEventListener('keydown', (event) => {
    if ((event.ctrlKey || event.metaKey) && !event.altKey && event.key.toLowerCase() === 'k') {
      event.preventDefault();
      open();
    }
  });
}
