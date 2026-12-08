/**
 * The builder's stat bars (Phase 7, ADR-0023): DOF, reach, horizontal reach
 * and vertical range of the draft, from the backend (`POST /api/editor/stats`,
 * 700 poses within the limits; the browser computes nothing). After each change
 * a bar shows ▲ or ▼ and by how much. `statRows` is pure (unit-tested); the
 * view draws them.
 */
import type { DraftStatsJson } from '../../api/messages';
import { el } from '../table/dom';

export interface StatRow {
  key: 'dof' | 'reach' | 'horizontal' | 'vertical';
  label: string;
  /** The value as shown: a count, or mm. */
  value: number;
  text: string;
  /** Bar length, 0 to 1. */
  fraction: number;
  /** Against the previous stats: up, down or unchanged (null). */
  change: 'up' | 'down' | null;
  /** The change in words, e.g. "+120 mm" (empty when unchanged). */
  delta: string;
}

const MAX_DOF = 8;

function values(s: DraftStatsJson): Record<StatRow['key'], number> {
  return {
    dof: s.dof,
    reach: s.reach * 1000,
    horizontal: s.horizontal_reach * 1000,
    vertical: (s.z_range[1] - s.z_range[0]) * 1000,
  };
}

/** The bars' length scale (mm): at least 500, in steps of 250, so small arms still show. */
export function statScale(s: DraftStatsJson): number {
  return Math.max(500, Math.ceil((s.reach * 1000 * 1.1) / 250) * 250);
}

/** The rows for `stats`, compared with `previous` (none: no arrows); lengths on a `scale` mm bar. */
export function statRows(stats: DraftStatsJson, previous: DraftStatsJson | null, scale: number): StatRow[] {
  const now = values(stats);
  const before = previous ? values(previous) : null;
  const rows: [StatRow['key'], string][] = [
    ['dof', 'Degrees of freedom'],
    ['reach', 'Reach'],
    ['horizontal', 'Horizontal reach'],
    ['vertical', 'Vertical range'],
  ];
  return rows.map(([key, label]) => {
    const value = now[key];
    const isDof = key === 'dof';
    const diff = before ? value - before[key] : 0;
    const changed = isDof ? diff !== 0 : Math.abs(diff) >= 0.5;
    const unit = isDof ? '' : ' mm';
    return {
      key,
      label,
      value,
      text: isDof ? String(value) : `${Math.round(value)} mm`,
      fraction: Math.min(1, Math.max(0, value / (isDof ? MAX_DOF : scale))),
      change: changed ? (diff > 0 ? 'up' : 'down') : null,
      delta: changed ? `${diff > 0 ? '+' : '−'}${Math.round(Math.abs(diff))}${unit}` : '',
    };
  });
}

/** The stat card: a bar per row, the change after the last edit, and a note while it updates. */
export class StatsView {
  readonly root = el('section', { class: 'card bd-card bd-stats', 'aria-labelledby': 'bd-stats-title' });
  private readonly list = el('dl', { class: 'bd-stat-list' });
  private readonly note = el('p', { class: 'ed-hint', 'aria-live': 'polite' });
  private previous: DraftStatsJson | null = null;
  private scale = 500;
  /** The rows shown (tests read them through the builder's hook). */
  rows: StatRow[] = [];

  constructor() {
    this.root.append(el('h2', { class: 'section-title', id: 'bd-stats-title' }, 'Stats'), this.list, this.note);
  }

  /** Show new stats; `compare` false starts afresh (another robot), without arrows. */
  show(stats: DraftStatsJson, compare: boolean): void {
    this.list.classList.remove('bd-stale');
    const previous = compare ? this.previous : null;
    this.scale = compare ? Math.max(this.scale, statScale(stats)) : statScale(stats);
    this.rows = statRows(stats, previous, this.scale);
    this.previous = stats;
    this.note.textContent = `From 700 poses within the joint limits. Bars: up to ${this.scale} mm.`;
    this.list.replaceChildren(
      ...this.rows.flatMap((row) => [
        el('dt', { class: 'bd-stat-label' }, row.label),
        el(
          'dd',
          { class: 'bd-stat', 'data-stat': row.key, 'data-change': row.change ?? 'none' },
          el(
            'span',
            { class: 'bd-bar', 'aria-hidden': 'true' },
            el('span', { class: 'bd-bar-fill', style: `width: ${(row.fraction * 100).toFixed(1)}%` }),
          ),
          el('span', { class: 'bd-stat-value num' }, row.text),
          row.change
            ? el(
                'span',
                { class: `bd-stat-change bd-stat-${row.change}`, title: `${row.change === 'up' ? 'Up' : 'Down'} ${row.delta} after the last change` },
                `${row.change === 'up' ? '▲' : '▼'} ${row.delta}`,
              )
            : null,
        ),
      ]),
    );
  }

  /** The draft has problems (or the request failed): say so, keep the last numbers dimmed. */
  unavailable(why: string): void {
    this.note.textContent = why;
    this.list.classList.add('bd-stale');
  }
}
