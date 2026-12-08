/**
 * The dock's **Export CSV**: the visible window as CSV text, built in the
 * browser (P5-T7). Pure: no DOM; `index.ts` turns the text into a download.
 *
 * Same columns as the backend's recordings (ADR-0012):
 * `t,joint,channel,pos,vel,cur,err,out,target`, SI units on the joint side
 * (s, rad or m), empty cells for fields the device doesn't stream, `.`
 * decimals, after a short `#` header. One row per sample per joint, in time
 * order (joints in the order given when times tie). Unlike a recording, it
 * holds only what the browser received: at most 100 frames per second per
 * device.
 */
import type { JointMapping } from '../../api/messages';
import { FIELDS, type Field } from './convert';
import type { Series } from './ring';

export const CSV_COLUMNS = ['t', 'joint', 'channel', 'pos', 'vel', 'cur', 'err', 'out', 'target'] as const;

/** One joint's samples to export. */
export interface CsvTrace {
  mapping: JointMapping;
  /** The fields the device streams (`hw.device` `telemetry`): the others are empty cells. */
  fields: readonly string[];
  series: Series;
}

export interface CsvDevice {
  device: string;
  fw?: string;
  /** Telemetry rate (Hz), when known. */
  hz?: number;
}

export interface CsvMeta {
  /** The visible window, device clock (s). */
  from: number;
  to: number;
  devices: CsvDevice[];
  /** When the file was made (ISO 8601), for the header. */
  exportedAt: string;
}

export interface CsvResult {
  text: string;
  /** Data rows (not counting the `#` header and the column line). */
  rows: number;
}

/** A number as CSV: shortest exact form, `.` decimals; empty for a missing value. */
export function csvNumber(v: number): string {
  return Number.isFinite(v) ? String(v) : '';
}

/** A text cell, quoted only when it has to be (RFC 4180). */
export function csvText(s: string): string {
  return /[",\n\r]/.test(s) ? `"${s.replace(/"/g, '""')}"` : s;
}

/** Header lines must stay comments: no line breaks inside. */
function oneLine(s: string): string {
  return s.replace(/[\r\n]+/g, ' ');
}

export function buildCsv(traces: readonly CsvTrace[], meta: CsvMeta): CsvResult {
  const lines: string[] = [
    '# Robotic Simulator telemetry: the live view exported from the browser (at most 100 frames/s per device)',
    `# exported: ${oneLine(meta.exportedAt)}`,
    `# window: ${csvNumber(meta.from)} s to ${csvNumber(meta.to)} s (device clock)`,
  ];
  if (meta.devices.length > 1) {
    lines.push("# t is each device's own clock: rows of different devices are not on one time base");
  }
  for (const d of meta.devices) {
    const parts = [d.fw ? `fw ${d.fw}` : null, d.hz ? `${d.hz} Hz` : null].filter(Boolean);
    lines.push(oneLine(`# device ${d.device}${parts.length ? `: ${parts.join(', ')}` : ''}`));
  }
  for (const { mapping: m, fields } of traces) {
    lines.push(
      oneLine(
        `# joint ${m.joint}: ${m.device} channel ${m.channel}, gear_ratio ${m.gear_ratio}, ` +
          `direction ${m.direction}, zero_offset ${m.zero_offset}; streams ${fields.join(' ') || 'nothing'}`,
      ),
    );
  }
  lines.push(
    '# units: t s; pos, err, target rad or m (joint side); vel rad/s or m/s; cur A; out as the device sends it',
  );
  lines.push(CSV_COLUMNS.join(','));

  // Every sample in the window, then in time order (a stable sort keeps the joint order on ties).
  const rows: { t: number; line: string }[] = [];
  for (const { mapping: m, fields, series: s } of traces) {
    const streamed = new Set(fields.filter((f): f is Field => (FIELDS as readonly string[]).includes(f)));
    const hasTarget = streamed.has('pos') && streamed.has('err');
    const prefix = `,${csvText(m.joint)},${m.channel}`;
    for (let i = 0; i < s.t.length; i++) {
      const t = s.t[i]!;
      if (t < meta.from || t > meta.to) continue;
      let line = csvNumber(t) + prefix;
      for (const f of FIELDS) line += ',' + (streamed.has(f) ? csvNumber(s[f][i]!) : '');
      line += ',' + (hasTarget ? csvNumber(s.target[i]!) : '');
      rows.push({ t, line });
    }
  }
  rows.sort((a, b) => a.t - b.t);
  for (const r of rows) lines.push(r.line);
  return { text: lines.join('\n') + '\n', rows: rows.length };
}

/** A file name for the export, e.g. `telemetry-2026-12-08T10-15-30.csv`. */
export function csvFileName(exportedAt: string): string {
  return `telemetry-${exportedAt.slice(0, 19).replace(/:/g, '-')}.csv`;
}
