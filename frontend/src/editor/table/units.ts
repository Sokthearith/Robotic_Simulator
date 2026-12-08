/**
 * Units in the robot editor's table (P6-T7). A draft is a robot file, so its
 * values are bare SI numbers (metres, radians) or human strings (`"150mm"`,
 * `"90deg"`; docs/ROBOT_DESCRIPTION.md §1). The table shows angles in degrees
 * and lengths in millimetres, and writes back what the user typed as such a
 * string. Pure: no DOM. These are display conversions only; every kinematic
 * quantity is computed by the backend (ADR-0001).
 */

export type Quantity = 'length' | 'angle';

const NUMBER = String.raw`[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?`;
const UNITS: Record<Quantity, Record<string, number>> = {
  length: { m: 1, cm: 0.01, mm: 0.001 },
  angle: { rad: 1, deg: Math.PI / 180 },
};
const PATTERN = new RegExp(`^\\s*(${NUMBER})\\s*([a-z]*)\\s*$`);

/** What the table shows each quantity in. */
export const DISPLAY_UNIT: Record<Quantity, 'mm' | 'deg'> = { length: 'mm', angle: 'deg' };

/** A robot-file value (`0.15`, `"150mm"`, `"90deg"`) in SI, or null if it isn't one. */
export function parseQuantity(value: unknown, kind: Quantity): number | null {
  if (typeof value === 'number') return Number.isFinite(value) ? value : null;
  if (typeof value !== 'string') return null;
  const match = PATTERN.exec(value);
  if (!match) return null;
  const number = Number(match[1]);
  const unit = match[2] ?? '';
  if (unit === '') return Number.isFinite(number) ? number : null;
  const factor = UNITS[kind][unit];
  if (factor === undefined) return null;
  const si = number * factor;
  return Number.isFinite(si) ? si : null;
}

/** SI -> the table's unit (mm or degrees). */
export function toDisplay(si: number, kind: Quantity): number {
  return si / UNITS[kind][DISPLAY_UNIT[kind]]!;
}

/** The table's unit -> SI. */
export function fromDisplay(value: number, kind: Quantity): number {
  return value * UNITS[kind][DISPLAY_UNIT[kind]]!;
}

/** A number for an input box: at most 3 decimals, no trailing zeros, never "-0". */
export function formatNumber(value: number): string {
  const rounded = Number(value.toFixed(3));
  return Object.is(rounded, -0) ? '0' : String(rounded);
}

/** A robot-file value as the table shows it (`"0.15"` -> `"150"`); `""` if it isn't one. */
export function displayText(value: unknown, kind: Quantity): string {
  const si = parseQuantity(value, kind);
  return si === null ? '' : formatNumber(toDisplay(si, kind));
}

/**
 * What the user typed in a cell, as a robot-file value: a bare number is in
 * the table's unit (`"90"` in an angle cell -> `"90deg"`); a number with a
 * unit of the right kind is kept (`"1.5rad"`). Null when it isn't a quantity.
 */
export function cellValue(text: string, kind: Quantity): string | null {
  const match = PATTERN.exec(text);
  if (!match) return null;
  const number = Number(match[1]);
  if (!Number.isFinite(number)) return null;
  const unit = match[2] ?? '';
  if (unit === '') return `${formatNumber(number)}${DISPLAY_UNIT[kind]}`;
  return UNITS[kind][unit] === undefined ? null : `${match[1]}${unit}`;
}

/** The plain-words hint for a cell that isn't a quantity. */
export function cellHint(kind: Quantity): string {
  return kind === 'angle'
    ? 'Type a number of degrees, like 90 (or "1.57rad")'
    : 'Type a number of millimetres, like 150 (or "0.15m")';
}

/** A length in mm as a robot-file string (`"150mm"`). */
export function mm(valueMm: number): string {
  return `${formatNumber(valueMm)}mm`;
}

/** An angle in degrees as a robot-file string (`"90deg"`). */
export function deg(valueDeg: number): string {
  return `${formatNumber(valueDeg)}deg`;
}
