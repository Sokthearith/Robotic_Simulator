/** SI values in the joint's display unit (degrees, millimetres…), for the wizard's numbers. */
import type { DisplayUnit } from '../../api/messages';
import type { TestRow } from './types';

/** SI → display units (degrees, millimetres...) and back, for the zero offset. */
export const UNIT: Record<DisplayUnit, { scale: number; symbol: string; step: number }> = {
  deg: { scale: Math.PI / 180, symbol: '°', step: 0.1 },
  rad: { scale: 1, symbol: 'rad', step: 0.001 },
  mm: { scale: 0.001, symbol: 'mm', step: 0.1 },
  m: { scale: 1, symbol: 'm', step: 0.0001 },
};

/** An SI value in its display unit: `5.0°`, `+5.0°` (`signed`), `12.5 mm`. */
export function formatValue(si: number, unit: DisplayUnit, signed = false): string {
  const digits = unit === 'rad' ? 3 : unit === 'm' ? 4 : 1;
  const v = si / UNIT[unit].scale;
  const rounded = Number(v.toFixed(digits));
  const text = (rounded === 0 ? 0 : rounded).toFixed(digits); // never "-0.0"
  const sign = signed && rounded > 0 ? '+' : '';
  const symbol = UNIT[unit].symbol;
  return `${sign}${text.replace('-', '−')}${symbol === '°' ? '°' : ` ${symbol}`}`;
}

/** A step ④ row's live numbers as shown: the measured position now and its change since the jog. */
export function readoutText(row: TestRow, now: number | undefined): { now: string; change: string } {
  const jog = row.jog;
  return {
    now: now === undefined ? '—' : formatValue(now, row.unit),
    change: jog && now !== undefined ? formatValue(now - jog.before, row.unit, true) : '—',
  };
}
