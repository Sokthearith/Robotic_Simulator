import { describe, expect, it } from 'vitest';
import {
  cellValue,
  deg,
  displayText,
  formatNumber,
  fromDisplay,
  mm,
  parseQuantity,
  toDisplay,
} from '../../src/editor/table/units';

describe('robot-file quantities in the editor table', () => {
  it('reads bare SI numbers and unit strings, as the loader does', () => {
    expect(parseQuantity(0.15, 'length')).toBe(0.15);
    expect(parseQuantity('150mm', 'length')).toBeCloseTo(0.15, 12);
    expect(parseQuantity(' 15 cm ', 'length')).toBeCloseTo(0.15, 12);
    expect(parseQuantity('0.15', 'length')).toBe(0.15);
    expect(parseQuantity('90deg', 'angle')).toBeCloseTo(Math.PI / 2, 12);
    expect(parseQuantity('1.5rad', 'angle')).toBe(1.5);
    expect(parseQuantity('-1e-3m', 'length')).toBe(-0.001);
  });

  it('refuses what is not a quantity of that kind', () => {
    expect(parseQuantity('90deg', 'length')).toBeNull();
    expect(parseQuantity('150mm', 'angle')).toBeNull();
    expect(parseQuantity('abc', 'length')).toBeNull();
    expect(parseQuantity(null, 'length')).toBeNull();
    expect(parseQuantity(true, 'length')).toBeNull();
    expect(parseQuantity(Infinity, 'length')).toBeNull();
  });

  it('shows lengths in mm and angles in degrees, rounded for a cell', () => {
    expect(displayText(0.15, 'length')).toBe('150');
    expect(displayText('90deg', 'angle')).toBe('90');
    expect(displayText(Math.PI / 2, 'angle')).toBe('90');
    expect(displayText(-0.0000001, 'length')).toBe('0');
    expect(displayText(1, 'angle')).toBe('57.296');
    expect(displayText('junk', 'angle')).toBe('');
    expect(toDisplay(0.25, 'length')).toBeCloseTo(250, 12);
    expect(fromDisplay(180, 'angle')).toBeCloseTo(Math.PI, 12);
  });

  it('writes what the user typed as a human string in the cell unit, or keeps their unit', () => {
    expect(cellValue('90', 'angle')).toBe('90deg');
    expect(cellValue(' -12.5 ', 'length')).toBe('-12.5mm');
    expect(cellValue('1.57rad', 'angle')).toBe('1.57rad');
    expect(cellValue('0.2m', 'length')).toBe('0.2m');
    expect(cellValue('0.2m', 'angle')).toBeNull();
    expect(cellValue('', 'angle')).toBeNull();
    expect(cellValue('1,5', 'length')).toBeNull();
  });

  it('formats numbers without noise', () => {
    expect(formatNumber(1.23456)).toBe('1.235');
    expect(formatNumber(-0)).toBe('0');
    expect(formatNumber(100)).toBe('100');
    expect(mm(150)).toBe('150mm');
    expect(deg(-90)).toBe('-90deg');
  });
});
