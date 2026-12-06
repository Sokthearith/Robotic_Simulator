import { describe, expect, it } from 'vitest';
import { fmtJoint, fmtM } from '../../src/ui/format';

describe('format', () => {
  it('signs angles but not strokes', () => {
    expect(fmtJoint(12.34, '°')).toBe('+12.3°');
    expect(fmtJoint(-4, '°')).toBe('-4.0°');
    expect(fmtJoint(150, 'mm')).toBe('150.0mm');
  });

  it('formats metres with a sign', () => {
    expect(fmtM(0.26)).toBe('+0.26 m');
    expect(fmtM(-0.5)).toBe('-0.50 m');
  });
});
