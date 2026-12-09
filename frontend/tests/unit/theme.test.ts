/** Phase 8 S2: the starting theme (ui/theme.ts): ?theme= wins, then the remembered choice, else dark. */
import { describe, expect, it } from 'vitest';
import { startTheme } from '../../src/ui/theme';

describe('startTheme', () => {
  it('is dark by default and light when remembered', () => {
    expect(startTheme('', null)).toBe('dark');
    expect(startTheme('?robot=scara', 'light')).toBe('light');
    expect(startTheme('', 'dark')).toBe('dark');
    expect(startTheme('', 'purple')).toBe('dark');
  });

  it('lets ?theme= in the URL win over the remembered choice', () => {
    expect(startTheme('?theme=light', 'dark')).toBe('light');
    expect(startTheme('?robot=scara&theme=dark', 'light')).toBe('dark');
    expect(startTheme('?theme=sepia', 'light')).toBe('light');
  });
});
