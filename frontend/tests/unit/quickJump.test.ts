import { describe, expect, it } from 'vitest';
import { matchCommands } from '../../src/shell/quickJump';

const ALL = [
  { group: 'Go to', label: 'Simulate', words: 'move robot' },
  { group: 'Go to', label: 'Build › Diagram' },
  { group: 'Robot', label: 'Load SCARA' },
  { group: 'Action', label: 'Light / dark theme', words: 'colour' },
];

describe('matchCommands', () => {
  it('keeps everything for an empty query', () => {
    expect(matchCommands(ALL, '  ')).toHaveLength(4);
  });
  it('matches every word, in any order, ignoring case', () => {
    expect(matchCommands(ALL, 'diagram BUILD').map((c) => c.label)).toEqual(['Build › Diagram']);
  });
  it('searches the group and the extra words', () => {
    expect(matchCommands(ALL, 'colour').map((c) => c.label)).toEqual(['Light / dark theme']);
    expect(matchCommands(ALL, 'robot').map((c) => c.label)).toEqual(['Simulate', 'Load SCARA']);
  });
  it('returns nothing when a word matches nowhere', () => {
    expect(matchCommands(ALL, 'build zebra')).toEqual([]);
  });
});
