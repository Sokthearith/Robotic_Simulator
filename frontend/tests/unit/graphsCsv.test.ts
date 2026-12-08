/** P5-T7: Export CSV of the visible window, ADR-0012 columns, exact text. */
import { describe, expect, it } from 'vitest';
import type { JointMapping } from '../../src/api/messages';
import { buildCsv, CSV_COLUMNS, csvFileName, csvNumber, csvText } from '../../src/ui/graphs/csv';
import { emptySeries, type Series } from '../../src/ui/graphs/ring';

const NaN_ = Number.NaN;

function series(rows: [t: number, pos: number, vel: number, cur: number, err: number, out: number][]): Series {
  const s = emptySeries();
  for (const [t, pos, vel, cur, err, out] of rows) {
    s.t.push(t);
    s.pos.push(pos);
    s.vel.push(vel);
    s.cur.push(cur);
    s.err.push(err);
    s.out.push(out);
    s.target.push(pos + err);
  }
  return s;
}

const SHOULDER: JointMapping = {
  joint: 'shoulder',
  device: 'dev1',
  channel: 0,
  gear_ratio: 1,
  direction: 1,
  zero_offset: 0,
};
const ELBOW: JointMapping = {
  joint: 'elbow',
  device: 'dev2',
  channel: 1,
  gear_ratio: 2,
  direction: -1,
  zero_offset: 0.5,
};

describe('buildCsv', () => {
  it('the ADR-0012 columns', () => {
    expect(CSV_COLUMNS.join(',')).toBe('t,joint,channel,pos,vel,cur,err,out,target');
  });

  it('writes the header and rows exactly; empty cells for fields not streamed', () => {
    const csv = buildCsv(
      [
        {
          mapping: SHOULDER,
          fields: ['pos', 'vel', 'err', 'out'], // no cur
          series: series([
            [1, 0.25, 0.5, NaN_, 0.125, -0.5],
            [1.02, 0.3, 0.5, NaN_, 0.1, 0.25],
          ]),
        },
        {
          mapping: ELBOW,
          fields: ['pos', 'cur'], // no err: no target
          series: series([
            [1.01, -0.1, NaN_, 1.5, NaN_, NaN_],
            [1.02, -0.2, NaN_, 1.25, NaN_, NaN_],
          ]),
        },
      ],
      {
        from: 1,
        to: 1.02,
        devices: [{ device: 'dev1', fw: '0.5.0', hz: 50 }, { device: 'dev2' }],
        exportedAt: '2026-12-08T10:15:30.123Z',
      },
    );
    expect(csv.rows).toBe(4);
    expect(csv.text).toBe(
      [
        '# Robotic Simulator telemetry: the live view exported from the browser (at most 100 frames/s per device)',
        '# exported: 2026-12-08T10:15:30.123Z',
        '# window: 1 s to 1.02 s (device clock)',
        "# t is each device's own clock: rows of different devices are not on one time base",
        '# device dev1: fw 0.5.0, 50 Hz',
        '# device dev2',
        '# joint shoulder: dev1 channel 0, gear_ratio 1, direction 1, zero_offset 0; streams pos vel err out',
        '# joint elbow: dev2 channel 1, gear_ratio 2, direction -1, zero_offset 0.5; streams pos cur',
        '# units: t s; pos, err, target rad or m (joint side); vel rad/s or m/s; cur A; out as the device sends it',
        't,joint,channel,pos,vel,cur,err,out,target',
        '1,shoulder,0,0.25,0.5,,0.125,-0.5,0.375',
        '1.01,elbow,1,-0.1,,1.5,,,',
        '1.02,shoulder,0,0.3,0.5,,0.1,0.25,0.4',
        '1.02,elbow,1,-0.2,,1.25,,,',
        '',
      ].join('\n'),
    );
  });

  it('keeps only the window from ≤ t ≤ to', () => {
    const s = series([
      [0.9, 1, 0, 0, 0, 0],
      [1, 2, 0, 0, 0, 0],
      [1.1, 3, 0, 0, 0, 0],
    ]);
    const csv = buildCsv([{ mapping: SHOULDER, fields: ['pos'], series: s }], {
      from: 1,
      to: 1,
      devices: [],
      exportedAt: 'x',
    });
    expect(csv.rows).toBe(1);
    expect(csv.text.trimEnd().split('\n').at(-1)).toBe('1,shoulder,0,2,,,,,');
  });

  it('a value the device streams but that is missing in a frame is an empty cell', () => {
    const csv = buildCsv([{ mapping: SHOULDER, fields: ['pos', 'err'], series: series([[2, NaN_, 0, 0, 0.1, 0]]) }], {
      from: 0,
      to: 10,
      devices: [],
      exportedAt: 'x',
    });
    expect(csv.text.trimEnd().split('\n').at(-1)).toBe('2,shoulder,0,,,,0.1,,');
  });

  it('no line breaks leak into the # header', () => {
    const csv = buildCsv([], { from: 0, to: 1, devices: [{ device: 'a\nb' }], exportedAt: 'x\ry' });
    expect(csv.rows).toBe(0);
    for (const line of csv.text.trimEnd().split('\n').slice(0, -1)) expect(line.startsWith('#')).toBe(true);
  });
});

describe('cells and file name', () => {
  it('numbers: shortest exact form, empty when missing', () => {
    expect(csvNumber(0.1 + 0.2)).toBe('0.30000000000000004');
    expect(csvNumber(-0)).toBe('0');
    expect(csvNumber(1e-9)).toBe('1e-9');
    expect(csvNumber(NaN_)).toBe('');
    expect(csvNumber(Number.POSITIVE_INFINITY)).toBe('');
  });

  it('text is quoted only when needed', () => {
    expect(csvText('shoulder')).toBe('shoulder');
    expect(csvText('a,b')).toBe('"a,b"');
    expect(csvText('say "hi"')).toBe('"say ""hi"""');
  });

  it('file name from the export time', () => {
    expect(csvFileName('2026-12-08T10:15:30.123Z')).toBe('telemetry-2026-12-08T10-15-30.csv');
  });
});
