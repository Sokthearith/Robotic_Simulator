/**
 * Phase 8 S3: the steps before *Enable motors* in words (`ui/readiness.ts`),
 * shown in the Hardware place (all of them), the Lab and the top bar (the
 * next one). It adds no rule: when every step is done, `enableButtonView`
 * offers Enable motors unblocked.
 */
import { describe, expect, it } from 'vitest';
import type { HwDevice } from '../../src/api/messages';
import type { DeviceEntry, ShellState } from '../../src/app/hardware';
import { enableButtonView } from '../../src/app/motion';
import { readiness } from '../../src/ui/readiness';

function device(control: HwDevice['control'] = 'you', homing = true): HwDevice {
  return {
    v: 1,
    type: 'hw.device',
    device: 'dev1',
    status: 'connected',
    transport: { kind: 'loopback' },
    info: { device: 'bench', board: 'fake', fw: '0.1.0', protocol: 1, uid: 'x', channels: 2 },
    capabilities: { watchdog_ms: 250, max_telemetry_hz: 100, features: homing ? ['set_zero'] : [], channels: [] },
    control,
    faults: [],
    telemetry: ['pos'],
  } as HwDevice;
}

function entry(d: HwDevice, faults: DeviceEntry['faults'] = []): DeviceEntry {
  return { device: d, link: 'ok', rttMs: 1, faults };
}

const MAPPING = [
  { joint: 'shoulder', device: 'dev1', channel: 0, gear_ratio: 1, direction: 1 as const, zero_offset: 0 },
  { joint: 'elbow', device: 'dev1', channel: 1, gear_ratio: 1, direction: 1 as const, zero_offset: 0 },
];

function state(change: Partial<ShellState> = {}): ShellState {
  return {
    connection: 'open',
    mode: 'simulation',
    devices: [],
    mapping: [],
    busy: null,
    error: null,
    lastStop: null,
    motion: { enabled: false, speed: 0.25 },
    motionBusy: null,
    joints: ['shoulder', 'elbow'],
    stale: false,
    refusal: null,
    zeroed: [],
    ...change,
  };
}

const states = (s: ShellState) => Object.fromEntries(readiness(s).items.map((i) => [i.key, i.state]));

describe('readiness', () => {
  it('no device: connect first; the rest waits', () => {
    const r = readiness(state());
    expect(r.motors).toBe('off');
    expect(r.next).toMatchObject({ key: 'device', state: 'todo', action: 'connect' });
    expect(states(state())).toEqual({
      device: 'todo',
      mode: 'wait',
      mapped: 'wait',
      control: 'wait',
      faults: 'wait',
      zeros: 'wait',
    });
    expect(r.headline).toBe('Motors off · 6 steps before they can move');
  });

  it('says the backend is gone first', () => {
    const r = readiness(state({ connection: 'reconnecting' as ShellState['connection'] }));
    expect(r.items[0]).toMatchObject({ key: 'backend', state: 'todo' });
  });

  it('connected in simulation: switch to Hardware, map the joints', () => {
    const s = state({ devices: [entry(device())] });
    const r = readiness(s, () => 'bench');
    expect(r.items[0]!.text).toBe('Device connected: bench');
    expect(r.next).toMatchObject({ key: 'mode', action: 'hardware' });
    expect(r.items.find((i) => i.key === 'mapped')).toMatchObject({ state: 'todo', text: 'Map shoulder and elbow to a channel', action: 'map' });
  });

  it('mapped in hardware mode: the zeros are the last step, then Enable is offered unblocked', () => {
    const base = { devices: [entry(device())], mode: 'hardware' as const, mapping: MAPPING };
    const waiting = readiness(state(base));
    expect(waiting.next).toMatchObject({ key: 'zeros', text: 'Set zero on every joint (0 of 2 done)' });
    expect(enableButtonView(state(base)).blocked).toMatch(/Set zero/);

    const zeroed = state({ ...base, zeroed: MAPPING.map(({ joint, device: d, channel }) => ({ joint, device: d, channel })) });
    const ready = readiness(zeroed);
    expect(ready.motors).toBe('ready');
    expect(ready.next).toBeNull();
    expect(ready.items.every((i) => i.state === 'done')).toBe(true);
    expect(enableButtonView(zeroed)).toMatchObject({ shown: true, blocked: null });

    const on = readiness({ ...zeroed, motion: { enabled: true, speed: 0.5 } });
    expect(on).toMatchObject({ motors: 'on', headline: 'Motors on · speed 50 %' });
  });

  it('a device without Set zero needs none', () => {
    const s = state({ devices: [entry(device('you', false))], mode: 'hardware', mapping: MAPPING });
    expect(readiness(s).items.find((i) => i.key === 'zeros')).toMatchObject({ state: 'done' });
    expect(readiness(s).motors).toBe('ready');
  });

  it('another tab, or a latched fault, blocks: no button (the note and the banner have them)', () => {
    const other = readiness(state({ devices: [entry(device('other'))], mode: 'hardware', mapping: MAPPING }));
    expect(other.items.find((i) => i.key === 'control')).toMatchObject({ state: 'todo', action: null });
    const fault = readiness(
      state({
        devices: [entry(device(), [{ device: 'dev1', channel: 0, code: 'LIMIT', message: null }])],
        mode: 'hardware',
        mapping: MAPPING,
      }),
    );
    expect(fault.items.find((i) => i.key === 'faults')).toMatchObject({ state: 'todo', text: '1 fault latched: clear it in the red banner' });
  });
});
