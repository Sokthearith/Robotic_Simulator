/** A connected device in words, its channel count, and the robot file's `hardware` block of a joint. */
import type { HwDevice } from '../../api/messages';
import { formatAddress } from './address';

/** A device's name for people: the board's own name, else its id. */
export function deviceName(device: HwDevice): string {
  return device.info?.device ?? device.device;
}

/** Where a device is connected, in words. */
export function deviceWhere(device: HwDevice): string {
  const t = device.transport;
  if (t['kind'] === 'serial') return `${String(t['port'])} · ${Number(t['baud']).toLocaleString('en')} baud`;
  if (t['kind'] === 'loopback') return 'Simulated, inside the backend';
  if (t['kind'] === 'tcp') return `Network · ${formatAddress({ host: String(t['host']), port: Number(t['port']) })}`;
  return String(t['kind'] ?? 'unknown link');
}

export function channelCount(device: HwDevice | null): number {
  return device?.info?.channels ?? device?.capabilities?.channels.length ?? 0;
}

/** The robot file's `hardware` block of a joint (SI), or null. */
export function robotFileMapping(hw: unknown): {
  channel: number;
  gear_ratio: number;
  direction: 1 | -1;
  zero_offset: number;
} | null {
  if (!hw || typeof hw !== 'object') return null;
  const h = hw as Record<string, unknown>;
  if (typeof h['channel'] !== 'number' || !Number.isInteger(h['channel'])) return null;
  return {
    channel: h['channel'],
    gear_ratio: typeof h['gear_ratio'] === 'number' && h['gear_ratio'] !== 0 ? h['gear_ratio'] : 1,
    direction: h['direction'] === -1 ? -1 : 1,
    zero_offset: typeof h['zero_offset'] === 'number' ? h['zero_offset'] : 0,
  };
}
