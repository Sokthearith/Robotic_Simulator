/**
 * Contract test, TypeScript side, for Phase 5's messages (P5-T1). The
 * examples in backend/tests/contract/ws_examples.p5.json extend
 * ws_examples.json; backend/tests/test_ws_contract.py checks both against the
 * pydantic models. Here they are typed literals: `tsc` checks them against
 * the message types, and the test checks that they equal the JSON. Together
 * with wsContract.test.ts, every message type has an example.
 */
import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import {
  CLIENT_MESSAGE_TYPES,
  SERVER_MESSAGE_TYPES,
  detailLines,
  isServerMessage,
  type ClientMessage,
  type ConfirmDetails,
  type ServerMessage,
} from '../../src/api/messages';

type Examples = { client: { type: string }[]; server: { type: string }[] };
const read = (name: string): Examples =>
  JSON.parse(readFileSync(new URL(`../../../backend/tests/contract/${name}`, import.meta.url), 'utf-8')) as Examples;
const json = read('ws_examples.p5.json');
const before = read('ws_examples.json');

const client: ClientMessage[] = [
  { v: 1, type: 'hw.telemetry_rate', id: 'c-40', device: 'dev1', hz: 200 },
  { v: 1, type: 'hw.gains', id: 'c-41', joint: 'shoulder', gains: { kp: 2.5, i_max: 0.4 } },
  { v: 1, type: 'hw.gains', id: 'c-42', joint: 'shoulder', gains: { kp: 40.0 }, confirm: true },
  { v: 1, type: 'hw.record.start', id: 'c-43', seconds: 10.0 },
  { v: 1, type: 'hw.record.start' },
  { v: 1, type: 'hw.record.stop', id: 'c-44' },
  { v: 1, type: 'hw.step', id: 'c-45', joint: 'shoulder', delta: 0.0872665 },
  { v: 1, type: 'analysis.filter', id: 'c-46', recording: 'r-3', joint: 'shoulder', field: 'vel', kind: 'low_pass', params: { cutoff_hz: 5.0, zero_phase: true } },
  { v: 1, type: 'analysis.filter', id: 'c-47', recording: 'r-3', joint: 'shoulder', field: 'pos', kind: 'kalman', params: { q: 50.0 } },
  { v: 1, type: 'analysis.sysid', id: 'c-48', recording: 'r-3', joint: 'shoulder', model: 'fopdt' },
];

const server: ServerMessage[] = [
  { v: 1, type: 'hw.device', re: 'c-49', device: 'dev2', status: 'connected', transport: { kind: 'serial', port: '/dev/ttyUSB1', baud: 921600 }, info: { device: 'ESP32-ODrive', board: 'esp32', fw: '0.5.0', protocol: 0, uid: 'A4CF87654321', channels: 1 }, capabilities: { watchdog_ms: 250, max_telemetry_hz: 200, features: ['set_zero', 'pid_tuning'], channels: [{ ch: 0, motor: ['odrive'], encoder: ['odrive'], control: ['position', 'velocity'], telemetry: ['pos', 'vel', 'cur'], max_rate_hz: 200, gains: ['pos_gain', 'vel_gain', 'vel_integrator_gain'] }] }, control: 'you', faults: [], telemetry: ['pos', 'vel', 'cur'], telemetry_hz: 200 },
  { v: 1, type: 'hw.gains', re: 'c-41', joint: 'shoulder', device: 'dev1', channel: 0, gains: { kp: 2.5, ki: 0.5, kd: 0.05, i_max: 0.4 } },
  { v: 1, type: 'error', re: 'c-42', code: 'CONFIRM_NEEDED', message: 'kp 40 is more than 10 times its current value (2.5), so nothing was sent', hint: 'Check the value, then send it again with confirm', details: { gains: { kp: { current: 2.5, requested: 40.0 } } } },
  { v: 1, type: 'error', re: 'c-45', code: 'NOT_AVAILABLE', message: "'hw.step' isn't available in this version yet" },
  { v: 1, type: 'hw.recording', re: 'c-43', recording: { id: 'r-3', joints: ['shoulder', 'elbow'], fields: ['pos', 'vel', 'err', 'out'], seconds: 0.0, frames: 0, recording: true, csv: '/api/recordings/r-3.csv' } },
  { v: 1, type: 'hw.recording', re: 'c-44', recording: { id: 'r-3', joints: ['shoulder', 'elbow'], fields: ['pos', 'vel', 'err', 'out'], seconds: 10.0, frames: 5000, recording: false, csv: '/api/recordings/r-3.csv' } },
  { v: 1, type: 'hw.step_result', re: 'c-45', joint: 'shoulder', recording: { id: 'r-4', joints: ['shoulder'], fields: ['pos', 'vel', 'err', 'out'], seconds: 0.62, frames: 310, recording: false, csv: '/api/recordings/r-4.csv' }, metrics: { initial: 0.0, target: 0.0872665, rise_time: 0.084, overshoot: 6.2, peak_time: 0.15, settling_time: 0.31, steady_state_error: 0.0004, band: 0.02 }, tracking: { rms: 0.0031, max_abs: 0.0112, mean_abs: 0.0022, samples: 310 }, series: [{ name: 'target', unit: 'rad', t: [0.0, 0.1, 0.2], y: [0.0, 0.0611, 0.0872665] }, { name: 'pos', unit: 'rad', t: [0.0, 0.1, 0.2], y: [0.0, 0.0587, 0.0901] }] },
  { v: 1, type: 'analysis.series', re: 'c-46', recording: 'r-3', joint: 'shoulder', field: 'vel', kind: 'low_pass', series: [{ name: 'vel (low-pass 5 Hz)', unit: 'rad/s', t: [0.0, 0.002, 0.004], y: [0.0, 0.011, 0.023] }] },
  { v: 1, type: 'analysis.model', re: 'c-48', recording: 'r-3', joint: 'shoulder', model: 'fopdt', params: { K: 1.92, tau: 0.041, theta: 0.006 }, units: { K: '(rad/s)/1', tau: 's', theta: 's' }, r2: 0.987, series: [{ name: 'vel', unit: 'rad/s', t: [0.0, 0.01, 0.02], y: [0.0, 0.8, 1.5] }, { name: 'model', unit: 'rad/s', t: [0.0, 0.01, 0.02], y: [0.0, 0.79, 1.52] }] },
];

describe('WebSocket contract, Phase 5', () => {
  it('the typed examples equal the shared JSON examples', () => {
    expect(json.client).toEqual(client);
    expect(json.server).toEqual(server);
  });

  it('with ws_examples.json (and ws_examples.p7.json, wsContract.p7.test.ts), every message type has an example', () => {
    const p7 = read('ws_examples.p7.json');
    const types = (side: 'client' | 'server') =>
      new Set([...before[side], ...json[side], ...p7[side]].map((m) => m.type));
    expect(types('client')).toEqual(new Set(CLIENT_MESSAGE_TYPES));
    expect(types('server')).toEqual(new Set(SERVER_MESSAGE_TYPES));
  });

  it('every server example passes the envelope check after a JSON round trip', () => {
    for (const msg of json.server) expect(isServerMessage(JSON.parse(JSON.stringify(msg)))).toBe(true);
  });

  it('CONFIRM_NEEDED details read as one line per gain held back', () => {
    const held: ConfirmDetails = {
      gains: { kp: { current: 2.5, requested: 40 }, i_max: { current: 0.1, requested: 2 }, kd: { current: null, requested: 0.05 } },
    };
    expect(detailLines(held)).toEqual(['kp: 2.5 → 40', 'i_max: 0.1 → 2', 'kd: unknown → 0.05']);
  });
});
