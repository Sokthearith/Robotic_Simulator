/**
 * Contract test, TypeScript side. The examples in
 * backend/tests/contract/ws_examples.json are checked against the pydantic
 * models by backend/tests/test_ws_contract.py. Here the same examples are
 * written out as typed literals: `tsc` checks them against the message types
 * (missing, extra or mistyped fields fail `npm run typecheck`), and the test
 * checks that they equal the JSON. Together: every message type round-trips
 * through both sides.
 */
import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import {
  CLIENT_MESSAGE_TYPES,
  SERVER_MESSAGE_TYPES,
  detailLines,
  isServerMessage,
  type CollisionDetails,
  type ClientMessage,
  type ServerMessage,
} from '../../src/api/messages';

const json = JSON.parse(
  readFileSync(new URL('../../../backend/tests/contract/ws_examples.json', import.meta.url), 'utf-8'),
) as { client: unknown[]; server: unknown[] };

const client: ClientMessage[] = [
  { v: 1, type: 'session.hello', id: 'c-1', client: 'web', version: '0.1.0' },
  { v: 1, type: 'session.load_robot', id: 'c-2', name: 'two_link_arm' },
  { v: 1, type: 'session.set_mode', id: 'c-3', mode: 'simulation' },
  { v: 1, type: 'joints.command', q: [0.41, -1.02] },
  { v: 1, type: 'joints.home' },
  { v: 1, type: 'ik.solve', id: 'c-7', ee: 'tip', target: { xyz: [0.3, 0.2, 0.15] }, apply: true },
  { v: 1, type: 'ik.solve', id: 'c-8', target: { xyz: [0.3, 0.2, 0.15], rpy: [0.0, 3.14159, 0.0] }, apply: false },
  { v: 1, type: 'fk.compute', id: 'c-9', q: [0.0, 0.785398] },
  { v: 1, type: 'hw.ports.list', id: 'c-10' },
  { v: 1, type: 'hw.connect', id: 'c-11', transport: 'serial', port: '/dev/ttyUSB0', baud: 921600 },
  { v: 1, type: 'hw.connect', id: 'c-12', transport: 'fake', channels: 2 },
  { v: 1, type: 'hw.connect', id: 'c-26', transport: 'tcp', host: '192.168.1.40', port: 5757 },
  { v: 1, type: 'hw.disconnect', id: 'c-13', device: 'dev1' },
  { v: 1, type: 'hw.map', id: 'c-14', joint: 'shoulder', device: 'dev1', channel: 0, gear_ratio: 5.18, direction: -1, zero_offset: 0.218166 },
  { v: 1, type: 'hw.map', id: 'c-15', joint: 'elbow' },
  { v: 1, type: 'hw.enable', id: 'c-16' },
  { v: 1, type: 'hw.disable' },
  { v: 1, type: 'hw.stop', id: 'c-18' },
  { v: 1, type: 'hw.stop', device: 'dev1' },
  { v: 1, type: 'hw.clear_fault', id: 'c-20', device: 'dev1', channel: 0 },
  { v: 1, type: 'hw.jog', id: 'c-21', joint: 'shoulder', delta: 0.0872665 },
  { v: 1, type: 'hw.speed', id: 'c-22', fraction: 0.5 },
  { v: 1, type: 'hw.set_zero', id: 'c-23', joint: 'shoulder', value: 0.0 },
  { v: 1, type: 'hw.set_zero', joint: 'elbow' },
];

const server: ServerMessage[] = [
  { v: 1, type: 'session.welcome', re: 'c-1', session_id: '5f0c9a3e2b7d4e1fa6c8b0d2e4f6a8c0', api_versions: [1] },
  { v: 1, type: 'session.robot_loaded', re: 'c-2', name: 'two_link_arm', joint_order: ['shoulder', 'elbow'], home: [0.0, 0.785398], end_effectors: ['tip'] },
  { v: 1, type: 'session.mode', re: 'c-3', mode: 'simulation' },
  { v: 1, type: 'state', t: 12.345, mode: 'simulation', source: 'simulated', q: [0.41, -1.02], qd: [0.5, -1.2], q_cmd: [0.6, -1.4], ee: { tip: [0.3, 0.2, 0.15] } },
  { v: 1, type: 'state', t: 13.0, mode: 'simulation', source: 'simulated', q: [0.6, -1.4], qd: [0.0, 0.0], q_cmd: [0.6, -1.4], ee: { tip: [0.31, 0.18, 0.15] }, collision: { ok: false, pairs: [['base', 'fore_link']] } },
  { v: 1, type: 'ik.result', re: 'c-7', ok: true, ee: 'tip', q: [0.41, -1.02], requested: [0.3, 0.2, 0.15], target: [0.3, 0.2, 0.15], clamped: false, error_m: 0.00002, tilt_rad: 0.0, iterations: 7, solver: 'dls', ms: 2.1 },
  { v: 1, type: 'fk.result', re: 'c-9', links: { base: [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1] }, ee: { tip: [1, 0, 0, 0.4268, 0, 1, 0, 0.1768, 0, 0, 1, 0.15, 0, 0, 0, 1] } },
  { v: 1, type: 'error', re: 'c-2', code: 'ROBOT_NOT_FOUND', message: "no robot named 'scra' (did you mean 'scara'?)", hint: 'Robot files live in robots/<name>.yaml', details: ['articulated', 'scara', 'two_link_arm'] },
  { v: 1, type: 'error', code: 'BAD_MESSAGE', message: 'invalid JSON: Expecting value: line 1 column 1 (char 0)' },
  { v: 1, type: 'hw.ports', re: 'c-10', ports: [{ port: '/dev/ttyUSB0', description: 'CP2102 USB to UART Bridge Controller', vid_pid: '10C4:EA60', manufacturer: 'Silicon Labs', serial_number: '0001', hint: 'ESP32 dev board (CP210x)' }, { port: '/dev/ttyS0', description: '/dev/ttyS0' }] },
  { v: 1, type: 'hw.device', re: 'c-11', device: 'dev1', status: 'connected', transport: { kind: 'serial', port: '/dev/ttyUSB0', baud: 921600 }, info: { device: 'ESP32-StepperPCB', board: 'esp32', fw: '0.3.1', protocol: 0, uid: 'A4CF12345678', channels: 2 }, capabilities: { watchdog_ms: 250, max_telemetry_hz: 500, features: ['set_zero'], channels: [{ ch: 0, motor: ['stepper_closed_loop'], encoder: ['quadrature', 'as5047_spi'], control: ['position', 'velocity'], telemetry: ['pos', 'vel', 'err', 'out'], max_rate_hz: 1000 }, { ch: 1, motor: ['stepper_closed_loop'], encoder: ['quadrature', 'as5047_spi'], control: ['position', 'velocity'], telemetry: ['pos', 'vel', 'err', 'out'], max_rate_hz: 1000 }] }, control: 'you', faults: [{ channel: 0, code: 'WATCHDOG' }], telemetry: ['pos', 'vel', 'err', 'out'] },
  { v: 1, type: 'hw.device', device: 'dev1', status: 'disconnected', transport: { kind: 'serial', port: '/dev/ttyUSB0', baud: 921600 }, control: 'other', faults: [{ code: 'ESTOP' }], telemetry: [], reason: 'the link was lost (unplugged?)' },
  { v: 1, type: 'hw.mapping', re: 'c-14', joints: [{ joint: 'shoulder', device: 'dev1', channel: 0, gear_ratio: 5.18, direction: -1, zero_offset: 0.218166 }] },
  { v: 1, type: 'hw.stopped', re: 'c-18', devices: ['dev1'] },
  { v: 1, type: 'hw.status', device: 'dev1', link: 'ok', rtt_ms: 3.8 },
  { v: 1, type: 'hw.status', device: 'dev1', link: 'lost' },
  { v: 1, type: 'hw.fault', device: 'dev1', channel: 0, code: 'FOLLOWING_ERROR', message: "the motor isn't following its target (stall or collision?)" },
  { v: 1, type: 'hw.fault', device: 'dev1', code: 'ESTOP', message: 'E-stop input active' },
  { v: 1, type: 'hw.telemetry', device: 'dev1', t: 12.5, channels: [{ pos: 0.41, vel: 0.0, err: 0.0012, out: 0.03 }, { pos: -1.02, vel: 0.12 }] },
  { v: 1, type: 'error', re: 'c-26', code: 'HW_BUSY', message: '192.168.1.40:5757: another computer is connected to this device' },
  { v: 1, type: 'error', re: 'c-13', code: 'HW_BUSY', message: "device 'dev1' is controlled from another window or tab. You can watch it and press STOP here." },
  { v: 1, type: 'hw.motion', re: 'c-16', enabled: true, speed: 0.25 },
  { v: 1, type: 'hw.motion', enabled: false, speed: 0.5 },
  { v: 1, type: 'hw.zeroed', re: 'c-23', joint: 'shoulder', device: 'dev1', channel: 0, value: 0.0, actuator: -1.1301 },
  { v: 1, type: 'state', re: 'c-21', t: 20.5, mode: 'hardware', source: 'hardware', q: [0.0869, 0.785398], qd: [0.21, 0.0], q_cmd: [0.0872665, 0.785398], ee: { tip: [0.4251, 0.2104, 0.15] }, collision: { ok: true, pairs: [] }, enabled: true, speed: 0.25, stale: false },
  { v: 1, type: 'error', re: 'c-24', code: 'OUT_OF_LIMITS', message: 'refused: the target is outside the joint limits, so nothing was sent', hint: 'Choose a target inside the limits', details: ['shoulder: 3 is outside [-2.61799, 2.61799] rad'] },
  { v: 1, type: 'error', re: 'c-25', code: 'COLLISION', message: 'refused: the robot would collide at the target, so nothing was sent', hint: 'Choose a target where the robot clears itself and the floor', details: ['upper_arm and floor'] },
  { v: 1, type: 'error', re: 'c-16', code: 'HW_NOT_READY', message: 'every moving joint must be mapped to a channel before enabling; unmapped: elbow', hint: 'Map them in the connect wizard (hw.map)', details: ['elbow'] },
  { v: 1, type: 'error', re: 'c-27', code: 'COLLISION', message: 'refused: the robot would collide 42% of the way to the target, so nothing was sent', hint: 'Go around in smaller moves, or choose another target', details: { pairs: [['upper_arm', 'floor']], at: 0.42 } },
  { v: 1, type: 'error', re: 'c-23', code: 'NOT_SUPPORTED', message: "device 'dev1' can't set a zero: set_zero isn't in its features (pid_tuning)", hint: "Give the joint's zero in the mapping instead (hw.map zero_offset)", details: ['pid_tuning'] },
  { v: 1, type: 'error', re: 'c-14', code: 'NOT_SUPPORTED', message: "the hardware profile asks for something the device doesn't have: channel 1 of 'dev1' has no encoder type 'as5047_spi' (it supports: quadrature)", hint: 'Change the motor or encoder type in the profile to one the device lists, or use another channel', details: ["channel 1 of 'dev1' has no encoder type 'as5047_spi' (it supports: quadrature)"] },
];

describe('WebSocket contract', () => {
  it('the typed examples equal the shared JSON examples', () => {
    expect(json.client).toEqual(client);
    expect(json.server).toEqual(server);
  });

  it('every example is a known message type (all types: wsContract.p5.test.ts)', () => {
    for (const m of client) expect(CLIENT_MESSAGE_TYPES).toContain(m.type);
    for (const m of server) expect(SERVER_MESSAGE_TYPES).toContain(m.type);
  });

  it('every server example passes the envelope check after a JSON round trip', () => {
    for (const msg of json.server) expect(isServerMessage(JSON.parse(JSON.stringify(msg)))).toBe(true);
    for (const msg of json.client) expect(isServerMessage(msg)).toBe(false);
  });

  it('error details read as plain lines, a list or a structure', () => {
    const onTheWay: CollisionDetails = { pairs: [['upper_arm', 'floor'], ['base', 'fore_link']], at: 0.123456 };
    expect(detailLines(onTheWay)).toEqual(['upper_arm and floor', 'base and fore_link', 'at 0.1235']);
    expect(detailLines(['elbow'])).toEqual(['elbow']);
    expect(detailLines(undefined)).toEqual([]);
    expect(detailLines({ channel: 1, why: 'no position control' })).toEqual(['channel: 1', 'why: no position control']);
  });
});
