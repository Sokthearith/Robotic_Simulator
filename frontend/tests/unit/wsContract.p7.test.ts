/**
 * Contract test, TypeScript side, for Phase 7's messages (P7-T1). The
 * examples in backend/tests/contract/ws_examples.p7.json extend
 * ws_examples.json and ws_examples.p5.json; backend/tests/test_ws_contract.py
 * checks all three against the pydantic models. Here they are typed literals:
 * `tsc` checks them against the message types, and the test checks that they
 * equal the JSON. With wsContract.test.ts and wsContract.p5.test.ts, every
 * message type has an example.
 */
import { readFileSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import {
  CLIENT_MESSAGE_TYPES,
  SERVER_MESSAGE_TYPES,
  detailLines,
  isServerMessage,
  type ClientMessage,
  type ServerMessage,
} from '../../src/api/messages';

type Examples = { client: { type: string }[]; server: { type: string }[] };
const read = (name: string): Examples =>
  JSON.parse(readFileSync(new URL(`../../../backend/tests/contract/${name}`, import.meta.url), 'utf-8')) as Examples;
const json = read('ws_examples.p7.json');
const before = [read('ws_examples.json'), read('ws_examples.p5.json')];

const client: ClientMessage[] = [
  { v: 1, type: 'motion.plan', id: 'c-70', q: [0.5, -0.3, 0.2, 0.0], move: 'linear', speed: 0.5, profile: 'quintic' },
  { v: 1, type: 'motion.plan', id: 'c-71', q: [0.0, 0.0, 0.1, 0.0], start: [0.5, -0.3, 0.2, 0.0] },
  { v: 1, type: 'program.check', id: 'c-72', program: { schema: 'program/0.1', name: 'pick', robot: 'scara', joint_order: ['shoulder', 'elbow', 'z', 'wrist'], waypoints: [{ name: 'above', q: [0.5, -0.3, 0.05, 0.0] }, { q: [0.5, -0.3, 0.12, 0.0], move: 'linear', speed: 0.25, dwell: 0.5, profile: 'quintic' }] } },
  { v: 1, type: 'program.run', id: 'c-73', program: { schema: 'program/0.1', robot: 'scara', joint_order: ['shoulder', 'elbow', 'z', 'wrist'], ee: 'tcp', waypoints: [{ q: [0.5, -0.3, 0.05, 0.0] }] }, loop: true, playback: 0.5 },
  { v: 1, type: 'program.stop', id: 'c-74' },
  { v: 1, type: 'ik.jog', id: 'c-75', frame: 'tool', dxyz: [0.01, 0.0, 0.0], drpy: [0.0, 0.0, 0.0872665], ee: 'tcp' },
  { v: 1, type: 'ik.jog', id: 'c-76', dxyz: [0.0, 0.0, -0.005] },
  { v: 1, type: 'hw.enable', id: 'c-77', confirm_servos: { gripper: 0.7853982 } },
  { v: 1, type: 'hw.bench.confirm', id: 'c-78', on_bench: true, estop_in_reach: true },
  { v: 1, type: 'hw.pattern.start', id: 'c-79', joint: 'shoulder', kind: 'sine', amplitude: 0.1745329, period: 2.0, cycles: 5 },
  { v: 1, type: 'hw.pattern.stop', id: 'c-80' },
  { v: 1, type: 'hw.calib.wiring', id: 'c-81', joint: 'shoulder', seconds: 8.0 },
  { v: 1, type: 'hw.calib.direction', id: 'c-82', joint: 'shoulder' },
  { v: 1, type: 'hw.calib.direction', id: 'c-83', joint: 'shoulder', observed: 'reversed' },
  { v: 1, type: 'hw.calib.gear', id: 'c-84', joint: 'shoulder' },
  { v: 1, type: 'hw.calib.protractor', id: 'c-85', joint: 'elbow', move: 0.2617994 },
  { v: 1, type: 'hw.calib.protractor', id: 'c-86', joint: 'elbow', measured: 0.2530727 },
  { v: 1, type: 'hw.calib.zero', id: 'c-87', joint: 'elbow', value: 0.0 },
  { v: 1, type: 'hw.calib.mark_end', id: 'c-88', joint: 'shoulder', end: 'upper' },
  { v: 1, type: 'hw.calib.autotune', id: 'c-89', joint: 'shoulder', step: 0.0872665, overshoot: 10.0, max_runs: 6 },
  { v: 1, type: 'hw.calib.autotune', id: 'c-90', joint: 'shoulder', action: 'keep' },
  { v: 1, type: 'hw.calib.save', id: 'c-91', joints: ['shoulder', 'elbow'], profile: 'bench' },
  { v: 1, type: 'hw.gains.read', id: 'c-92', joint: 'shoulder' },
  { v: 1, type: 'hw.gains.save', id: 'c-93', joint: 'shoulder' },
  { v: 1, type: 'hw.telemetry_auto', id: 'c-94', device: 'dev1', on: true },
  { v: 1, type: 'analysis.encoders', id: 'c-95', recording: 'r-7', joint: 'shoulder' },
  { v: 1, type: 'analysis.filter', id: 'c-96', recording: 'r-7', joint: 'shoulder', field: 'pos2', kind: 'low_pass', params: { cutoff_hz: 10.0 } },
];

const server: ServerMessage[] = [
  { v: 1, type: 'motion.planned', re: 'c-70', ok: true, move: 'linear', profile: 'quintic', duration: 1.84, analysis: { duration: 1.84, path_length: 0.212, peak_tool_speed: 0.173, peak_joint_speeds: [0.61, 0.95, 0.04, 0.0], series: [{ name: 'shoulder', unit: 'rad', t: [0.0, 0.92, 1.84], y: [0.0, 0.25, 0.5] }, { name: 'shoulder speed', unit: 'rad/s', t: [0.0, 0.92, 1.84], y: [0.0, 0.61, 0.0] }, { name: 'tool speed', unit: 'm/s', t: [0.0, 0.92, 1.84], y: [0.0, 0.173, 0.0] }], csv: '/api/motion/last.csv' } },
  { v: 1, type: 'motion.planned', re: 'c-71', ok: false, move: 'linear', profile: 'trapezoid', duration: 0.0, reason: 'the line passes through a singularity (the arm stretched out) at 0.084 m', done: 0.084 },
  { v: 1, type: 'motion.planned', re: 'c-71', ok: true, move: 'joint', profile: 'trapezoid', duration: 1.2, collision: { pairs: [['upper_arm', 'floor']], t: 0.71 } },
  { v: 1, type: 'program.checked', re: 'c-72', ok: true, duration: 3.42, segments: [{ index: 0, move: 'joint', start: 0.0, duration: 1.31, dwell: 0.0 }, { index: 1, move: 'linear', start: 1.31, duration: 1.61, dwell: 0.5 }] },
  { v: 1, type: 'program.checked', re: 'c-72', ok: false, duration: 3.42, segments: [{ index: 0, move: 'joint', start: 0.0, duration: 1.31, dwell: 0.0 }, { index: 1, move: 'linear', start: 1.31, duration: 1.61, dwell: 0.5 }], collision: { pairs: [['forearm', 'base']], t: 2.05, segment: 1 } },
  { v: 1, type: 'program.checked', re: 'c-72', ok: false, duration: 0.0, segments: [], reason: 'waypoint 2 is out of reach', segment: 1 },
  { v: 1, type: 'program.progress', t: 1.5, segment: 1, duration: 3.42, cycle: 2 },
  { v: 1, type: 'program.done', reason: 'finished', t: 3.42, analysis: { duration: 3.42, path_length: 0.31, peak_tool_speed: 0.22, peak_joint_speeds: [0.8, 1.1, 0.05, 0.0], series: [] } },
  { v: 1, type: 'program.done', re: 'c-74', reason: 'stopped', t: 1.02, message: 'stopped by program.stop' },
  { v: 1, type: 'error', re: 'c-73', code: 'SIM_ONLY', message: 'programs play in the simulator only; on hardware, move to one target at a time', hint: 'Switch to Simulate to play the program' },
  { v: 1, type: 'error', re: 'c-73', code: 'COLLISION', message: 'the program collides at 2.05 s (waypoint 2): forearm and base', details: { pairs: [['forearm', 'base']], t: 2.05, segment: 1 } },
  { v: 1, type: 'error', re: 'c-77', code: 'CONFIRM_NEEDED', message: 'the servo joint gripper will jump to its park angle (45°) when the motors are enabled', hint: 'Check that nothing is in the way, then confirm', details: { servos: { gripper: 0.7853982 } } },
  { v: 1, type: 'error', re: 'c-79', code: 'BENCH_NOT_CONFIRMED', message: 'a test pattern needs the bench confirmation first', hint: 'Confirm that the motors are on the bench and the E-stop is in reach (hw.bench.confirm)' },
  { v: 1, type: 'error', re: 'c-70', code: 'NOT_AVAILABLE', message: '\'motion.plan\' isn\'t available in this version yet: it comes with P7-T3' },
  { v: 1, type: 'hw.motion', re: 'c-77', enabled: true, speed: 0.25, measured_only: ['wrist'] },
  { v: 1, type: 'hw.bench', re: 'c-78', confirmed: true },
  { v: 1, type: 'hw.bench', confirmed: false, reason: 'the device reconnected' },
  { v: 1, type: 'hw.pattern', re: 'c-79', joint: 'shoulder', kind: 'sine', running: true, recording: 'r-8' },
  { v: 1, type: 'hw.pattern', re: 'c-80', joint: 'shoulder', kind: 'sine', running: false, t: 4.2, cycles_done: 2, recording: 'r-8', reason: 'stopped' },
  { v: 1, type: 'hw.calib.progress', joint: 'shoulder', step: 'wiring', fraction: 0.4, message: 'Turn the joint by hand', data: { motor: true, joint: false } },
  { v: 1, type: 'hw.calib.result', re: 'c-81', joint: 'shoulder', step: 'wiring', ok: false, message: 'the joint encoder counts the other way from the motor encoder', findings: { motor: true, joint: true, opposite: true }, proposed: { encoder2_invert: true } },
  { v: 1, type: 'hw.calib.result', re: 'c-84', joint: 'shoulder', step: 'gear', ok: true, message: 'measured gear ratio 5.2 (the profile says 5)', findings: { configured: 5.0, measured: 5.2 }, proposed: { gear_ratio: 5.2 } },
  { v: 1, type: 'hw.calib.result', re: 'c-82', joint: 'elbow', step: 'direction', ok: false, message: 'the motor turns the wrong way; this is fixed in the sketch', findings: { motor: 'reversed' }, proposed: { direction: -1, regenerate_sketch: true } },
  { v: 1, type: 'hw.profile_saved', re: 'c-91', profile: 'bench', joints: ['shoulder', 'elbow'], saved: ['shoulder: gear ratio, gains, calibrated', 'elbow: direction, limits, calibrated'] },
  { v: 1, type: 'hw.gains', re: 'c-92', joint: 'shoulder', device: 'dev1', channel: 0, gains: { kp: 2.5, ki: 0.5, kd: 0.05 }, source: 'device' },
  { v: 1, type: 'hw.telemetry_budget', re: 'c-94', device: 'dev1', auto: true, hz: 200, load: 0.46, encoding: 'bin1' },
  { v: 1, type: 'hw.telemetry_budget', device: 'dev1', auto: false, hz: 500, load: 0.92, encoding: 'v0', dropped: 37, message: '37 frames were dropped: the link is too busy at 500 Hz' },
  { v: 1, type: 'analysis.encoder_compare', re: 'c-95', recording: 'r-7', joint: 'shoulder', delta: { mean: 0.0021, rms: 0.0068, max_abs: 0.0121 }, backlash: 0.012, drift: 0.0004, gear: { configured: 5.0, suggested: 5.2, error_pct: 4.0 }, series: [{ name: 'motor', unit: 'rad', t: [0.0, 0.5, 1.0], y: [0.0, 0.1, 0.2] }, { name: 'joint', unit: 'rad', t: [0.0, 0.5, 1.0], y: [0.0, 0.096, 0.192] }, { name: 'delta', unit: 'rad', t: [0.0, 0.5, 1.0], y: [0.0, 0.004, 0.008] }], xy: { x_name: 'joint', y_name: 'motor', unit: 'rad', x: [0.0, 0.096, 0.192], y: [0.0, 0.1, 0.2] } },
  { v: 1, type: 'hw.telemetry', device: 'dev1', t: 12.5, channels: [{ pos: 1.02, vel: 0.0, err: 0.001, pos2: 0.196 }] },
  { v: 1, type: 'hw.step_result', re: 'c-97', joint: 'shoulder', recording: { id: 'r-9', joints: ['shoulder'], fields: ['pos', 'vel', 'err', 'out', 'pos2'], seconds: 0.62, frames: 310, recording: false, csv: '/api/recordings/r-9.csv' }, metrics: { initial: 0.0, target: 0.0872665, rise_time: 0.084, overshoot: 14.0, peak_time: 0.15, settling_time: 0.42, steady_state_error: 0.0004, band: 0.02, iae: 0.0061 }, tracking: { rms: 0.0031, max_abs: 0.0112, mean_abs: 0.0022, samples: 310 }, series: [{ name: 'pos', unit: 'rad', t: [0.0, 0.1, 0.2], y: [0.0, 0.0587, 0.0901] }], hints: ['Overshoot is 14 %: lower kp a little, or raise kd'], gains: { kp: 8.0, ki: 0.5, kd: 0.05 } },
  { v: 1, type: 'hw.device', re: 'c-98', device: 'dev1', status: 'connected', transport: { kind: 'loopback', name: 'fake' }, info: { device: 'FakeDevice', board: 'fake', fw: '0.7.0', protocol: 0, uid: 'FAKE0001', channels: 1 }, capabilities: { watchdog_ms: 250, max_telemetry_hz: 500, features: ['set_zero', 'pid_tuning', 'dual_encoder', 'get_gains', 'test_move'], channels: [{ ch: 0, motor: ['stepper', 'rc_servo', 'none'], encoder: ['quadrature', 'step_count', 'commanded'], control: ['position', 'velocity'], telemetry: ['pos', 'vel', 'err', 'out', 'pos2'], max_rate_hz: 500, gains: ['kp', 'ki', 'kd', 'i_max'], encoder2: ['quadrature', 'as5047', 'as5600'] }] }, control: 'you', faults: [], telemetry: ['pos', 'vel', 'err', 'out', 'pos2'], telemetry_hz: 200 },
];

describe('WebSocket contract, Phase 7', () => {
  it('the typed examples equal the shared JSON examples', () => {
    expect(json.client).toEqual(client);
    expect(json.server).toEqual(server);
  });

  it('with ws_examples.json and ws_examples.p5.json, every message type has an example', () => {
    const types = (side: 'client' | 'server') =>
      new Set([...before.flatMap((b) => b[side]), ...json[side]].map((m) => m.type));
    expect(types('client')).toEqual(new Set(CLIENT_MESSAGE_TYPES));
    expect(types('server')).toEqual(new Set(SERVER_MESSAGE_TYPES));
  });

  it('every server example passes the envelope check after a JSON round trip', () => {
    for (const msg of json.server) expect(isServerMessage(JSON.parse(JSON.stringify(msg)))).toBe(true);
  });

  it('Phase 7 error details read as plain lines', () => {
    expect(detailLines({ pairs: [['forearm', 'base']], t: 2.05, segment: 1 })).toEqual([
      'forearm and base',
      't: 2.05',
      'segment: 1',
    ]);
    expect(detailLines({ servos: { gripper: 0.785 } })).toEqual(['servos: {"gripper":0.785}']);
  });
});
