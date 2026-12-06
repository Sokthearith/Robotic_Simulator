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
  isServerMessage,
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
];

describe('WebSocket contract', () => {
  it('the typed examples equal the shared JSON examples', () => {
    expect(json.client).toEqual(client);
    expect(json.server).toEqual(server);
  });

  it('every message type has an example', () => {
    expect(new Set(client.map((m) => m.type))).toEqual(new Set(CLIENT_MESSAGE_TYPES));
    expect(new Set(server.map((m) => m.type))).toEqual(new Set(SERVER_MESSAGE_TYPES));
  });

  it('every server example passes the envelope check after a JSON round trip', () => {
    for (const msg of json.server) expect(isServerMessage(JSON.parse(JSON.stringify(msg)))).toBe(true);
    for (const msg of json.client) expect(isServerMessage(msg)).toBe(false);
  });
});
