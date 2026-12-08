/**
 * Phase 7 (area E): the hardware setup's architecture → motor kind → driver
 * model choices, and the `hardware-profile/0.2` fields they write
 * (`src/editor/hardware/model.ts`). The catalog is the one the backend serves
 * (`backend/tests/data/sketch/frontend_catalog.json`, kept in step by
 * `backend/tests/test_wiring.py`).
 */
import { readFileSync, readdirSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import type { PinProblem } from '../../src/api/messages';
import type { HardwareCatalogV2Json } from '../../src/api/rest';
import {
  buildProfile,
  channelExtras,
  defaultModel,
  initialState,
  jointPinRoles,
  kindChoices,
  modelChoices,
  needsLevelShifter,
  pairReason,
  routeProblem,
  setBoardId,
  setCanBackend,
  setJointArch,
  setJointBoard,
  setJointDriver,
  setJointKind,
  setJointModel,
  updateBoard,
  updateJoint,
  voltsText,
  type JointInfo,
  type SetupState,
} from '../../src/editor/hardware/model';

const repo = new URL('../../../', import.meta.url);
const data = (file: string): unknown => JSON.parse(readFileSync(new URL(`backend/tests/data/sketch/${file}`, repo), 'utf-8'));
const CATALOG = data('frontend_catalog.json') as HardwareCatalogV2Json;
const BENCH = data('owner_bench.json');
const NONE = new Map();
const TWO_LINK: JointInfo[] = [
  { name: 'shoulder', type: 'revolute', hardware: null },
  { name: 'elbow', type: 'revolute', hardware: null },
];

const joint = (s: SetupState, name = 'shoulder') => s.joints.find((j) => j.joint === name)!;
const channel = (s: SetupState): Record<string, unknown> => {
  const devices = buildProfile(CATALOG, s).profile['devices'] as { channels: Record<string, unknown>[] }[];
  return devices[0]!.channels[0]!;
};

/** A fresh two-joint setup on the catalog's first board, the elbow unwired. */
function fresh(): SetupState {
  let s = initialState(CATALOG, 'two_link_arm', TWO_LINK);
  s = setJointBoard(CATALOG, s, 'elbow', null, NONE);
  return s;
}

/** The owner's bench, picked as a user would (as in hwsetupModel.test.ts), on the Phase 7 catalog. */
function ownerBench(): SetupState {
  let s = initialState(CATALOG, 'two_link_arm', TWO_LINK);
  const key = s.boards[0]!.key;
  s = setBoardId(CATALOG, s, key, 'firebeetle2_esp32e');
  s = setCanBackend(CATALOG, s, key, 'mcp2515');
  const b = s.boards[0]!;
  s = updateBoard(s, key, {
    name: 'bench',
    transport: { type: 'serial', port: 'auto', vidPid: '1A86:7523', baud: '921600' },
    can: { ...b.can, bitrate: 250000, crystal: 8000000, transceiver: 'MCP2515' },
  });
  s = setJointDriver(CATALOG, s, 'shoulder', 'odrive_can', NONE);
  s = updateJoint(s, 'shoulder', { motor: { node_id: '2' }, gear: '100' });
  s = setJointBoard(CATALOG, s, 'elbow', null, NONE);
  return s;
}

describe('the catalog table', () => {
  it('blocks a pair with the reason the backend gives, and allows the rest', () => {
    for (const pair of CATALOG.pairs!) expect(pairReason(CATALOG, pair.architecture, pair.motor_kind)).toBe(pair.reason);
    expect(CATALOG.pairs!.some((p) => p.reason === null)).toBe(true);
    expect(CATALOG.pairs!.some((p) => p.reason !== null)).toBe(true);
  });

  it('greys out a motor kind the architecture cannot drive, and offers models only for the rest', () => {
    for (const arch of CATALOG.architectures!) {
      if (arch.motor === 'none') continue;
      for (const { kind, reason } of kindChoices(CATALOG, arch.id, null)) {
        const models = modelChoices(CATALOG, arch.id, kind.id, null);
        if (reason === null) expect(models.length).toBeGreaterThan(0);
        if (pairReason(CATALOG, arch.id, kind.id) !== null) expect(models).toEqual([]);
      }
    }
  });

  it("gives every firmware driver one default model", () => {
    for (const driver of CATALOG.drivers) expect(defaultModel(CATALOG, driver.id)?.firmware).toBe(driver.id);
  });

  it('says a voltage range in words', () => {
    expect(voltsText({ min: 8, max: 35 })).toBe('8 to 35 V');
    expect(voltsText({ min: null, max: 46 })).toBe('up to 46 V');
    expect(voltsText(null)).toBe('see the datasheet');
  });
});

describe('choosing a driver model', () => {
  it('starts on the first firmware driver with its default model, which writes nothing new', () => {
    const s = fresh();
    const j = joint(s);
    expect(defaultModel(CATALOG, j.driver)?.id).toBe(j.model);
    expect(channelExtras(CATALOG, j, s.boards[0]!.boardId)).toEqual({});
    expect(buildProfile(CATALOG, s).profile['schema']).toBe('hardware-profile/0.1');
  });

  it("keeps the owner's bench byte for byte the Phase 6 golden profile", () => {
    expect(buildProfile(CATALOG, ownerBench()).profile).toEqual(BENCH);
  });

  it('switches the firmware driver to the one the model runs on, and writes driver_model and supply_v', () => {
    let s = setJointModel(CATALOG, fresh(), 'shoulder', 'tmc2209', NONE);
    expect(joint(s)).toMatchObject({ model: 'tmc2209', driver: 'step_dir', kind: 'stepper' });
    s = updateJoint(s, 'shoulder', { supply: '24' });
    const { profile } = buildProfile(CATALOG, s);
    expect(profile['schema']).toBe('hardware-profile/0.2');
    expect(channel(s)).toMatchObject({ driver_model: 'tmc2209', supply_v: 24 });
    expect(jointPinRoles(CATALOG, joint(s)).map((r) => r.role)).toEqual(expect.arrayContaining(['step', 'dir']));
  });

  it('goes back to the default model when the firmware driver changes', () => {
    let s = setJointModel(CATALOG, fresh(), 'shoulder', 'tmc2209', NONE);
    s = setJointDriver(CATALOG, s, 'shoulder', 'pwm_hbridge', NONE);
    expect(joint(s).model).toBe(defaultModel(CATALOG, 'pwm_hbridge')!.id);
    expect(channel(s)['driver_model']).toBeUndefined();
  });

  it('picks a possible motor kind and a model when the architecture changes', () => {
    for (const arch of CATALOG.architectures!) {
      const s = setJointArch(CATALOG, fresh(), 'shoulder', arch.id, NONE);
      const j = joint(s);
      expect(j.arch).toBe(arch.id);
      if (arch.motor === 'none') expect(j.kind).toBe('');
      else expect(pairReason(CATALOG, arch.id, j.kind)).toBeNull();
      expect(j.model).not.toBe('');
    }
  });

  it('offers a planned model, named as planned, without changing the firmware driver', () => {
    const planned = CATALOG.models!.find((m) => m.firmware === null)!;
    expect(planned.planned).toBeTruthy();
    const before = joint(fresh()).driver;
    const s = setJointModel(CATALOG, fresh(), 'shoulder', planned.id, NONE);
    expect(joint(s)).toMatchObject({ model: planned.id, driver: before });
    expect(channel(s)['driver_model']).toBe(planned.id);
  });

  it('writes an RC servo block from its pulse range, travel and park angle', () => {
    const servo = CATALOG.models!.find((m) => m.id === 'servo_sg90')!;
    let s = setJointKind(CATALOG, setJointArch(CATALOG, fresh(), 'shoulder', servo.architecture, NONE), 'shoulder', 'rc_servo', NONE);
    s = setJointModel(CATALOG, s, 'shoulder', 'servo_sg90', NONE);
    expect(joint(s).servo).toMatchObject({ minUs: String(servo.servo!.min_us), maxUs: String(servo.servo!.max_us) });
    s = updateJoint(s, 'shoulder', { servo: { ...joint(s).servo, parkDeg: '45' } });
    expect(channel(s)['servo']).toEqual({ min_us: servo.servo!.min_us, max_us: servo.servo!.max_us, range: `${servo.servo!.range_deg}deg`, park: '45deg' });
  });
});

describe('the level shifter', () => {
  it('is asked for a 5 V-logic driver on a 3.3 V board, not on a 5 V one, and written only then', () => {
    const fiveVolt = CATALOG.models!.find((m) => (m.logic?.input_high_min ?? 0) > 3.3 * 0.9 && m.firmware !== null)!;
    const board3 = CATALOG.boards.find((b) => (b.logic_v ?? 3.3) === 3.3)!;
    const board5 = CATALOG.boards.find((b) => b.logic_v === 5)!;
    expect(needsLevelShifter(CATALOG, fiveVolt, board3.id)).toBe(true);
    expect(needsLevelShifter(CATALOG, fiveVolt, board5.id)).toBe(false);
    let s = setJointModel(CATALOG, fresh(), 'shoulder', fiveVolt.id, NONE);
    expect(channel(s)['level_shifter']).toBeUndefined();
    s = updateJoint(s, 'shoulder', { levelShifter: true });
    expect(channel(s)['level_shifter']).toBe(true);
  });
});

describe("the backend's problems on Phase 7 fields", () => {
  it('land on the field they are about', () => {
    const index = { devices: ['b1'], channels: [['shoulder']] };
    const at = (path: string) => routeProblem({ path, level: 'error', pin: null, message: '' } satisfies PinProblem, index);
    expect(at('devices[0].channels[0].driver_model')).toEqual({ scope: 'joint', joint: 'shoulder', field: 'model' });
    expect(at('devices[0].channels[0].supply_v')).toEqual({ scope: 'joint', joint: 'shoulder', field: 'supply' });
    expect(at('devices[0].channels[0].level_shifter')).toEqual({ scope: 'joint', joint: 'shoulder', field: 'shifter' });
    expect(at('devices[0].channels[0].servo.min_us')).toEqual({ scope: 'joint', joint: 'shoulder', field: 'servo.min_us' });
    // The joint encoder has no field of its own yet: its problems go by the encoder.
    expect(at('devices[0].channels[0].encoder2.type')).toEqual({ scope: 'joint', joint: 'shoulder', field: 'encoder' });
  });
});

describe('the UI code', () => {
  it('names no driver model or architecture: it renders the catalog', () => {
    const dir = new URL('../../src/editor/hardware/', import.meta.url);
    const words = [...CATALOG.models!.map((m) => m.id), ...CATALOG.architectures!.map((a) => a.id)].filter((w) => w.length > 4);
    for (const file of readdirSync(dir)) {
      const text = readFileSync(new URL(file, dir), 'utf-8');
      for (const word of words) expect(text.includes(`'${word}'`), `${file} names ${word}`).toBe(false);
    }
  });
});
