// Node test for frontend/js/hw-catalog.js:  node tests/hw_catalog.test.mjs
import assert from 'node:assert/strict';
import { mkdirSync, writeFileSync } from 'node:fs';
import { dirname, join } from 'node:path';
import { fileURLToPath } from 'node:url';
import {
    defaultDraft, validateDraft, toDeviceConfig, fromDeviceConfig, generateSketch, newJoint,
} from '../frontend/js/hw-catalog.js';

const here = dirname(fileURLToPath(import.meta.url));

// 1. Four ODrive joints on two MKS ODrive Minis: valid
const draft = defaultDraft(['base', 'shoulder', 'elbow', 'wrist']);
draft.joints.forEach(j => { j.minDeg = -90; j.maxDeg = 90; j.gear = 10; });
let result = validateDraft(draft);
assert.deepEqual(result.errors, [], JSON.stringify(result.errors));
assert.deepEqual(draft.joints.map(j => j.node), [0, 1, 2, 3]);

// 2. Duplicate CAN ID is an error on that joint
draft.joints[3].node = 2;
result = validateDraft(draft);
assert.ok(result.errors.some(e => e.text.includes('CAN ID 2')));
assert.equal(result.fields['j3.node'], 'error');
draft.joints[3].node = 3;

// 3. Pin rules for the classic ESP32
draft.can.tx = 34;
assert.ok(validateDraft(draft).errors.some(e => e.text.includes('input-only')));
draft.can.tx = 7;
assert.ok(validateDraft(draft).errors.some(e => e.text.includes('flash')));
draft.can.tx = 12;
assert.ok(validateDraft(draft).warnings.some(e => e.text.includes('strapping')));
draft.can.tx = 5;
assert.ok(!validateDraft(draft).warnings.some(e => e.field === 'can.tx'));

// 4. Mixed encoders: quadrature on the SPI clock pin collides
const mixed = defaultDraft(['base', 'shoulder']);
mixed.joints[0].minDeg = -180; mixed.joints[0].maxDeg = 180; mixed.joints[0].gear = 10;
mixed.joints[1].node = 2; mixed.joints[1].encoder = 'as5600'; mixed.joints[1].gear = 20; mixed.joints[1].reversed = true;
mixed.joints[1].minDeg = -90; mixed.joints[1].maxDeg = 90;
const enc1 = newJoint(2, 'aux_ab', 'none'); enc1.encoder = 'quadrature'; enc1.a = 18; enc1.b = 33; enc1.cpr = 4000;
const enc2 = newJoint(3, 'aux_spi', 'none'); enc2.encoder = 'as5047'; enc2.cs = 15; enc2.rev = true;
mixed.joints.push(enc1, enc2);
result = validateDraft(mixed);
assert.ok(result.errors.some(e => e.text.includes('GPIO 18 is already used')), JSON.stringify(result.errors));
enc1.a = 32;
result = validateDraft(mixed);
assert.deepEqual(result.errors, [], JSON.stringify(result.errors));

// 5. Encoder-only joint without encoder is refused; two AS5600 refused
const lonely = newJoint(4, 'x', 'none'); lonely.encoder = 'none';
assert.ok(validateDraft({ ...mixed, joints: [...mixed.joints, lonely] }).errors.some(e => e.text.includes('needs an encoder')));
const second = newJoint(4, 'y', 'none'); second.encoder = 'as5600';
assert.ok(validateDraft({ ...mixed, joints: [...mixed.joints, second] }).errors.some(e => e.text.includes('AS5600')));

// 6. Board config round trip (degrees <-> radians)
const cfg = toDeviceConfig(mixed);
assert.equal(cfg.can.tx, 5);
assert.equal(cfg.joints[1].dir, -1);
assert.ok(Math.abs(cfg.joints[0].max - Math.PI) < 1e-3);
assert.deepEqual(cfg.joints[2].enc, { type: 'quadrature', a: 32, b: 33, cpr: 4000 });
assert.equal(JSON.stringify({ t: 'SET_CONFIG', s: 1, cfg }).length < 1900, true);
const back = fromDeviceConfig(cfg, mixed);
assert.deepEqual(back.joints.map(j => [j.name, j.driver, j.node, j.encoder, j.gear, j.reversed, j.minDeg, j.maxDeg]),
    mixed.joints.map(j => [j.name, j.driver, j.driver === 'odrive_can' ? j.node : back.joints[mixed.joints.indexOf(j)].node, j.encoder, j.gear, j.reversed, j.minDeg, j.maxDeg]));

// 7. ESP32-S3 / C3 defaults are valid out of the box
for (const key of ['esp32s3', 'esp32c3']) {
    const d = defaultDraft(['a', 'b']);
    d.board = key;
    const board = (await import('../frontend/js/hw-catalog.js')).boardByKey(key);
    d.can = { ...d.can, ...board.defaults.can };
    d.joints.forEach(j => { j.minDeg = -10; j.maxDeg = 10; });
    assert.deepEqual(validateDraft(d).errors, [], key);
}

// 8. Generated sketch, written out for an arduino-cli compile check
const sketch = generateSketch(mixed, 'Test arm');
const out = join(here, 'generated', 'dclab_robot');
mkdirSync(out, { recursive: true });
writeFileSync(join(out, 'dclab_robot.ino'), sketch);
writeFileSync(join(here, 'generated', 'config.json'), JSON.stringify(cfg, null, 2));
// 9. Joint <-> model links: defaults follow the index, survive "Read from board", duplicates refused
const linked = defaultDraft(['base', 'shoulder', 'elbow']);
assert.deepEqual(linked.joints.map(j => j.model), [0, 1, 2]);
linked.joints.splice(0, 1);                      // delete hardware joint 1
assert.deepEqual(linked.joints.map(j => [j.name, j.model]), [['shoulder', 1], ['elbow', 2]]);
const reread = fromDeviceConfig(toDeviceConfig(linked), linked);
assert.deepEqual(reread.joints.map(j => j.model), [1, 2]);
assert.ok(!('model' in toDeviceConfig(linked).joints[0]), 'the link stays in the studio, not on the board');
linked.joints[1].model = 1;
assert.ok(validateDraft(linked).errors.some(e => e.field === 'j1.model'));

// 10. MCP2515 SPI CAN module (your FireBeetle setup): CS + SPI pins instead of TX/RX
const mcpDraft = defaultDraft(['joint_1']);
mcpDraft.can.xcvr = 'MCP2515';
mcpDraft.can.bitrate = 250000;
mcpDraft.joints[0].node = 2;
mcpDraft.joints[0].gear = 100;
mcpDraft.joints[0].minDeg = -180;
mcpDraft.joints[0].maxDeg = 180;
result = validateDraft(mcpDraft);
assert.deepEqual(result.errors, [], JSON.stringify(result.errors));
assert.ok(result.warnings.some(w => w.text.includes('MISO')), 'warns about the 5 V MISO line');
const mcpCfg = toDeviceConfig(mcpDraft);
assert.deepEqual(mcpCfg.can, { type: 'mcp2515', cs: 5, xtal: 8, bitrate: 250000, xcvr: 'MCP2515' });
assert.deepEqual(mcpCfg.spi, { sck: 18, miso: 19, mosi: 23 });
assert.equal(fromDeviceConfig(mcpCfg, defaultDraft([])).can.xcvr, 'MCP2515');
mcpDraft.can.cs = 18;   // collides with SPI SCK
assert.ok(validateDraft(mcpDraft).errors.some(e => e.text.includes('GPIO 18')));
mcpDraft.can.cs = 5;
const mcpSketch = generateSketch(mcpDraft, 'FireBeetle test');
assert.ok(mcpSketch.includes('CanBus can = CanBus::mcp2515(5, 250000, 8000000);'));
assert.ok(mcpSketch.includes('Encoder::setSpiPins(18, 19, 23);'));
mkdirSync(join(here, 'generated', 'dclab_mcp2515'), { recursive: true });
writeFileSync(join(here, 'generated', 'dclab_mcp2515', 'dclab_mcp2515.ino'), mcpSketch);

console.log(sketch);
console.log(mcpSketch);
console.log('hw-catalog tests passed');
