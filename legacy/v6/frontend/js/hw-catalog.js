// Hardware catalog for the Hardware control section: microcontrollers and their pins,
// link types, CAN transceivers, motor drivers and encoders, plus the configuration
// checks and the Arduino sketch generator. Pin rules mirror firmware/DCLabRobot
// (DCLabPins.cpp / DCLabConfig.cpp); the board has the final say when a config is sent.

const range = (a, b) => Array.from({ length: b - a + 1 }, (_, i) => a + i);
const rangeMap = (a, b, text) => Object.fromEntries(range(a, b).map(p => [p, text]));

export const BOARDS = [
    {
        key: 'esp32',
        label: 'ESP32 (DevKit / WROOM-32)',
        supported: true,
        gpios: [...range(0, 19), 21, 22, 23, 25, 26, 27, ...range(32, 39)],
        inputOnly: [34, 35, 36, 37, 38, 39],
        reserved: { ...rangeMap(6, 11, 'used by the flash chip'), 1: 'USB serial TX0', 3: 'USB serial RX0' },
        caution: {
            0: 'boot strapping pin (must be high at boot)',
            2: 'strapping pin (must be low/floating at boot)',
            12: 'strapping pin (sets flash voltage, avoid pull-ups)',
            15: 'strapping pin',
        },
        defaults: { can: { tx: 5, rx: 4, cs: 5 }, spi: { sck: 18, miso: 19, mosi: 23 }, i2c: { sda: 21, scl: 22 } },
    },
    {
        key: 'esp32s3',
        label: 'ESP32-S3 (DevKitC-1 / USB-C boards)',
        supported: true,
        gpios: [...range(0, 21), ...range(26, 48)],
        inputOnly: [],
        reserved: rangeMap(26, 32, 'used by the flash chip'),
        caution: {
            ...rangeMap(33, 37, 'used by PSRAM on octal-PSRAM modules (N8R8, N16R8)'),
            19: 'native USB D- (reserved when Serial uses the USB-C port)',
            20: 'native USB D+ (reserved when Serial uses the USB-C port)',
            43: 'UART0 TX (reserved when Serial uses the USB-UART port)',
            44: 'UART0 RX (reserved when Serial uses the USB-UART port)',
            0: 'boot strapping pin',
            3: 'strapping pin',
            45: 'strapping pin',
            46: 'strapping pin',
        },
        defaults: { can: { tx: 5, rx: 4, cs: 10 }, spi: { sck: 12, miso: 13, mosi: 11 }, i2c: { sda: 8, scl: 9 } },
    },
    {
        key: 'esp32c3',
        label: 'ESP32-C3 (DevKitM / Super Mini)',
        supported: true,
        gpios: range(0, 21),
        inputOnly: [],
        reserved: rangeMap(12, 17, 'used by the flash chip'),
        caution: {
            18: 'native USB D- (reserved when Serial uses the USB-C port)',
            19: 'native USB D+ (reserved when Serial uses the USB-C port)',
            20: 'UART0 RX (reserved when Serial uses a USB-UART chip)',
            21: 'UART0 TX (reserved when Serial uses a USB-UART chip)',
            2: 'strapping pin',
            8: 'strapping pin (onboard LED on many boards)',
            9: 'BOOT button / strapping pin',
        },
        defaults: { can: { tx: 1, rx: 0, cs: 7 }, spi: { sck: 4, miso: 5, mosi: 6 }, i2c: { sda: 8, scl: 9 } },
    },
    { key: 'stm32', label: 'STM32 (bxCAN) - library support planned', supported: false },
    { key: 'rp2040', label: 'RP2040 / Pico + MCP2515 - library support planned', supported: false },
    { key: 'uno', label: 'Arduino Uno / Nano + MCP2515 - library support planned', supported: false },
];

export const LINKS = [
    { key: 'usb_serial', label: 'USB Serial (USB-C cable)', supported: true },
    { key: 'wifi', label: 'Wi-Fi', supported: false },
    { key: 'bluetooth', label: 'Bluetooth', supported: false },
];

export const BAUD_RATES = [115200, 230400, 460800, 921600];

// CAN hardware: the ESP32's built-in CAN (TWAI) + a transceiver on TX/RX pins,
// or an MCP2515 SPI CAN module (CS + the shared SPI bus, no TX/RX pins).
export const TRANSCEIVERS = [
    { key: 'SN65HVD230', iface: 'twai', label: 'Built-in CAN + SN65HVD230 (3.3 V) - recommended' },
    { key: 'TJA1051T/3', iface: 'twai', label: 'Built-in CAN + TJA1051T/3 (3.3 V I/O)' },
    { key: 'MCP2562', iface: 'twai', label: 'Built-in CAN + MCP2562 (5 V, VIO = 3.3 V)' },
    { key: 'TJA1050', iface: 'twai', label: 'Built-in CAN + TJA1050 / MCP2551 (5 V)', warning: 'Its RX output is 5 V: use a 1k/2k divider or level shifter on RX, or a 3.3 V transceiver, or the ESP32 pin can be damaged.' },
    { key: 'MCP2515', iface: 'mcp2515', label: 'MCP2515 SPI CAN module (CS + SPI, no TX/RX)', warning: 'Most MCP2515 boards run from 5 V, so their SO (MISO) line outputs 5 V. The ESP32 is rated for 3.3 V: a 1k/2k divider on MISO is the safe fix.' },
];

export const MCP2515_CRYSTALS = [8, 16, 20];

export function canInterface(draft) {
    return TRANSCEIVERS.find(t => t.key === draft?.can?.xcvr)?.iface || 'twai';
}

export const CAN_BITRATES = [125000, 250000, 500000, 1000000];

export const DRIVERS = [
    { key: 'odrive_can', label: 'ODrive / MKS Mini (CAN)', supported: true },
    { key: 'none', label: 'None (encoder only)', supported: true },
    { key: 'stepdir', label: 'Step/Dir stepper - planned', supported: false },
    { key: 'pwm_dc', label: 'DC motor (PWM H-bridge) - planned', supported: false },
];

export const ENCODERS = [
    { key: 'driver', label: "Driver's own encoder", needsMotor: true },
    { key: 'quadrature', label: 'AB quadrature (A/B pins)' },
    { key: 'as5047', label: 'AS5047 magnetic (SPI)' },
    { key: 'as5600', label: 'AS5600 magnetic (I2C)' },
    { key: 'none', label: 'None', needsMotor: true },
];

// ODrive 0.5.x axis states (heartbeat)
export const ODRIVE_STATES = {
    0: 'UNDEFINED', 1: 'IDLE', 2: 'STARTUP', 3: 'FULL_CALIBRATION', 4: 'MOTOR_CALIBRATION',
    6: 'INDEX_SEARCH', 7: 'ENCODER_OFFSET_CAL', 8: 'CLOSED_LOOP', 9: 'LOCKIN_SPIN',
    10: 'ENCODER_DIR_FIND', 11: 'HOMING',
};

export const boardByKey = key => BOARDS.find(b => b.key === key) || BOARDS[0];

const DEG = Math.PI / 180;
const round = (v, n = 4) => Math.round(v * 10 ** n) / 10 ** n;

// ------------------------------------------------------------------ drafts

export function newJoint(index, name, driver = 'odrive_can') {
    return {
        name: name || `joint_${index + 1}`,
        model: index,          // index of the Robot model joint this hardware joint drives (null = none)
        driver,
        node: index,
        encoder: driver === 'none' ? 'quadrature' : 'driver',
        a: null, b: null, cpr: 4000, cs: null, rev: false,
        gear: 1, reversed: false, minDeg: null, maxDeg: null, vmaxDeg: null,
    };
}

export function defaultDraft(jointNames = []) {
    const board = BOARDS[0];
    const names = jointNames.length ? jointNames : ['joint_1', 'joint_2'];
    return {
        board: board.key,
        link: { type: 'usb_serial', baud: 115200 },
        can: { tx: board.defaults.can.tx, rx: board.defaults.can.rx, cs: board.defaults.can.cs, xtal: 8, bitrate: 500000, xcvr: 'SN65HVD230' },
        spi: { ...board.defaults.spi },
        i2c: { ...board.defaults.i2c },
        joints: names.map((n, i) => newJoint(i, sanitizeName(n))),
    };
}

export function sanitizeName(name) {
    return String(name || '').replace(/[^A-Za-z0-9_\- ]/g, '').trim().slice(0, 15) || 'joint';
}

// Draft (degrees, UI fields) -> board configuration (radians, compact keys)
export function toDeviceConfig(draft) {
    const usesMotor = draft.joints.some(j => j.driver === 'odrive_can');
    const mcp = usesMotor && canInterface(draft) === 'mcp2515';
    const usesSpi = mcp || draft.joints.some(j => j.encoder === 'as5047');
    const usesI2c = draft.joints.some(j => j.encoder === 'as5600');
    const cfg = { v: 1, board: draft.board };
    if (usesMotor) {
        cfg.can = mcp
            ? { type: 'mcp2515', cs: draft.can.cs, xtal: draft.can.xtal || 8, bitrate: draft.can.bitrate, xcvr: draft.can.xcvr }
            : { type: 'twai', tx: draft.can.tx, rx: draft.can.rx, bitrate: draft.can.bitrate, xcvr: draft.can.xcvr };
    }
    if (usesSpi) cfg.spi = { ...draft.spi };
    if (usesI2c) cfg.i2c = { ...draft.i2c };
    cfg.joints = draft.joints.map(j => {
        const drv = j.driver === 'odrive_can' ? { type: 'odrive_can', node: j.node } : { type: 'none' };
        let enc = { type: j.encoder };
        if (j.encoder === 'quadrature') enc = { type: 'quadrature', a: j.a, b: j.b, cpr: j.cpr };
        if (j.encoder === 'as5047') enc = { type: 'as5047', cs: j.cs };
        if (['quadrature', 'as5047', 'as5600'].includes(j.encoder) && j.rev) enc.rev = true;
        const out = { name: j.name, drv, enc, gear: Number(j.gear) || 1, dir: j.reversed ? -1 : 1 };
        if (isNum(j.minDeg) && isNum(j.maxDeg)) {
            out.min = round(j.minDeg * DEG);
            out.max = round(j.maxDeg * DEG);
        }
        if (isNum(j.vmaxDeg) && j.vmaxDeg > 0) out.vmax = round(j.vmaxDeg * DEG);
        return out;
    });
    return cfg;
}

// Board configuration -> draft (used by "Read from board")
export function fromDeviceConfig(cfg, base) {
    const board = boardByKey(cfg.board || base?.board);
    const draft = {
        board: board.key,
        link: base?.link || { type: 'usb_serial', baud: 115200 },
        can: {
            ...board.defaults.can, xtal: 8, bitrate: 500000, xcvr: 'SN65HVD230', ...(base?.can || {}), ...(cfg.can || {}),
            ...(cfg.can?.type === 'mcp2515' ? { xcvr: 'MCP2515' } : {}),
            ...(cfg.can?.type === 'twai' && base?.can?.xcvr === 'MCP2515' ? { xcvr: 'SN65HVD230' } : {}),
        },
        spi: { ...board.defaults.spi, ...(cfg.spi || {}) },
        i2c: { ...board.defaults.i2c, ...(cfg.i2c || {}) },
        joints: (cfg.joints || []).map((j, i) => {
            const joint = newJoint(i, j.name, j.drv?.type === 'odrive_can' ? 'odrive_can' : 'none');
            const previous = base?.joints?.find(b => b.name === j.name);
            joint.model = previous ? previous.model ?? null : i;   // keep the existing link to the model
            joint.node = j.drv?.node ?? i;
            joint.encoder = j.enc?.type || (joint.driver === 'none' ? 'none' : 'driver');
            joint.a = j.enc?.a ?? null;
            joint.b = j.enc?.b ?? null;
            joint.cpr = j.enc?.cpr ?? 4000;
            joint.cs = j.enc?.cs ?? null;
            joint.rev = !!j.enc?.rev;
            joint.gear = j.gear ?? 1;
            joint.reversed = (j.dir ?? 1) < 0;
            const hasLimits = isNum(j.min) && isNum(j.max) && j.min < j.max;
            joint.minDeg = hasLimits ? round(j.min / DEG, 2) : null;
            joint.maxDeg = hasLimits ? round(j.max / DEG, 2) : null;
            joint.vmaxDeg = isNum(j.vmax) && j.vmax > 0 ? round(j.vmax / DEG, 2) : null;
            return joint;
        }),
    };
    return draft;
}

function isNum(v) {
    return typeof v === 'number' && Number.isFinite(v);
}

// ------------------------------------------------------------------ checks

export function pinNote(board, pin) {
    if (board.reserved?.[pin]) return { level: 'error', text: board.reserved[pin] };
    if (board.caution?.[pin]) return { level: 'warning', text: board.caution[pin] };
    if (board.inputOnly?.includes(pin)) return { level: 'info', text: 'input only' };
    return null;
}

// Returns {errors: [{text, field}], warnings: [...], fields: {fieldId: 'error'|'warning'}}
export function validateDraft(draft) {
    const board = boardByKey(draft.board);
    const errors = [];
    const warnings = [];
    const fields = {};
    const flag = (list, level, field, text) => {
        list.push({ text, field });
        if (field && fields[field] !== 'error') fields[field] = level;
    };

    if (!board.supported) {
        flag(errors, 'error', 'board', `${board.label}: the DCLabRobot library runs on the ESP32 family for now.`);
        return { errors, warnings, fields };
    }
    if (!draft.joints.length) flag(errors, 'error', null, 'Add at least one joint.');

    const claims = new Map();
    const claim = (pin, output, label, field) => {
        if (pin === null || pin === undefined || pin === '') {
            flag(errors, 'error', field, `${label}: choose a pin.`);
            return;
        }
        pin = Number(pin);
        if (!board.gpios.includes(pin)) {
            flag(errors, 'error', field, `${label}: GPIO ${pin} does not exist on ${board.label}.`);
            return;
        }
        if (board.reserved[pin]) {
            flag(errors, 'error', field, `${label}: GPIO ${pin} is ${board.reserved[pin]}.`);
            return;
        }
        if (output && board.inputOnly.includes(pin)) {
            flag(errors, 'error', field, `${label}: GPIO ${pin} is input-only and cannot drive an output.`);
            return;
        }
        if (claims.has(pin)) {
            flag(errors, 'error', field, `${label}: GPIO ${pin} is already used by ${claims.get(pin)}.`);
            return;
        }
        if (board.caution[pin]) flag(warnings, 'warning', field, `${label}: GPIO ${pin} - ${board.caution[pin]}.`);
        claims.set(pin, label);
    };

    const names = new Set();
    const nodes = new Map();
    const links = new Map();
    let as5600 = 0;
    draft.joints.forEach((j, i) => {
        const label = `Joint ${i + 1} "${j.name}"`;
        if (typeof j.model === 'number') {
            if (links.has(j.model)) flag(errors, 'error', `j${i}.model`, `${label}: model joint J${j.model + 1} is already driven by "${links.get(j.model)}".`);
            else links.set(j.model, j.name);
        }
        if (!j.name || j.name.length > 15) flag(errors, 'error', `j${i}.name`, `Joint ${i + 1}: name must be 1-15 characters.`);
        else if (names.has(j.name)) flag(errors, 'error', `j${i}.name`, `${label}: name used twice.`);
        names.add(j.name);

        const hasMotor = j.driver === 'odrive_can';
        if (hasMotor) {
            const node = Number(j.node);
            if (!Number.isInteger(node) || node < 0 || node > 63) flag(errors, 'error', `j${i}.node`, `${label}: CAN ID must be 0-63.`);
            else if (nodes.has(node)) flag(errors, 'error', `j${i}.node`, `${label}: CAN ID ${node} is also used by "${nodes.get(node)}". Every ODrive axis needs its own ID.`);
            else nodes.set(node, j.name);
        }
        if (!hasMotor && ['driver', 'none'].includes(j.encoder)) {
            flag(errors, 'error', `j${i}.encoder`, `${label}: without a motor driver it needs an encoder.`);
        }
        if (j.encoder === 'quadrature') {
            claim(j.a, false, `${label} encoder A`, `j${i}.a`);
            claim(j.b, false, `${label} encoder B`, `j${i}.b`);
            if (!(Number(j.cpr) > 0)) flag(errors, 'error', `j${i}.cpr`, `${label}: counts per revolution must be > 0 (4 x encoder lines).`);
        }
        if (j.encoder === 'as5047') claim(j.cs, true, `${label} AS5047 CS`, `j${i}.cs`);
        if (j.encoder === 'as5600') as5600 += 1;
        if (!(Number(j.gear) > 0)) flag(errors, 'error', `j${i}.gear`, `${label}: gear ratio must be > 0 (use "reverse" for direction).`);
        if (isNum(j.minDeg) !== isNum(j.maxDeg) || (isNum(j.minDeg) && j.minDeg >= j.maxDeg)) {
            flag(errors, 'error', `j${i}.limits`, `${label}: set both limits with min < max, or leave both empty.`);
        }
        if (hasMotor && !isNum(j.minDeg)) flag(warnings, 'warning', `j${i}.limits`, `${label}: no position limits - the board will accept any target.`);
    });
    if (as5600 > 1) flag(errors, 'error', null, 'Only one AS5600 fits on the I2C bus (fixed address 0x36).');

    const usesMotor = draft.joints.some(j => j.driver === 'odrive_can');
    const mcp = usesMotor && canInterface(draft) === 'mcp2515';
    if (usesMotor) {
        if (mcp) {
            claim(draft.can.cs, true, 'MCP2515 CS', 'can.cs');
            if (!MCP2515_CRYSTALS.includes(Number(draft.can.xtal))) flag(errors, 'error', 'can.xtal', 'MCP2515 crystal must be 8, 16 or 20 MHz.');
        } else {
            claim(draft.can.tx, true, 'CAN TX', 'can.tx');
            claim(draft.can.rx, false, 'CAN RX', 'can.rx');
        }
        const xcvr = TRANSCEIVERS.find(t => t.key === draft.can.xcvr);
        if (xcvr?.warning) flag(warnings, 'warning', 'can.xcvr', xcvr.warning);
    }
    if (mcp || draft.joints.some(j => j.encoder === 'as5047')) {
        claim(draft.spi.sck, true, 'SPI SCK', 'spi.sck');
        claim(draft.spi.miso, false, 'SPI MISO', 'spi.miso');
        claim(draft.spi.mosi, true, 'SPI MOSI', 'spi.mosi');
    }
    if (as5600) {
        claim(draft.i2c.sda, true, 'I2C SDA', 'i2c.sda');
        claim(draft.i2c.scl, true, 'I2C SCL', 'i2c.scl');
    }
    return { errors, warnings, fields };
}

// ------------------------------------------------------------------ sketch

function identifier(name, suffix, used) {
    let id = String(name).replace(/[^A-Za-z0-9_]/g, '_').replace(/^([0-9])/, '_$1') || 'joint';
    id = `${id}${suffix}`;
    let unique = id;
    let n = 2;
    while (used.has(unique)) unique = `${id}${n++}`;
    used.add(unique);
    return unique;
}

const fmt = v => (Number.isInteger(Number(v)) ? String(Number(v)) : String(Number(v)));

export function generateSketch(draft, robotName = '') {
    const board = boardByKey(draft.board);
    const usesMotor = draft.joints.some(j => j.driver === 'odrive_can');
    const mcp = usesMotor && canInterface(draft) === 'mcp2515';
    const usesSpi = mcp || draft.joints.some(j => j.encoder === 'as5047');
    const usesI2c = draft.joints.some(j => j.encoder === 'as5600');
    const used = new Set(['can', 'robot']);
    const decls = [];
    const adds = [];

    if (mcp) {
        decls.push(`CanBus can = CanBus::mcp2515(${draft.can.cs}, ${draft.can.bitrate}, ${(draft.can.xtal || 8) * 1000000});   // MCP2515 module: CS pin, bit/s, crystal Hz`);
        decls.push('');
    } else if (usesMotor) {
        decls.push(`CanBus can(${draft.can.tx}, ${draft.can.rx}, ${draft.can.bitrate});   // ESP32 TX pin, RX pin, bit/s - transceiver: ${draft.can.xcvr}`);
        decls.push('');
    }
    draft.joints.forEach(j => {
        let motorId = null;
        let encoderId = null;
        if (j.driver === 'odrive_can') {
            motorId = identifier(j.name, '_motor', used);
            decls.push(`ODriveMotor ${motorId}(can, ${j.node});${' '.repeat(Math.max(1, 26 - motorId.length))}// CAN node id ${j.node}`);
        }
        if (['quadrature', 'as5047', 'as5600'].includes(j.encoder)) {
            encoderId = identifier(j.name, '_encoder', used);
            let make = '';
            if (j.encoder === 'quadrature') make = `Encoder::quadrature(${j.a}, ${j.b}, ${j.cpr})`;
            if (j.encoder === 'as5047') make = `Encoder::as5047(${j.cs})`;
            if (j.encoder === 'as5600') make = 'Encoder::as5600()';
            const comment = { quadrature: '// pin A, pin B, counts per revolution', as5047: '// SPI chip-select pin', as5600: '// I2C' }[j.encoder];
            decls.push(`Encoder ${encoderId} = ${make};   ${comment}`);
        }

        let call;
        if (motorId && encoderId) call = `robot.addJoint("${j.name}", ${motorId}, ${encoderId})`;
        else if (motorId) call = `robot.addJoint("${j.name}", ${motorId})`;
        else call = `robot.addEncoder("${j.name}", ${encoderId})`;
        const chain = [];
        if (motorId && Number(j.gear) !== 1) chain.push(`.gearRatio(${fmt(j.gear)})`);
        if (motorId && j.reversed) chain.push('.reversed()');
        if (motorId && isNum(j.minDeg) && isNum(j.maxDeg)) chain.push(`.limitsDegrees(${fmt(j.minDeg)}, ${fmt(j.maxDeg)})`);
        if (motorId && isNum(j.vmaxDeg) && j.vmaxDeg > 0) chain.push(`.maxVelocity(${round(j.vmaxDeg * DEG)})`);
        adds.push(`  ${call}${chain.join('')};`);
        if (encoderId && j.rev) adds.push(`  ${encoderId}.reversed();`);
    });

    const busSetup = [];
    if (usesSpi) busSetup.push(`  Encoder::setSpiPins(${draft.spi.sck}, ${draft.spi.miso}, ${draft.spi.mosi});   // SCK, MISO, MOSI`);
    if (usesI2c) busSetup.push(`  Encoder::setI2cPins(${draft.i2c.sda}, ${draft.i2c.scl});   // SDA, SCL`);

    return `// Generated by DC_LAB Robotic Studio${robotName ? ` for "${robotName}"` : ''}
// Board: ${board.label}  (Tools > Board: ${board.key === 'esp32' ? 'ESP32 Dev Module' : board.key === 'esp32s3' ? 'ESP32S3 Dev Module' : 'ESP32C3 Dev Module'})
// Libraries: DCLabRobot (Sketch > Include Library > Add .ZIP Library), ArduinoJson 7, autowp-mcp2515
//
// robot.update() streams every joint to the studio and runs its commands.
// Close the Arduino Serial Monitor before connecting the studio.

#include <DCLabRobot.h>

${decls.join('\n')}

void setup() {
  robot.begin(${draft.link.baud});
${busSetup.length ? busSetup.join('\n') + '\n' : ''}
${adds.join('\n')}
}

void loop() {
  robot.update();   // keep loop() free of long delay() calls
}
`;
}

export const WEB_CONFIGURED_SKETCH = `// DCLabRobot - hardware configured from DC_LAB Robotic Studio
// Upload once, then use "Send to board" in Hardware control.

#include <DCLabRobot.h>

void setup() {
  robot.begin(115200);
}

void loop() {
  robot.update();
}
`;
