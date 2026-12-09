// Hardware catalog for the Hardware control section: microcontrollers and their pins,
// link types, CAN transceivers, motor drivers and encoders, plus the configuration
// checks and the Arduino sketch generator.
//
// Version 7: motors can be driven straight from the ESP32 (no CAN): Step/Dir steppers and
// DC motors on an H-bridge, with an encoder on the motor shaft read by the ESP32 and a PID
// loop on the board (DCLabRobot 0.3.0 "LocalMotor"). Pin rules mirror firmware/DCLabRobot
// (DCLabPins.cpp / DCLabConfig.cpp); the board has the final say when a config is sent.

import { ensureArch, validateArchitecture, ARCH_DEFAULTS, legacyModelFor } from './hw-arch.js';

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
    { key: 'stepdir', label: 'Stepper Step/Dir (ESP32 pins)', supported: true, local: true },
    { key: 'pwm_dc', label: 'DC motor + H-bridge (ESP32 pins)', supported: true, local: true },
    { key: 'servo', label: 'RC servo (signal pin, own supply)', supported: true },
    { key: 'none', label: 'None (encoder only)', supported: true },
];

export const MAX_LOCAL_MOTORS = 4;   // each ESP32-driven motor owns an LEDC timer

export const DC_MODES = [
    { key: 'pwm_dir', label: 'PWM + DIR (MD10C, DRV8871 PH/EN, BTS7960 w/ logic)' },
    { key: 'in_in', label: 'IN1 + IN2 (L298N, DRV8833, TB6612)' },
];

// Encoder on the MOTOR shaft of an ESP32-driven motor: closes the PID loop on the ESP32.
export const MOTOR_ENCODERS = [
    { key: 'none', label: 'None (stepper open loop)' },
    { key: 'quadrature', label: 'AB quadrature (A/B pins)' },
    { key: 'as5047', label: 'AS5047 magnetic (SPI)' },
    { key: 'as5600', label: 'AS5600 magnetic (I2C)' },
];

// PID gains of ESP32-driven motors (firmware defaults shown as placeholders)
export const PID_FIELDS = [
    { key: 'kp', label: 'kp', hint: 'proportional' },
    { key: 'ki', label: 'ki', hint: 'integral' },
    { key: 'kd', label: 'kd', hint: 'derivative' },
    { key: 'kff', label: 'kff', hint: 'velocity feed-forward' },
    { key: 'imax', label: 'imax', hint: 'integral limit' },
    { key: 'omax', label: 'omax', hint: 'output limit' },
];
export const PID_DEFAULTS = {
    stepdir: { kp: 20, ki: 0, kd: 0, kff: 1, imax: null, omax: null },
    pwm_dc: { kp: 0.5, ki: 0.5, kd: 0.01, kff: 0, imax: 0.5, omax: 1 },
};

export const isLocalDriver = driver => driver === 'stepdir' || driver === 'pwm_dc';
export const hasMotorDriver = driver => driver !== 'none';
// Motors that use an LEDC timer of the ESP32 (step pulses, PWM, servo pulses)
export const usesLedc = driver => isLocalDriver(driver) || driver === 'servo';
const DEFAULT_SERVO = { minUs: 1000, maxUs: 2000, rangeDeg: 90 };

export const ENCODERS = [
    { key: 'driver', label: "Motor side only (no joint encoder)", needsMotor: true },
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
        gear: 1, reversed: false, minDeg: null, maxDeg: null, vmaxDeg: null, amaxDeg: null,
        // ESP32-driven motor (driver 'stepdir' / 'pwm_dc')
        stepPin: null, dirPin: null, enPin: null, spr: 3200, enHi: false,
        dcMode: 'pwm_dir', pwmPin: null, in1Pin: null, in2Pin: null, pwmHz: 20000, motorRev: false,
        mencType: 'none', mencA: null, mencB: null, mencCpr: 4000, mencCs: null, mencRev: false,
        fb: 'motor', ferrDeg: null,
        kp: null, ki: null, kd: null, kff: null, imax: null, omax: null,   // null = firmware default
        // Calibration (v7.1 wizard, saved on the board): radians, kept when the config is sent again
        offset: 0, encZero: null, home: null, calibrated: null,
        // Hardware description (v7.4): architecture, motor type, driver model, supply, servo / FOC pins
        ...ARCH_DEFAULTS,
        arch: driver === 'none' ? 'none' : ARCH_DEFAULTS.arch,
        motorType: driver === 'none' ? null : ARCH_DEFAULTS.motorType,
        driverModel: null,
    };
}

// A joint as stored before v7.4 (or from the board) gets the new fields with matching defaults
export function migrateJoint(joint) {
    return ensureArch(joint);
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
        joints: names.map((n, i) => migrateJoint(newJoint(i, sanitizeName(n)))),
    };
}

export function sanitizeName(name) {
    return String(name || '').replace(/[^A-Za-z0-9_\- ]/g, '').trim().slice(0, 15) || 'joint';
}

const pin = v => (v === null || v === undefined || v === '' ? -1 : Number(v));

function encoderConfig(type, a, b, cpr, cs, rev) {
    let enc = { type };
    if (type === 'quadrature') enc = { type, a, b, cpr };
    if (type === 'as5047') enc = { type, cs };
    if (['quadrature', 'as5047', 'as5600'].includes(type) && rev) enc.rev = true;
    return enc;
}

const usesEncoder = (draft, type) => draft.joints.some(j => j.encoder === type || (isLocalDriver(j.driver) && j.mencType === type));

// Is the joint's motor closed loop on the ESP32 (needs PID gains)?
export function localClosedLoop(j) {
    return isLocalDriver(j.driver) && (j.mencType !== 'none' || j.fb === 'joint' || j.driver === 'pwm_dc');
}

// Draft (degrees, UI fields) -> board configuration (radians, compact keys)
export function toDeviceConfig(draft) {
    const usesMotor = draft.joints.some(j => j.driver === 'odrive_can');   // CAN is only for ODrive motors
    const mcp = usesMotor && canInterface(draft) === 'mcp2515';
    const usesSpi = mcp || usesEncoder(draft, 'as5047');
    const usesI2c = usesEncoder(draft, 'as5600');
    const cfg = { v: 2, board: draft.board };
    if (usesMotor) {
        cfg.can = mcp
            ? { type: 'mcp2515', cs: draft.can.cs, xtal: draft.can.xtal || 8, bitrate: draft.can.bitrate, xcvr: draft.can.xcvr }
            : { type: 'twai', tx: draft.can.tx, rx: draft.can.rx, bitrate: draft.can.bitrate, xcvr: draft.can.xcvr };
    }
    if (usesSpi) cfg.spi = { ...draft.spi };
    if (usesI2c) cfg.i2c = { ...draft.i2c };
    cfg.joints = draft.joints.map(j => {
        let drv = { type: 'none' };
        if (j.driver === 'odrive_can') drv = { type: 'odrive_can', node: j.node };
        if (j.driver === 'stepdir') {
            drv = { type: 'stepdir', step: j.stepPin, dir: j.dirPin, en: pin(j.enPin), spr: Number(j.spr) || 3200 };
            if (j.enHi) drv.en_hi = true;
        }
        if (j.driver === 'pwm_dc') {
            drv = j.dcMode === 'in_in'
                ? { type: 'dc', mode: 'in_in', in1: j.in1Pin, in2: j.in2Pin, hz: Number(j.pwmHz) || 20000 }
                : { type: 'dc', mode: 'pwm_dir', pwm: j.pwmPin, dir: j.dirPin, en: pin(j.enPin), hz: Number(j.pwmHz) || 20000 };
        }
        if (j.driver === 'servo') {
            drv = {
                type: 'servo', pin: j.servoPin,
                min_us: Number(j.servoMinUs) || DEFAULT_SERVO.minUs,
                max_us: Number(j.servoMaxUs) || DEFAULT_SERVO.maxUs,
                range: round((Number(j.servoRangeDeg) || DEFAULT_SERVO.rangeDeg) * DEG),
            };
        }
        if (usesLedc(j.driver) && j.motorRev) drv.rev = true;
        const out = { name: j.name, drv, enc: encoderConfig(j.encoder, j.a, j.b, j.cpr, j.cs, j.rev), gear: Number(j.gear) || 1, dir: j.reversed ? -1 : 1 };
        if (isLocalDriver(j.driver)) {
            if (j.mencType && j.mencType !== 'none') out.menc = encoderConfig(j.mencType, j.mencA, j.mencB, j.mencCpr, j.mencCs, j.mencRev);
            out.fb = j.fb === 'joint' ? 'joint' : 'motor';
            const pid = {};
            PID_FIELDS.forEach(f => {
                if (isNum(j[f.key])) pid[f.key] = j[f.key];
            });
            if (Object.keys(pid).length && localClosedLoop(j)) out.pid = pid;
            if (isNum(j.ferrDeg) && j.ferrDeg > 0) out.ferr = round(j.ferrDeg * DEG);
        }
        if (isNum(j.minDeg) && isNum(j.maxDeg)) {
            out.min = round(j.minDeg * DEG);
            out.max = round(j.maxDeg * DEG);
        }
        if (isNum(j.vmaxDeg) && j.vmaxDeg > 0) out.vmax = round(j.vmaxDeg * DEG);
        if (isNum(j.amaxDeg) && j.amaxDeg > 0) out.amax = round(j.amaxDeg * DEG);
        if (isNum(j.offset) && j.offset !== 0 && hasMotorDriver(j.driver)) out.offset = round(j.offset, 6);
        if (isNum(j.encZero) && j.encZero !== 0 && ['quadrature', 'as5047', 'as5600'].includes(j.encoder)) out.enc.zero = round(j.encZero, 6);
        if (isNum(j.home) && hasMotorDriver(j.driver)) out.home = round(j.home, 6);
        return out;
    });
    return cfg;
}

const fromPin = v => (typeof v === 'number' && v >= 0 ? v : null);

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
            const type = j.drv?.type;
            const driver = type === 'odrive_can' ? 'odrive_can' : type === 'stepdir' ? 'stepdir' : type === 'dc' ? 'pwm_dc' : type === 'servo' ? 'servo' : 'none';
            const joint = newJoint(i, j.name, driver);
            const previous = base?.joints?.find(b => b.name === j.name);
            // the hardware description (driver model, supply...) lives in the studio, not on the board
            if (previous) {
                for (const key of Object.keys(ARCH_DEFAULTS)) {
                    if (previous[key] !== undefined) joint[key] = previous[key];
                }
            }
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
            joint.offset = isNum(j.offset) ? j.offset : 0;
            joint.encZero = isNum(j.enc?.zero) ? j.enc.zero : null;
            joint.home = isNum(j.home) ? j.home : null;
            joint.calibrated = previous?.calibrated ?? null;
            joint.amaxDeg = isNum(j.amax) && j.amax > 0 ? round(j.amax / DEG, 2) : null;
            if (driver === 'stepdir') {
                joint.stepPin = fromPin(j.drv.step);
                joint.dirPin = fromPin(j.drv.dir);
                joint.enPin = fromPin(j.drv.en);
                joint.spr = j.drv.spr ?? 3200;
                joint.enHi = !!j.drv.en_hi;
            }
            if (driver === 'pwm_dc') {
                joint.dcMode = j.drv.mode === 'in_in' ? 'in_in' : 'pwm_dir';
                joint.pwmPin = fromPin(j.drv.pwm);
                joint.dirPin = fromPin(j.drv.dir);
                joint.enPin = fromPin(j.drv.en);
                joint.in1Pin = fromPin(j.drv.in1);
                joint.in2Pin = fromPin(j.drv.in2);
                joint.pwmHz = j.drv.hz ?? 20000;
            }
            if (driver === 'servo') {
                joint.servoPin = fromPin(j.drv.pin);
                joint.servoMinUs = j.drv.min_us ?? DEFAULT_SERVO.minUs;
                joint.servoMaxUs = j.drv.max_us ?? DEFAULT_SERVO.maxUs;
                joint.servoRangeDeg = isNum(j.drv.range) ? round(j.drv.range / DEG, 2) : DEFAULT_SERVO.rangeDeg;
                joint.motorRev = !!j.drv.rev;
                joint.mencType = 'none';
            }
            if (isLocalDriver(driver)) {
                joint.motorRev = !!j.drv.rev;
                joint.mencType = j.menc?.type || 'none';
                joint.mencA = j.menc?.a ?? null;
                joint.mencB = j.menc?.b ?? null;
                joint.mencCpr = j.menc?.cpr ?? 4000;
                joint.mencCs = j.menc?.cs ?? null;
                joint.mencRev = !!j.menc?.rev;
                joint.fb = j.fb === 'joint' ? 'joint' : 'motor';
                joint.ferrDeg = isNum(j.ferr) && j.ferr > 0 ? round(j.ferr / DEG, 2) : null;
                PID_FIELDS.forEach(f => {
                    joint[f.key] = isNum(j.pid?.[f.key]) ? j.pid[f.key] : null;
                });
            }
            if (joint.dcMode && driver === 'pwm_dc' && previous && previous.driverModel && legacyModelFor(joint) && previous.dcMode !== joint.dcMode) {
                joint.driverModel = null;   // the board uses another H-bridge mode than the chosen model
            }
            return migrateJoint(joint);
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
    const infos = [];
    const fields = {};
    const flag = (list, level, field, text) => {
        list.push({ text, field });
        if (field && fields[field] !== 'error' && level !== 'info') fields[field] = level;
    };

    if (!board.supported) {
        flag(errors, 'error', 'board', `${board.label}: the DCLabRobot library runs on the ESP32 family for now.`);
        return { errors, warnings, infos, fields };
    }
    if (!draft.joints.length) flag(errors, 'error', null, 'Add at least one joint.');

    const claims = new Map();
    const claim = (pin, output, label, field, optional = false) => {
        if (pin === null || pin === undefined || pin === '' || (optional && Number(pin) < 0)) {
            if (!optional) flag(errors, 'error', field, `${label}: choose a pin.`);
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

    // quadrature / AS5047 / AS5600 encoder, joint side (prefix '') or motor side (prefix 'menc')
    let as5600 = 0;
    let spiEncoder = false;
    const checkEncoder = (type, a, b, cpr, cs, label, i, prefix) => {
        const key = name => `j${i}.${prefix ? prefix + name[0].toUpperCase() + name.slice(1) : name}`;
        if (type === 'quadrature') {
            claim(a, false, `${label} A`, key('a'));
            claim(b, false, `${label} B`, key('b'));
            if (!(Number(cpr) > 0)) flag(errors, 'error', key('cpr'), `${label}: counts per revolution must be > 0 (4 x encoder lines).`);
            if (board.inputOnly.includes(Number(a)) || board.inputOnly.includes(Number(b))) {
                flag(warnings, 'warning', key('a'), `${label}: GPIO 34-39 have no internal pull-ups - open-collector encoders need 10k pull-ups to 3.3 V.`);
            }
        }
        if (type === 'as5047') {
            claim(cs, true, `${label} AS5047 CS`, key('cs'));
            spiEncoder = true;
        }
        if (type === 'as5600') as5600 += 1;
    };

    const names = new Set();
    const nodes = new Map();
    const links = new Map();
    let localMotors = 0;
    draft.joints.forEach((j, i) => {
        const label = `Joint ${i + 1} "${j.name}"`;
        if (typeof j.model === 'number') {
            if (links.has(j.model)) flag(errors, 'error', `j${i}.model`, `${label}: model joint J${j.model + 1} is already driven by "${links.get(j.model)}".`);
            else links.set(j.model, j.name);
        }
        if (!j.name || j.name.length > 15) flag(errors, 'error', `j${i}.name`, `Joint ${i + 1}: name must be 1-15 characters.`);
        else if (names.has(j.name)) flag(errors, 'error', `j${i}.name`, `${label}: name used twice.`);
        names.add(j.name);

        const motor = hasMotorDriver(j.driver);
        const local = isLocalDriver(j.driver);
        const jointEncoder = ['quadrature', 'as5047', 'as5600'].includes(j.encoder);
        if (j.driver === 'odrive_can') {
            const node = Number(j.node);
            if (!Number.isInteger(node) || node < 0 || node > 63) flag(errors, 'error', `j${i}.node`, `${label}: CAN ID must be 0-63.`);
            else if (nodes.has(node)) flag(errors, 'error', `j${i}.node`, `${label}: CAN ID ${node} is also used by "${nodes.get(node)}". Every ODrive axis needs its own ID.`);
            else nodes.set(node, j.name);
        }
        if (j.driver === 'stepdir') {
            localMotors += 1;
            claim(j.stepPin, true, `${label} STEP`, `j${i}.stepPin`);
            claim(j.dirPin, true, `${label} DIR`, `j${i}.dirPin`);
            claim(j.enPin, true, `${label} EN`, `j${i}.enPin`, true);
            if (!(Number(j.spr) > 0)) flag(errors, 'error', `j${i}.spr`, `${label}: steps per motor turn must be > 0 (e.g. 200 x 16 microsteps = 3200).`);
        }
        if (j.driver === 'servo') {
            localMotors += 1;
            claim(j.servoPin, true, `${label} servo signal`, `j${i}.servoPin`);
        }
        if (j.driver === 'pwm_dc') {
            localMotors += 1;
            if (j.dcMode === 'in_in') {
                claim(j.in1Pin, true, `${label} IN1`, `j${i}.in1Pin`);
                claim(j.in2Pin, true, `${label} IN2`, `j${i}.in2Pin`);
            } else {
                claim(j.pwmPin, true, `${label} PWM`, `j${i}.pwmPin`);
                claim(j.dirPin, true, `${label} DIR`, `j${i}.dirPin`);
                claim(j.enPin, true, `${label} EN`, `j${i}.enPin`, true);
            }
            const hz = Number(j.pwmHz);
            if (!(hz >= 100 && hz <= 40000)) flag(errors, 'error', `j${i}.pwmHz`, `${label}: PWM frequency must be 100-40000 Hz (20000 is silent for most motors).`);
            const hasMenc = j.mencType && j.mencType !== 'none';
            if (!hasMenc && !(j.fb === 'joint' && jointEncoder)) {
                flag(errors, 'error', `j${i}.mencType`, `${label}: a DC motor needs an encoder - a motor encoder, or a joint encoder with feedback "joint".`);
            }
        }
        if (local) {
            checkEncoder(j.mencType, j.mencA, j.mencB, j.mencCpr, j.mencCs, `${label} motor encoder`, i, 'menc');
            if (j.fb === 'joint' && !jointEncoder) flag(errors, 'error', `j${i}.fb`, `${label}: feedback "joint" needs a joint encoder.`);
            if (j.fb === 'joint' && jointEncoder) {
                flag(warnings, 'warning', `j${i}.fb`, `${label}: the PID follows the joint encoder - backlash is inside the loop, start with low gains.`);
            }
            if (j.driver === 'stepdir' && j.mencType === 'none' && j.fb !== 'joint') {
                flag(warnings, 'warning', `j${i}.mencType`, `${label}: stepper runs open loop (counted steps) - missed steps are not corrected${jointEncoder ? ', but the joint encoder shows them in the Motor lab' : ''}.`);
            }
            PID_FIELDS.forEach(f => {
                const value = j[f.key];
                if (value === null || value === undefined || value === '') return;
                if (!isNum(value) || (value < 0 && f.key !== 'kff')) flag(errors, 'error', `j${i}.${f.key}`, `${label}: PID ${f.key} must be a number >= 0.`);
            });
            if (j.driver === 'pwm_dc' && isNum(j.omax) && j.omax > 1) flag(errors, 'error', `j${i}.omax`, `${label}: DC output limit is a duty cycle, at most 1.0.`);
            if (isNum(j.omax) && j.omax === 0) flag(errors, 'error', `j${i}.omax`, `${label}: output limit must be > 0.`);
            if (isNum(j.ferrDeg) && j.ferrDeg < 0) flag(errors, 'error', `j${i}.ferrDeg`, `${label}: following error limit must be >= 0.`);
        }
        if (!motor && !jointEncoder) {
            flag(errors, 'error', `j${i}.encoder`, `${label}: without a motor driver it needs an encoder.`);
        }
        if (jointEncoder) checkEncoder(j.encoder, j.a, j.b, j.cpr, j.cs, `${label} encoder`, i, '');
        if (!(Number(j.gear) > 0)) flag(errors, 'error', `j${i}.gear`, `${label}: gear ratio must be > 0 (use "reverse" for direction).`);
        if (isNum(j.minDeg) !== isNum(j.maxDeg) || (isNum(j.minDeg) && j.minDeg >= j.maxDeg)) {
            flag(errors, 'error', `j${i}.limits`, `${label}: set both limits with min < max, or leave both empty.`);
        }
        if (motor && !isNum(j.minDeg)) flag(warnings, 'warning', `j${i}.limits`, `${label}: no position limits - the board will accept any target.`);
    });
    // hardware architecture (v7.4): compatible parts, firmware support, logic levels, supply, servo / FOC pins
    validateArchitecture(draft, board, (level, field, text) => {
        flag(level === 'error' ? errors : level === 'warning' ? warnings : infos, level, field, text);
    }, (pinValue, output, text, field, optional) => {
        if (field.endsWith('.servoPin')) return;   // the servo signal is claimed above with the firmware pins
        claim(pinValue, output, text, field, optional);
    });
    if (localMotors > MAX_LOCAL_MOTORS) flag(errors, 'error', null, `At most ${MAX_LOCAL_MOTORS} motors (steppers, DC motors, servos) can be driven from ESP32 pins (each needs its own LEDC timer).`);
    if (as5600 > 1) flag(errors, 'error', null, 'Only one AS5600 fits on the I2C bus (fixed address 0x36) - count includes motor encoders.');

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
    if (mcp || spiEncoder) {
        claim(draft.spi.sck, true, 'SPI SCK', 'spi.sck');
        claim(draft.spi.miso, false, 'SPI MISO', 'spi.miso');
        claim(draft.spi.mosi, true, 'SPI MOSI', 'spi.mosi');
    }
    if (as5600) {
        claim(draft.i2c.sda, true, 'I2C SDA', 'i2c.sda');
        claim(draft.i2c.scl, true, 'I2C SCL', 'i2c.scl');
    }
    return { errors, warnings, infos, fields };
}

// Pins in use right now: Map(pin -> what uses it). Buses count only when a joint needs them, so the
// CAN pins (TX/RX or the MCP2515 CS) are free for anything else while no joint uses a CAN driver.
export function pinUsage(draft) {
    const used = new Map();
    const take = (pin, label) => {
        if (pin === null || pin === undefined || pin === '' || Number(pin) < 0) return;
        const n = Number(pin);
        used.set(n, used.has(n) ? `${used.get(n)} + ${label}` : label);
    };
    const usage = busUsage(draft);
    if (usage.can && usage.mcp) take(draft.can.cs, 'MCP2515 CS');
    if (usage.can && !usage.mcp) {
        take(draft.can.tx, 'CAN TX');
        take(draft.can.rx, 'CAN RX');
    }
    if (usage.spi) {
        take(draft.spi.sck, 'SPI SCK');
        take(draft.spi.miso, 'SPI MISO');
        take(draft.spi.mosi, 'SPI MOSI');
    }
    if (usage.i2c) {
        take(draft.i2c.sda, 'I2C SDA');
        take(draft.i2c.scl, 'I2C SCL');
    }
    draft.joints.forEach((j, i) => {
        const name = `J${i + 1}`;
        if (j.driver === 'stepdir') ['stepPin', 'dirPin', 'enPin'].forEach(k => take(j[k], `${name} ${k.replace('Pin', '').toUpperCase()}`));
        if (j.driver === 'pwm_dc') {
            const keys = j.dcMode === 'in_in' ? ['in1Pin', 'in2Pin'] : ['pwmPin', 'dirPin', 'enPin'];
            keys.forEach(k => take(j[k], `${name} ${k.replace('Pin', '').toUpperCase()}`));
        }
        if (j.driver === 'servo') take(j.servoPin, `${name} servo`);
        if (j.driverModel === 'simplefoc_mini') ['foc1Pin', 'foc2Pin', 'foc3Pin', 'focEnPin', 'hallA', 'hallB', 'hallC'].forEach(k => take(j[k], `${name} ${k}`));
        if (isLocalDriver(j.driver) && j.mencType === 'quadrature') {
            take(j.mencA, `${name} motor enc A`);
            take(j.mencB, `${name} motor enc B`);
        }
        if (isLocalDriver(j.driver) && j.mencType === 'as5047') take(j.mencCs, `${name} motor enc CS`);
        if (j.encoder === 'quadrature') {
            take(j.a, `${name} enc A`);
            take(j.b, `${name} enc B`);
        }
        if (j.encoder === 'as5047') take(j.cs, `${name} enc CS`);
    });
    return used;
}

// Which buses / interfaces does the draft need? (shared by the UI and the sketch generator)
export function busUsage(draft) {
    const odrive = draft.joints.some(j => j.driver === 'odrive_can');
    const mcp = odrive && canInterface(draft) === 'mcp2515';
    return {
        can: odrive,
        mcp,
        spi: mcp || usesEncoder(draft, 'as5047'),
        i2c: usesEncoder(draft, 'as5600'),
        local: draft.joints.filter(j => usesLedc(j.driver)).length,
    };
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

const fmt = v => String(Number(v));
const pad = (text, width) => text + ' '.repeat(Math.max(1, width - text.length));

function encoderMaker(type, a, b, cpr, cs) {
    if (type === 'quadrature') return { make: `Encoder::quadrature(${a}, ${b}, ${cpr})`, comment: '// pin A, pin B, counts per revolution' };
    if (type === 'as5047') return { make: `Encoder::as5047(${cs})`, comment: '// SPI chip-select pin' };
    if (type === 'as5600') return { make: 'Encoder::as5600()', comment: '// I2C' };
    return null;
}

function localMotorMaker(j) {
    if (j.driver === 'stepdir') {
        return {
            make: `LocalMotor::stepDir(${j.stepPin}, ${j.dirPin}, ${pin(j.enPin)}, ${fmt(j.spr)})`,
            comment: '// STEP, DIR, EN (-1 = none), steps per motor turn',
        };
    }
    if (j.dcMode === 'in_in') {
        return { make: `LocalMotor::dcInIn(${j.in1Pin}, ${j.in2Pin}, ${fmt(j.pwmHz)})`, comment: '// IN1, IN2, PWM Hz' };
    }
    return { make: `LocalMotor::dcPwmDir(${j.pwmPin}, ${j.dirPin}, ${pin(j.enPin)}, ${fmt(j.pwmHz)})`, comment: '// PWM, DIR, EN (-1 = none), PWM Hz' };
}

export function generateSketch(draft, robotName = '') {
    const board = boardByKey(draft.board);
    const usage = busUsage(draft);
    const used = new Set(['can', 'robot']);
    const decls = [];
    const motorSetup = [];
    const adds = [];

    if (usage.mcp) {
        decls.push(`CanBus can = CanBus::mcp2515(${draft.can.cs}, ${draft.can.bitrate}, ${(draft.can.xtal || 8) * 1000000});   // MCP2515 module: CS pin, bit/s, crystal Hz`);
        decls.push('');
    } else if (usage.can) {
        decls.push(`CanBus can(${draft.can.tx}, ${draft.can.rx}, ${draft.can.bitrate});   // ESP32 TX pin, RX pin, bit/s - transceiver: ${draft.can.xcvr}`);
        decls.push('');
    }
    draft.joints.forEach(j => {
        let motorId = null;
        let encoderId = null;
        const reversedEncoders = [];
        if (j.driver === 'odrive_can') {
            motorId = identifier(j.name, '_motor', used);
            decls.push(`${pad(`ODriveMotor ${motorId}(can, ${j.node});`, 38)}// CAN node id ${j.node}`);
        }
        if (j.driver === 'servo') {
            motorId = identifier(j.name, '_servo', used);
            const rangeRad = round((Number(j.servoRangeDeg) || DEFAULT_SERVO.rangeDeg) * DEG);
            decls.push(`LocalMotor ${motorId} = LocalMotor::servo(${j.servoPin}, ${fmt(j.servoMinUs || DEFAULT_SERVO.minUs)}, ${fmt(j.servoMaxUs || DEFAULT_SERVO.maxUs)}, ${rangeRad});   // signal pin, min / max pulse (us), travel (rad) - power the servo from its own supply`);
            if (j.motorRev) motorSetup.push(`  ${motorId}.reversed();`);
        }
        if (isLocalDriver(j.driver)) {
            const motorEncoder = encoderMaker(j.mencType, j.mencA, j.mencB, j.mencCpr, j.mencCs);
            let mencId = null;
            if (motorEncoder) {
                mencId = identifier(j.name, '_motor_enc', used);
                decls.push(`Encoder ${mencId} = ${motorEncoder.make};   ${motorEncoder.comment} (motor shaft)`);
                if (j.mencRev) reversedEncoders.push(mencId);
            }
            motorId = identifier(j.name, '_motor', used);
            const maker = localMotorMaker(j);
            decls.push(`LocalMotor ${motorId} = ${maker.make};   ${maker.comment}`);

            const chain = [];
            if (mencId) chain.push(`.encoder(${mencId})`);
            if (localClosedLoop(j)) {
                const defaults = PID_DEFAULTS[j.driver];
                const gain = key => (isNum(j[key]) ? j[key] : defaults[key]);
                if (['kp', 'ki', 'kd'].some(k => isNum(j[k]))) chain.push(`.pid(${fmt(gain('kp'))}, ${fmt(gain('ki'))}, ${fmt(gain('kd'))})`);
                if (isNum(j.kff)) chain.push(`.feedForward(${fmt(j.kff)})`);
                if (isNum(j.imax)) chain.push(`.integralLimit(${fmt(j.imax)})`);
                if (isNum(j.omax)) chain.push(`.outputLimit(${fmt(j.omax)})`);
            }
            if (j.motorRev) chain.push('.reversed()');
            if (j.driver === 'stepdir' && j.enHi) chain.push('.enableActiveHigh()');
            if (chain.length) motorSetup.push(`  ${motorId}${chain.join('\n' + ' '.repeat(2 + motorId.length))};`);
        }
        if (['quadrature', 'as5047', 'as5600'].includes(j.encoder)) {
            encoderId = identifier(j.name, '_encoder', used);
            const maker = encoderMaker(j.encoder, j.a, j.b, j.cpr, j.cs);
            decls.push(`Encoder ${encoderId} = ${maker.make};   ${maker.comment}${motorId ? ' (joint output)' : ''}`);
            if (j.rev) reversedEncoders.push(encoderId);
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
        if (motorId && isNum(j.amaxDeg) && j.amaxDeg > 0) chain.push(`.maxAcceleration(${round(j.amaxDeg * DEG)})`);
        if (isLocalDriver(j.driver) && isNum(j.ferrDeg) && j.ferrDeg > 0) chain.push(`.followingError(${round(j.ferrDeg * DEG)})`);
        if (isLocalDriver(j.driver) && j.fb === 'joint') chain.push('.feedback(Feedback::Joint)');
        // calibration from the v7.1 wizard
        const absoluteJoint = ['as5047', 'as5600'].includes(j.encoder);
        if (motorId && isNum(j.home)) chain.push(`.homeDegrees(${round(j.home / DEG, 2)})`);
        else if (motorId && isNum(j.offset) && j.offset !== 0 && !absoluteJoint) chain.push(`.offset(${round(j.offset, 5)})`);
        adds.push(`  ${call}${chain.join('')};`);
        reversedEncoders.forEach(id => adds.push(`  ${id}.reversed();`));
        if (encoderId && isNum(j.encZero) && j.encZero !== 0) adds.push(`  ${encoderId}.setZeroOffset(${round(j.encZero, 5)});   // calibrated zero`);
    });

    const busSetup = [];
    if (usage.spi) busSetup.push(`  Encoder::setSpiPins(${draft.spi.sck}, ${draft.spi.miso}, ${draft.spi.mosi});   // SCK, MISO, MOSI`);
    if (usage.i2c) busSetup.push(`  Encoder::setI2cPins(${draft.i2c.sda}, ${draft.i2c.scl});   // SDA, SCL`);
    const minimum = draft.joints.some(j => j.driver === 'servo') ? '0.4' : '0.3';
    const libraries = usage.can ? `DCLabRobot ${minimum}+ (Sketch > Include Library > Add .ZIP Library), ArduinoJson 7, autowp-mcp2515` : `DCLabRobot ${minimum}+ (Sketch > Include Library > Add .ZIP Library), ArduinoJson 7, autowp-mcp2515 (needed to compile, CAN unused)`;
    const sections = [busSetup, motorSetup, adds].filter(s => s.length).map(s => s.join('\n'));

    return `// Generated by DC_LAB Robotic Studio${robotName ? ` for "${robotName}"` : ''}
// Board: ${board.label}  (Tools > Board: ${board.key === 'esp32' ? 'ESP32 Dev Module' : board.key === 'esp32s3' ? 'ESP32S3 Dev Module' : 'ESP32C3 Dev Module'})
// Libraries: ${libraries}
//
// robot.update() streams every joint to the studio and runs its commands${usage.local ? ' and the 1 kHz motor PID' : ''}.
// Close the Arduino Serial Monitor before connecting the studio.

#include <DCLabRobot.h>

${decls.join('\n')}

void setup() {
  robot.begin(${draft.link.baud});
${sections.join('\n\n')}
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
