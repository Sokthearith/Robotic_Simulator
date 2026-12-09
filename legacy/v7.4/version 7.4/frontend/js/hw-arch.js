// Hardware architectures, motor types and motor-driver models (v7.4).
//
// Data-driven catalog for the "Joint hardware & wiring" panel of Hardware control:
//
//   ARCHITECTURES   how the MCU reaches the motor
//                   can        MCU <-> CAN transceiver <-> CAN bus <-> smart driver (ODrive) -> motor
//                   mcu_driver MCU GPIO / PWM pins -> motor driver -> motor (MCU reads the encoder, runs the PID)
//                   direct     MCU signal -> motor MODULE with a built-in driver (RC servo) - never a bare motor
//                   none       encoder only (passive / measured joint)
//   MOTOR_TYPES     bldc, stepper, dc, servo
//   DRIVER_MODELS   one entry per driver board: architecture, motor types, which DCLabRobot firmware
//                   path drives it (or null = not supported yet), logic / motor supply limits, the
//                   signals the MCU must provide (each mapped to a joint field), tie-offs, outputs,
//                   and the source of the data. Add a driver = add one entry (docs/ADDING_HARDWARE.md).
//
// A hardware joint keeps its existing firmware fields (driver, stepPin, dirPin, ...) - they are what
// toDeviceConfig sends to the board. The new fields only describe the hardware:
//   arch, motorType, driverModel, supplyV, levelShifter, motorFeedback, servo*, foc*, hall*
// Older drafts have none of them: ensureArch() derives them from `driver` (generic models with no new
// constraints), so every v7.3 configuration keeps working unchanged.
//
// No imports from hw-catalog.js (that module imports this one).

export const MCU_LOGIC_V = 3.3;          // ESP32 family: 3.3 V I/O, not 5 V tolerant

export const ARCHITECTURES = {
    can: {
        label: 'CAN motor driver',
        chain: ['MCU', 'CAN transceiver', 'CAN bus', 'Driver', 'Motor'],
        blurb: 'The MCU sends targets over CAN; a smart driver (ODrive / MKS ODrive Mini) runs the motor and reads its encoder.',
    },
    mcu_driver: {
        label: 'MCU-controlled driver',
        chain: ['MCU', 'GPIO / PWM', 'Driver', 'Motor'],
        blurb: 'MCU pins drive a motor driver (step/dir, H-bridge, 3-phase). The MCU reads the encoder and runs the PID.',
    },
    direct: {
        label: 'Direct (motor module)',
        chain: ['MCU', 'Signal', 'Motor module'],
        blurb: 'Only for motors with a driver built in, such as RC servos: the MCU sends a signal, a separate supply powers the motor.',
    },
    none: {
        label: 'Encoder only',
        chain: ['Encoder', 'MCU'],
        blurb: 'No motor - a measured (passive) joint.',
    },
};

export const MOTOR_TYPES = {
    bldc: { label: 'BLDC', blurb: 'Brushless, 3 phases - needs a FOC driver', needsDriver: true },
    stepper: { label: 'Stepper', blurb: 'Bipolar, 2 coils - needs a step/dir driver', needsDriver: true },
    dc: { label: 'Brushed DC', blurb: 'Needs an H-bridge and an encoder for position', needsDriver: true },
    servo: { label: 'RC servo', blurb: 'Driver and position loop inside - signal only', needsDriver: false },
};

// Why a motor type cannot be used with an architecture (null = it can)
export function motorBlockedReason(arch, motorType) {
    if (arch === 'none') return 'Encoder-only joints have no motor.';
    if (arch === 'direct' && MOTOR_TYPES[motorType]?.needsDriver) {
        return `A ${MOTOR_TYPES[motorType].label} motor cannot be connected to MCU pins: the pins give milliamps at 3.3 V. Use an MCU-controlled driver.`;
    }
    if (arch !== 'direct' && motorType === 'servo') return 'RC servos have their driver built in: choose the Direct architecture.';
    if (!DRIVER_MODELS.some(d => d.arch === arch && d.motors.includes(motorType) && !d.legacy)) {
        return `No ${ARCHITECTURES[arch].label.toLowerCase()} for ${MOTOR_TYPES[motorType].label} motors in the catalog yet (see docs/ADDING_HARDWARE.md).`;
    }
    return null;
}

// Signal kinds: what the MCU pin must be able to do
export const SIGNAL_KINDS = {
    pwm: { label: 'PWM / pulse output', output: true },
    digital: { label: 'Digital output', output: true },
    input: { label: 'Feedback input', output: false },
};

const POLOLU_A4988 = 'https://www.pololu.com/product/1182';
const POLOLU_DRV8825 = 'https://www.pololu.com/product/2133';
const POLOLU_TB6612 = 'https://www.pololu.com/product/0713';

const STEPDIR_SIGNALS = (enName = 'EN') => [
    { id: 'step', label: 'STEP', driverPin: 'STEP', kind: 'pwm', field: 'stepPin', required: true, note: 'one pulse per (micro)step' },
    { id: 'dir', label: 'DIR', driverPin: 'DIR', kind: 'digital', field: 'dirPin', required: true },
    { id: 'en', label: `${enName} (active LOW)`, driverPin: enName, kind: 'digital', field: 'enPin', required: false, note: 'optional - without it the driver is always on (tie it to GND)' },
];

const IN_IN_SIGNALS = (a, b) => [
    { id: 'in1', label: a, driverPin: a, kind: 'pwm', field: 'in1Pin', required: true, note: 'PWM forward' },
    { id: 'in2', label: b, driverPin: b, kind: 'pwm', field: 'in2Pin', required: true, note: 'PWM reverse' },
];

export const DRIVER_MODELS = [
    // ---------------------------------------------------------------- CAN
    {
        id: 'odrive', label: 'ODrive v3.x / MKS ODrive Mini (CAN)', vendor: 'ODrive Robotics / Makerbase',
        arch: 'can', motors: ['bldc'], firmware: { driver: 'odrive_can' },
        logic: null, motorSupply: null,
        supplyNote: 'Motor supply range depends on the board version (e.g. 24 V or 56 V ODrive v3.6) - check its documentation.',
        signals: [], usesCan: true,
        canPins: ['CANH', 'CANL', 'GND'],
        outputs: ['Phase A', 'Phase B', 'Phase C'],
        motorFeedback: {
            abz: { label: 'Incremental encoder A/B/Z → ODrive', pins: ['A', 'B', 'Z', '5V', 'GND'] },
            spi: { label: 'SPI absolute encoder → ODrive', pins: ['SCK', 'MISO', 'MOSI', 'CS', '3V3', 'GND'] },
            hall: { label: 'Hall sensors → ODrive', pins: ['Hall A', 'Hall B', 'Hall C', '5V', 'GND'] },
        },
        notes: ['Configure the motor, encoder and CAN node ID on the ODrive itself (odrivetool, firmware 0.5.x); DCLabRobot only talks to it over CAN.', 'Terminate both ends of the CAN bus with 120 Ω.'],
        source: 'https://docs.odriverobotics.com/v/0.5.6/can-protocol.html', verified: 'CAN interface (firmware 0.5.x)',
    },
    // ---------------------------------------------------------------- MCU-controlled: steppers
    {
        id: 'a4988', label: 'Pololu A4988 carrier', vendor: 'Pololu (Allegro A4988)',
        arch: 'mcu_driver', motors: ['stepper'], firmware: { driver: 'stepdir' },
        logic: { label: 'VDD 3-5.5 V', min: 3, max: 5.5, fromMcu: true, pin: 'VDD' },
        motorSupply: { min: 8, max: 35, pin: 'VMOT' },
        signals: STEPDIR_SIGNALS('EN'),
        tieOffs: [{ pin: 'RST ↔ SLP', to: 'connect together (RESET floats otherwise)' }, { pin: 'MS1-MS3', to: 'VDD / GND to choose microstepping' }],
        outputs: ['1A', '1B', '2A', '2B'],
        notes: ['Set the current limit (VREF) before connecting the motor.', 'Put a 100 µF capacitor across VMOT and GND, close to the board.'],
        source: POLOLU_A4988, verified: 'logic, motor supply, EN polarity',
    },
    {
        id: 'drv8825', label: 'Pololu DRV8825 carrier', vendor: 'Pololu (TI DRV8825)',
        arch: 'mcu_driver', motors: ['stepper'], firmware: { driver: 'stepdir' },
        logic: { label: 'no logic supply pin (internal regulator), 3.3 V / 5 V inputs', min: null, max: null, fromMcu: false, pin: null },
        motorSupply: { min: 8.2, max: 45, pin: 'VMOT' },
        signals: STEPDIR_SIGNALS('ENBL'),
        tieOffs: [{ pin: 'RST ↔ SLP', to: 'pull up / connect together so the driver is awake' }, { pin: 'M0-M2', to: 'choose microstepping' }],
        outputs: ['A1', 'A2', 'B1', 'B2'],
        notes: ['Set the current limit (VREF) before connecting the motor.', 'Put a 100 µF capacitor across VMOT and GND, close to the board.'],
        source: POLOLU_DRV8825, verified: 'motor supply, EN polarity, 3.3 V inputs',
    },
    {
        id: 'tmc2209', label: 'BIGTREETECH TMC2209 V1.3 (step/dir)', vendor: 'BIGTREETECH (Trinamic TMC2209)',
        arch: 'mcu_driver', motors: ['stepper'], firmware: { driver: 'stepdir' },
        logic: { label: 'VIO 3-5 V', min: 3, max: 5, fromMcu: true, pin: 'VIO' },
        motorSupply: { min: 5.5, max: 28, pin: 'VM' },
        signals: STEPDIR_SIGNALS('EN'),
        tieOffs: [{ pin: 'MS1, MS2', to: 'choose microstepping (UART not used)' }],
        outputs: ['Coil A', 'Coil A', 'Coil B', 'Coil B'],
        notes: ['Used in step/dir mode; the UART / DIAG pins are not used by DCLabRobot.', 'Check the coil terminal names on your module silkscreen.'],
        source: null, verified: 'logic, motor supply, EN polarity (BIGTREETECH TMC2209 V1.3 manual)',
    },
    // ---------------------------------------------------------------- MCU-controlled: brushed DC
    {
        id: 'tb6612fng', label: 'TB6612FNG carrier (channel A)', vendor: 'Pololu / SparkFun (Toshiba TB6612FNG)',
        arch: 'mcu_driver', motors: ['dc'], firmware: { driver: 'pwm_dc', dcMode: 'in_in' },
        logic: { label: 'VCC 2.7-5.5 V', min: 2.7, max: 5.5, fromMcu: true, pin: 'VCC' },
        motorSupply: { min: 4.5, max: 13.5, pin: 'VM' },
        signals: IN_IN_SIGNALS('AIN1', 'AIN2'),
        tieOffs: [{ pin: 'PWMA', to: 'VCC (full on; the speed PWM is on AIN1 / AIN2)' }, { pin: 'STBY', to: 'VCC (driver enabled)' }],
        outputs: ['AO1', 'AO2'],
        notes: ['DCLabRobot drives it in IN1/IN2 mode: PWM on AIN1 or AIN2, PWMA held high.'],
        source: POLOLU_TB6612, verified: 'logic, motor supply, STBY polarity',
    },
    {
        id: 'drv8871', label: 'Adafruit DRV8871 breakout', vendor: 'Adafruit (TI DRV8871)',
        arch: 'mcu_driver', motors: ['dc'], firmware: { driver: 'pwm_dc', dcMode: 'in_in' },
        logic: { label: 'no logic supply pin, 1.8-5.5 V inputs', min: null, max: null, fromMcu: false, pin: null },
        motorSupply: { min: 6.5, max: 45, pin: 'Power +' },
        signals: IN_IN_SIGNALS('IN1', 'IN2'),
        tieOffs: [],
        outputs: ['Motor +', 'Motor -'],
        notes: ['The current limit is set by the resistor on the breakout.'],
        source: 'https://www.adafruit.com/product/3190', verified: 'logic inputs, motor supply',
    },
    {
        id: 'md10c', label: 'Cytron MD10C (Rev 3)', vendor: 'Cytron',
        arch: 'mcu_driver', motors: ['dc'], firmware: { driver: 'pwm_dc', dcMode: 'pwm_dir' },
        logic: { label: '3.3 V and 5 V logic inputs', min: null, max: null, fromMcu: false, pin: null },
        motorSupply: { min: 5, max: 30, pin: 'Power +' },
        signals: [
            { id: 'pwm', label: 'PWM', driverPin: 'PWM', kind: 'pwm', field: 'pwmPin', required: true, note: 'speed' },
            { id: 'dir', label: 'DIR', driverPin: 'DIR', kind: 'digital', field: 'dirPin', required: true, note: 'direction' },
        ],
        tieOffs: [],
        outputs: ['Motor A', 'Motor B'],
        notes: ['Sign-magnitude PWM + DIR: DCLabRobot "PWM + DIR" mode.'],
        source: 'https://www.cytron.io/p-10amp-5v-30v-dc-motor-driver', verified: 'motor supply, 3.3 V logic',
    },
    {
        id: 'l298n', label: 'L298N dual H-bridge module (channel A)', vendor: 'generic module (ST L298)',
        arch: 'mcu_driver', motors: ['dc'], firmware: { driver: 'pwm_dc', dcMode: 'in_in' },
        logic: { label: 'VSS 5 V (L298 input high ≥ 2.3 V, so 3.3 V inputs work)', min: 4.5, max: 7, fromMcu: false, pin: '+5V', inputHighMin: 2.3 },
        motorSupply: { min: null, max: 46, pin: '+12V (VS)' },
        signals: IN_IN_SIGNALS('IN1', 'IN2'),
        tieOffs: [{ pin: 'ENA', to: 'keep the jumper fitted (channel enabled; PWM goes on IN1 / IN2)' }],
        outputs: ['OUT1', 'OUT2'],
        notes: ['The L298 is a bipolar bridge: expect about 2 V or more lost across it - prefer TB6612 / DRV8871 for small motors.', 'Module voltage limits depend on its 5 V regulator jumper - check your board.'],
        source: 'https://www.st.com/resource/en/datasheet/l298.pdf', verified: 'input threshold, VS max (chip)',
    },
    {
        id: 'bts7960', label: 'BTS7960 "IBT-2" 43 A module', vendor: 'generic module (Infineon BTS7960)',
        arch: 'mcu_driver', motors: ['dc'], firmware: { driver: 'pwm_dc', dcMode: 'in_in' },
        logic: { label: 'VCC 5 V (74HC244 buffer: input high ≥ 3.5 V)', min: 4.5, max: 5.5, fromMcu: false, pin: 'VCC', inputHighMin: 3.5 },
        motorSupply: { min: 6, max: 27, pin: 'B+' },
        signals: IN_IN_SIGNALS('RPWM', 'LPWM'),
        tieOffs: [{ pin: 'R_EN, L_EN', to: 'VCC (5 V) - both halves enabled' }],
        outputs: ['M+', 'M-'],
        notes: ['3.3 V MCU signals are below the buffer\'s 3.5 V input-high level: fit a 3.3 → 5 V level shifter (e.g. 74AHCT125).'],
        source: 'https://mechanics.ju.se/Mechatronics/BTS7960.html', verified: 'logic buffer and level, motor supply',
    },
    // ---------------------------------------------------------------- MCU-controlled: BLDC (catalog only)
    {
        id: 'simplefoc_mini', label: 'SimpleFOC Mini (DRV8313)', vendor: 'SimpleFOC',
        arch: 'mcu_driver', motors: ['bldc'], firmware: null,
        unsupported: 'Field-oriented control from the MCU is not in DCLabRobot yet: this joint can be planned and wired here, but not sent to the board. Use an ODrive (CAN) to run a BLDC today.',
        logic: { label: '3.3 V logic (board provides a 3.3 V output)', min: null, max: null, fromMcu: false, pin: null },
        motorSupply: { min: 8, max: 35, pin: 'VIN' },
        signals: [
            { id: 'in1', label: 'IN1 (phase A PWM)', driverPin: 'IN1', kind: 'pwm', field: 'foc1Pin', required: true },
            { id: 'in2', label: 'IN2 (phase B PWM)', driverPin: 'IN2', kind: 'pwm', field: 'foc2Pin', required: true },
            { id: 'in3', label: 'IN3 (phase C PWM)', driverPin: 'IN3', kind: 'pwm', field: 'foc3Pin', required: true },
            { id: 'en', label: 'EN', driverPin: 'EN', kind: 'digital', field: 'focEnPin', required: true },
            { id: 'ha', label: 'Hall A', driverPin: null, kind: 'input', field: 'hallA', required: false, feedback: true },
            { id: 'hb', label: 'Hall B', driverPin: null, kind: 'input', field: 'hallB', required: false, feedback: true },
            { id: 'hc', label: 'Hall C', driverPin: null, kind: 'input', field: 'hallC', required: false, feedback: true },
        ],
        tieOffs: [{ pin: 'nRT, nSLP', to: 'high (driver awake) - see the SimpleFOC docs' }],
        outputs: ['M1 (A)', 'M2 (B)', 'M3 (C)'],
        notes: ['Hall sensors (if used) are read by the MCU.'],
        source: 'https://docs.simplefoc.com/simplefocmini', verified: 'pinout, supply',
    },
    // ---------------------------------------------------------------- direct: RC servos
    {
        id: 'servo_sg90', label: 'TowerPro SG90 micro servo', vendor: 'TowerPro',
        arch: 'direct', motors: ['servo'], firmware: { driver: 'servo' },
        logic: null,
        motorSupply: { min: 4.8, max: 6, pin: 'V+ (red)' },
        signals: [{ id: 'sig', label: 'Signal (50 Hz pulse)', driverPin: 'Signal (orange)', kind: 'pwm', field: 'servoPin', required: true }],
        servo: { minUs: 500, maxUs: 2400, rangeDeg: 180 },
        tieOffs: [{ pin: 'GND (brown)', to: 'common ground with the MCU' }],
        outputs: [],
        notes: ['Power it from a separate 5-6 V supply, never from the MCU 3.3 V / 5 V pins.', 'A 3.3 V signal is not specified by the datasheet; most servos accept it - use a level shifter if it jitters.'],
        source: 'https://servodatabase.com/servo/towerpro/sg90', verified: 'supply, 20 ms period, pulse range',
    },
    {
        id: 'servo_mg996r', label: 'TowerPro MG996R servo', vendor: 'TowerPro',
        arch: 'direct', motors: ['servo'], firmware: { driver: 'servo' },
        logic: null,
        motorSupply: { min: 4.8, max: 6.6, pin: 'V+ (red)' },
        signals: [{ id: 'sig', label: 'Signal (50 Hz pulse)', driverPin: 'Signal (orange)', kind: 'pwm', field: 'servoPin', required: true }],
        servo: { minUs: 500, maxUs: 2400, rangeDeg: 180 },
        tieOffs: [{ pin: 'GND (brown)', to: 'common ground with the MCU' }],
        outputs: [],
        notes: ['Stall current is over 1 A: use a supply rated for it, not the MCU board.', 'A 3.3 V signal is not specified by the datasheet; most servos accept it - use a level shifter if it jitters.'],
        source: 'https://towerpro.com.tw/product/mg996r/', verified: 'supply, 20 ms period, pulse range',
    },
    {
        id: 'servo_generic', label: 'RC servo (generic)', vendor: 'any 3-wire hobby servo',
        arch: 'direct', motors: ['servo'], firmware: { driver: 'servo' }, generic: true,
        logic: null, motorSupply: null,
        signals: [{ id: 'sig', label: 'Signal (50 Hz pulse)', driverPin: 'Signal', kind: 'pwm', field: 'servoPin', required: true }],
        servo: { minUs: 1000, maxUs: 2000, rangeDeg: 90 },
        tieOffs: [{ pin: 'GND', to: 'common ground with the MCU' }],
        outputs: [],
        notes: ['Enter the supply range and pulse limits from your servo\'s datasheet.'],
        source: null, verified: false,
    },
    // ---------------------------------------------------------------- legacy (configs made before v7.4)
    {
        id: 'stepdir_generic', label: 'Step/Dir stepper driver (generic)', vendor: 'any step/dir driver',
        arch: 'mcu_driver', motors: ['stepper'], firmware: { driver: 'stepdir' }, legacy: true,
        logic: null, motorSupply: null, signals: STEPDIR_SIGNALS('EN'), tieOffs: [], outputs: ['Coil A', 'Coil A', 'Coil B', 'Coil B'],
        notes: ['Generic entry (configurations made before v7.4): pick your exact driver to get its limits checked.'],
        source: null, verified: false,
    },
    {
        id: 'hbridge_pwm_dir', label: 'H-bridge, PWM + DIR (generic)', vendor: 'any PWM/DIR H-bridge',
        arch: 'mcu_driver', motors: ['dc'], firmware: { driver: 'pwm_dc', dcMode: 'pwm_dir' }, legacy: true,
        logic: null, motorSupply: null,
        signals: [
            { id: 'pwm', label: 'PWM', driverPin: 'PWM', kind: 'pwm', field: 'pwmPin', required: true },
            { id: 'dir', label: 'DIR', driverPin: 'DIR', kind: 'digital', field: 'dirPin', required: true },
            { id: 'en', label: 'EN', driverPin: 'EN', kind: 'digital', field: 'enPin', required: false },
        ],
        tieOffs: [], outputs: ['Motor +', 'Motor -'],
        notes: ['Generic entry (configurations made before v7.4): pick your exact driver to get its limits checked.'],
        source: null, verified: false,
    },
    {
        id: 'hbridge_in_in', label: 'H-bridge, IN1 + IN2 (generic)', vendor: 'any IN/IN H-bridge',
        arch: 'mcu_driver', motors: ['dc'], firmware: { driver: 'pwm_dc', dcMode: 'in_in' }, legacy: true,
        logic: null, motorSupply: null, signals: IN_IN_SIGNALS('IN1', 'IN2'), tieOffs: [], outputs: ['Motor +', 'Motor -'],
        notes: ['Generic entry (configurations made before v7.4): pick your exact driver to get its limits checked.'],
        source: null, verified: false,
    },
];

export const driverModel = id => DRIVER_MODELS.find(d => d.id === id) || null;

export function compatibleDrivers(arch, motorType) {
    return DRIVER_MODELS.filter(d => d.arch === arch && d.motors.includes(motorType));
}

// Every joint field a signal can map to (pins), and the hardware-only fields
export const SIGNAL_FIELDS = ['stepPin', 'dirPin', 'enPin', 'pwmPin', 'in1Pin', 'in2Pin', 'servoPin', 'foc1Pin', 'foc2Pin', 'foc3Pin', 'focEnPin', 'hallA', 'hallB', 'hallC'];
export const ARCH_NUMERIC_FIELDS = ['servoPin', 'servoMinUs', 'servoMaxUs', 'servoRangeDeg', 'supplyV', 'foc1Pin', 'foc2Pin', 'foc3Pin', 'focEnPin', 'hallA', 'hallB', 'hallC'];

export const ARCH_DEFAULTS = {
    arch: 'can', motorType: 'bldc', driverModel: 'odrive',
    supplyV: null, levelShifter: false, motorFeedback: 'abz',
    servoPin: null, servoMinUs: 1000, servoMaxUs: 2000, servoRangeDeg: 90,
    foc1Pin: null, foc2Pin: null, foc3Pin: null, focEnPin: null, hallA: null, hallB: null, hallC: null,
};

// The generic catalog entry that matches a joint's firmware driver (migration of older drafts)
export function legacyModelFor(joint) {
    if (joint.driver === 'odrive_can') return 'odrive';
    if (joint.driver === 'stepdir') return 'stepdir_generic';
    if (joint.driver === 'pwm_dc') return joint.dcMode === 'in_in' ? 'hbridge_in_in' : 'hbridge_pwm_dir';
    if (joint.driver === 'servo') return 'servo_generic';
    return null;
}

function firmwareMatches(model, joint) {
    if (!model?.firmware) return joint.driver === 'none';
    if (model.firmware.driver !== joint.driver) return false;
    return !model.firmware.dcMode || model.firmware.dcMode === joint.dcMode;
}

// Fill in the hardware description of a joint (in place). Idempotent; keeps a chosen model when it
// still matches the firmware driver, otherwise falls back to the generic entry for that driver.
export function ensureArch(joint) {
    for (const [key, value] of Object.entries(ARCH_DEFAULTS)) {
        if (joint[key] === undefined) joint[key] = value;
    }
    const current = driverModel(joint.driverModel);
    if (current && firmwareMatches(current, joint)) {
        if (!joint.arch) joint.arch = current.arch;
        if (!joint.motorType) joint.motorType = current.motors[0];   // fill only: contradictions are reported by validation
        return joint;
    }
    if (current && !current.firmware && joint.driver === 'none') return joint;   // planned (unsupported) driver
    if (joint.driver === 'none') {
        joint.arch = 'none';
        joint.motorType = null;
        joint.driverModel = null;
        return joint;
    }
    const legacy = driverModel(legacyModelFor(joint));
    joint.driverModel = legacy?.id || null;
    joint.arch = legacy?.arch || 'none';
    joint.motorType = legacy?.motors[0] || null;
    return joint;
}

// Select a driver model: sets the firmware fields the board needs (driver, dcMode) and sensible defaults
export function applyDriverModel(joint, id) {
    const model = driverModel(id);
    if (!model) return joint;
    joint.driverModel = model.id;
    joint.arch = model.arch;
    if (!model.motors.includes(joint.motorType)) joint.motorType = model.motors[0];
    const fw = model.firmware;
    joint.driver = fw ? fw.driver : 'none';
    if (fw?.dcMode) joint.dcMode = fw.dcMode;
    if (fw?.driver === 'stepdir' && !(joint.spr > 0)) joint.spr = 3200;
    if (fw?.driver === 'pwm_dc') {
        if (!(joint.pwmHz > 0)) joint.pwmHz = 20000;
        if (!joint.mencType || joint.mencType === 'none') joint.mencType = 'quadrature';   // a DC motor needs feedback
    }
    if (fw?.driver === 'servo') {
        joint.mencType = 'none';
        joint.fb = 'motor';
        if (model.servo) {
            joint.servoMinUs = Math.max(model.servo.minUs, Math.min(joint.servoMinUs ?? 1000, model.servo.maxUs));
            joint.servoMaxUs = Math.min(model.servo.maxUs, Math.max(joint.servoMaxUs ?? 2000, model.servo.minUs));
        }
    }
    if (['stepdir', 'pwm_dc', 'odrive_can', 'servo'].includes(joint.driver) && joint.encoder === 'none') joint.encoder = 'driver';
    if (!fw && ['driver', 'none'].includes(joint.encoder)) joint.encoder = 'quadrature';
    return joint;
}

export function setArchitecture(joint, arch) {
    if (!ARCHITECTURES[arch]) return joint;
    if (arch === 'none') {
        joint.arch = 'none';
        joint.motorType = null;
        joint.driverModel = null;
        joint.driver = 'none';
        if (['driver', 'none'].includes(joint.encoder)) joint.encoder = 'quadrature';
        return joint;
    }
    joint.arch = arch;
    // keep the motor type when the new architecture has a firmware-supported driver for it
    const supported = type => compatibleDrivers(arch, type).some(d => d.firmware && !d.legacy);
    const fallback = { can: 'bldc', mcu_driver: 'stepper', direct: 'servo' }[arch];
    const keep = joint.motorType && !motorBlockedReason(arch, joint.motorType) && supported(joint.motorType);
    return setMotorType(joint, keep ? joint.motorType : fallback);
}

export function setMotorType(joint, motorType) {
    joint.motorType = motorType;
    if (motorBlockedReason(joint.arch, motorType)) return joint;
    const current = driverModel(joint.driverModel);
    if (current && current.arch === joint.arch && current.motors.includes(motorType)) return applyDriverModel(joint, current.id);
    const first = compatibleDrivers(joint.arch, motorType).find(d => !d.legacy);
    return first ? applyDriverModel(joint, first.id) : joint;
}

// Table "Motor driver" select changed the firmware driver directly: keep the description in step
export function syncArchFromDriver(joint) {
    const current = driverModel(joint.driverModel);
    if (current && firmwareMatches(current, joint)) return joint;
    joint.driverModel = null;
    return ensureArch(joint);
}

// Signals the MCU must provide for this joint, with the current pin of each
export function jointSignals(joint) {
    const model = driverModel(joint.driverModel);
    if (!model || joint.arch === 'none') return [];
    return model.signals.map(s => ({ ...s, pin: joint[s.field] ?? null }));
}

const isNum = v => typeof v === 'number' && Number.isFinite(v);

// Architecture checks for every joint. report(level, field, text) with level 'error' | 'warning' | 'info'.
// Pin existence / conflicts of the firmware pins are checked by validateDraft; this adds the
// hardware rules: compatible combination, firmware support, logic levels, supply range, servo limits,
// and the pins only this panel knows (servo, FOC, hall).
export function validateArchitecture(draft, board, report, claim) {
    draft.joints.forEach((joint, i) => {
        ensureArch(joint);
        const label = `Joint ${i + 1} "${joint.name}"`;
        const arch = joint.arch;
        if (!ARCHITECTURES[arch]) {
            report('error', `j${i}.arch`, `${label}: unknown architecture "${arch}".`);
            return;
        }
        if (arch === 'none') return;
        const blocked = motorBlockedReason(arch, joint.motorType);
        if (blocked) {
            report('error', `j${i}.motorType`, `${label}: ${blocked}`);
            return;
        }
        const model = driverModel(joint.driverModel);
        if (!model) {
            report('error', `j${i}.driverModel`, `${label}: choose a driver for the ${MOTOR_TYPES[joint.motorType].label} motor.`);
            return;
        }
        if (model.arch !== arch || !model.motors.includes(joint.motorType)) {
            report('error', `j${i}.driverModel`, `${label}: ${model.label} does not fit a ${MOTOR_TYPES[joint.motorType].label} motor on a ${ARCHITECTURES[arch].label.toLowerCase()}.`);
            return;
        }
        if (!model.firmware) {
            report('error', `j${i}.driverModel`, `${label}: ${model.unsupported || `${model.label} is not supported by the DCLabRobot firmware yet.`}`);
        }
        // pins only this panel knows (the firmware pins are claimed in validateDraft)
        model.signals.filter(s => ['servoPin', 'foc1Pin', 'foc2Pin', 'foc3Pin', 'focEnPin', 'hallA', 'hallB', 'hallC'].includes(s.field)).forEach(s => {
            claim(joint[s.field], SIGNAL_KINDS[s.kind].output, `${label} ${s.label}`, `j${i}.${s.field}`, !s.required);
        });
        // logic level: 3.3 V MCU outputs vs the driver's input-high threshold
        if (model.logic?.inputHighMin && model.logic.inputHighMin > MCU_LOGIC_V * 0.9 && !joint.levelShifter) {
            report('error', `j${i}.levelShifter`, `${label}: ${model.label} needs at least ${model.logic.inputHighMin} V for a logic HIGH; the MCU gives ${MCU_LOGIC_V} V. Fit a 3.3 → 5 V level shifter, then tick "level shifter fitted".`);
        }
        if (model.logic && model.logic.min > MCU_LOGIC_V && !model.logic.fromMcu) {
            report('info', `j${i}.logic`, `${label}: power the ${model.label} logic (${model.logic.pin}) from 5 V, not from the MCU 3.3 V pin.`);
        }
        // motor supply range
        if (isNum(joint.supplyV)) {
            const range = model.motorSupply;
            if (joint.supplyV <= 0) report('error', `j${i}.supplyV`, `${label}: supply voltage must be > 0 V.`);
            else if (range && isNum(range.max) && joint.supplyV > range.max) report('error', `j${i}.supplyV`, `${label}: ${joint.supplyV} V is above the ${model.label} limit of ${range.max} V (${range.pin}).`);
            else if (range && isNum(range.min) && joint.supplyV < range.min) report('error', `j${i}.supplyV`, `${label}: ${joint.supplyV} V is below the ${model.label} minimum of ${range.min} V (${range.pin}).`);
        } else if (model.motorSupply) {
            report('warning', `j${i}.supplyV`, `${label}: enter the motor supply voltage to check it against the ${model.label} range (${rangeText(model.motorSupply)}).`);
        }
        if (joint.motorType === 'servo') {
            const min = Number(joint.servoMinUs);
            const max = Number(joint.servoMaxUs);
            const limits = model.servo || { minUs: 400, maxUs: 2600 };
            if (!(min > 0 && max > min)) report('error', `j${i}.servoMinUs`, `${label}: servo pulse must have min < max (µs).`);
            else if (min < limits.minUs || max > limits.maxUs) report('error', `j${i}.servoMaxUs`, `${label}: pulse ${min}-${max} µs is outside the ${model.label} range ${limits.minUs}-${limits.maxUs} µs.`);
            if (!(Number(joint.servoRangeDeg) > 0 && Number(joint.servoRangeDeg) <= 360)) report('error', `j${i}.servoRangeDeg`, `${label}: servo travel must be 1-360°.`);
            if (joint.mencType && joint.mencType !== 'none') report('error', `j${i}.mencType`, `${label}: an RC servo closes its loop inside - remove the motor encoder (a joint encoder can still measure it).`);
            if (joint.fb === 'joint') report('error', `j${i}.fb`, `${label}: an RC servo cannot follow an external encoder.`);
        }
        if (model.legacy) report('info', `j${i}.driverModel`, `${label}: generic ${model.label.toLowerCase()} - pick your exact driver in "Joint hardware & wiring" to check its voltages.`);
    });
}

export function rangeText(range) {
    if (!range) return 'see the datasheet';
    if (isNum(range.min) && isNum(range.max)) return `${range.min}-${range.max} V`;
    if (isNum(range.max)) return `up to ${range.max} V`;
    return 'see the datasheet';
}
