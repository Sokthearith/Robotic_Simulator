/**
 * P6-T10: the hardware setup's model (`src/editor/hardware/model.ts`): the
 * options it offers (the catalog, or what a connected device reports), the
 * profile it builds (the owner's bench equals the backend's golden profile),
 * and where the backend's problems go on the page. The UI code names no board.
 */
import { readFileSync, readdirSync } from 'node:fs';
import { describe, expect, it } from 'vitest';
import type { CapabilitiesJson, HardwareCatalogJson } from '../../src/api/messages';
import {
  addBoard,
  buildProfile,
  channelCaps,
  channelChoices,
  driverChoices,
  encoderChoices,
  followDevices,
  initialState,
  jointPinRoles,
  linkDevice,
  localProblems,
  motorType,
  numberOrText,
  pinLabel,
  removeBoard,
  routeProblem,
  setBoardId,
  setCanBackend,
  setJointBoard,
  setJointChannel,
  setJointDriver,
  tally,
  transportOf,
  updateBoard,
  updateJoint,
  type JointInfo,
  type LiveDevice,
  type SetupState,
} from '../../src/editor/hardware/model';

/** `GET /api/editor/hardware/catalog` (P6-T9), five of its boards. */
const CATALOG = JSON.parse(String.raw`{"boards":[{"id":"esp32_devkit","title":"ESP32 DevKit (ESP32-WROOM-32)","family":"esp32","simple_api":"tested","sketch":true,"arduino_board":"ESP32 Dev Module","links":["usb","wifi"],"can_backends":["twai","mcp2515"],"pin_checks":true,"defaults":{"spi":{"sck":18,"miso":19,"mosi":23},"i2c":{"sda":21,"scl":22},"twai":{"tx":5,"rx":4},"mcp2515":{"cs":5}},"doc":"docs/ARDUINO_API.md","notes":"The board the simple Arduino API is built for in CI (esp32_easy_example).","pins":[{"pin":0,"name":"GPIO 0","roles":["strapping"],"warning":"a boot strapping pin (it must be high at boot, or the board waits for a download)"},{"pin":1,"name":"GPIO 1","roles":["reserved"],"reserved":"the USB serial port's TX (the link to the computer)","warning":"the USB serial port's TX (the link to the computer)"},{"pin":2,"name":"GPIO 2","roles":["strapping"],"warning":"a strapping pin (it must be low or floating at boot)"},{"pin":3,"name":"GPIO 3","roles":["reserved"],"reserved":"the USB serial port's RX (the link to the computer)","warning":"the USB serial port's RX (the link to the computer)"},{"pin":4,"name":"GPIO 4","roles":["twai_rx"]},{"pin":5,"name":"GPIO 5","roles":["twai_tx","mcp2515_cs","strapping"],"warning":"a strapping pin (SDIO timing at boot); fine for a chip-select, which idles high"},{"pin":6,"name":"GPIO 6","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":7,"name":"GPIO 7","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":8,"name":"GPIO 8","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":9,"name":"GPIO 9","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":10,"name":"GPIO 10","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":11,"name":"GPIO 11","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":12,"name":"GPIO 12","roles":["strapping"],"warning":"a strapping pin (it sets the flash voltage); a pull-up on it can stop the board booting"},{"pin":13,"name":"GPIO 13","roles":[]},{"pin":14,"name":"GPIO 14","roles":[]},{"pin":15,"name":"GPIO 15","roles":["strapping"],"warning":"a strapping pin (boot messages); keep it free of pull-downs"},{"pin":16,"name":"GPIO 16","roles":[]},{"pin":17,"name":"GPIO 17","roles":[]},{"pin":18,"name":"GPIO 18","roles":["spi_sck"]},{"pin":19,"name":"GPIO 19","roles":["spi_miso"]},{"pin":21,"name":"GPIO 21","roles":["i2c_sda"]},{"pin":22,"name":"GPIO 22","roles":["i2c_scl"]},{"pin":23,"name":"GPIO 23","roles":["spi_mosi"]},{"pin":25,"name":"GPIO 25","roles":[]},{"pin":26,"name":"GPIO 26","roles":[]},{"pin":27,"name":"GPIO 27","roles":[]},{"pin":32,"name":"GPIO 32","roles":[]},{"pin":33,"name":"GPIO 33","roles":[]},{"pin":34,"name":"GPIO 34","roles":["input_only"]},{"pin":35,"name":"GPIO 35","roles":["input_only"]},{"pin":36,"name":"GPIO 36","roles":["input_only"]},{"pin":37,"name":"GPIO 37","roles":["input_only"]},{"pin":38,"name":"GPIO 38","roles":["input_only"]},{"pin":39,"name":"GPIO 39","roles":["input_only"]}]},{"id":"firebeetle2_esp32e","title":"FireBeetle 2 ESP32-E (DFRobot)","family":"esp32","simple_api":"tested","sketch":true,"arduino_board":"ESP32 Dev Module","links":["usb","wifi"],"can_backends":["twai","mcp2515"],"pin_checks":true,"defaults":{"spi":{"sck":18,"miso":19,"mosi":23},"i2c":{"sda":21,"scl":22},"twai":{"tx":5,"rx":4},"mcp2515":{"cs":5}},"doc":"docs/boards/esp32-can-odrive.md","notes":"The owner's bench board: an ESP32-WROOM-32E module, so the same GPIOs and rules as the ESP32 DevKit. Not every GPIO is on its header: check DFRobot's pinout before you wire.","pins":[{"pin":0,"name":"GPIO 0","roles":["strapping"],"warning":"a boot strapping pin (it must be high at boot, or the board waits for a download)"},{"pin":1,"name":"GPIO 1","roles":["reserved"],"reserved":"the USB serial port's TX (the link to the computer)","warning":"the USB serial port's TX (the link to the computer)"},{"pin":2,"name":"GPIO 2","roles":["strapping"],"warning":"a strapping pin (it must be low or floating at boot)"},{"pin":3,"name":"GPIO 3","roles":["reserved"],"reserved":"the USB serial port's RX (the link to the computer)","warning":"the USB serial port's RX (the link to the computer)"},{"pin":4,"name":"GPIO 4","roles":["twai_rx"]},{"pin":5,"name":"GPIO 5","roles":["twai_tx","mcp2515_cs","strapping"],"warning":"a strapping pin (SDIO timing at boot); fine for a chip-select, which idles high"},{"pin":6,"name":"GPIO 6","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":7,"name":"GPIO 7","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":8,"name":"GPIO 8","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":9,"name":"GPIO 9","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":10,"name":"GPIO 10","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":11,"name":"GPIO 11","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":12,"name":"GPIO 12","roles":["strapping"],"warning":"a strapping pin (it sets the flash voltage); a pull-up on it can stop the board booting"},{"pin":13,"name":"GPIO 13","roles":[]},{"pin":14,"name":"GPIO 14","roles":[]},{"pin":15,"name":"GPIO 15","roles":["strapping"],"warning":"a strapping pin (boot messages); keep it free of pull-downs"},{"pin":16,"name":"GPIO 16","roles":[]},{"pin":17,"name":"GPIO 17","roles":[]},{"pin":18,"name":"GPIO 18","roles":["spi_sck"]},{"pin":19,"name":"GPIO 19","roles":["spi_miso"]},{"pin":21,"name":"GPIO 21","roles":["i2c_sda"]},{"pin":22,"name":"GPIO 22","roles":["i2c_scl"]},{"pin":23,"name":"GPIO 23","roles":["spi_mosi"]},{"pin":25,"name":"GPIO 25","roles":[]},{"pin":26,"name":"GPIO 26","roles":[]},{"pin":27,"name":"GPIO 27","roles":[]},{"pin":32,"name":"GPIO 32","roles":[]},{"pin":33,"name":"GPIO 33","roles":[]},{"pin":34,"name":"GPIO 34","roles":["input_only"]},{"pin":35,"name":"GPIO 35","roles":["input_only"]},{"pin":36,"name":"GPIO 36","roles":["input_only"]},{"pin":37,"name":"GPIO 37","roles":["input_only"]},{"pin":38,"name":"GPIO 38","roles":["input_only"]},{"pin":39,"name":"GPIO 39","roles":["input_only"]}]},{"id":"esp32_s3_devkitc","title":"ESP32-S3 (DevKitC-1 and USB-C boards)","family":"esp32s3","simple_api":"untested","sketch":true,"arduino_board":"ESP32S3 Dev Module","links":["usb","wifi"],"can_backends":["twai"],"pin_checks":true,"defaults":{"spi":{"sck":12,"miso":13,"mosi":11},"i2c":{"sda":8,"scl":9},"twai":{"tx":5,"rx":4},"mcp2515":{"cs":10}},"doc":null,"notes":"The simple Arduino API should build for it but isn't tested yet. CAN: TWAI with a transceiver only, since the simple API wires an MCP2515 to GPIO 18, 19 and 23, the ESP32's SPI pins (this chip has no GPIO 23).","pins":[{"pin":0,"name":"GPIO 0","roles":["strapping"],"warning":"a boot strapping pin"},{"pin":1,"name":"GPIO 1","roles":[]},{"pin":2,"name":"GPIO 2","roles":[]},{"pin":3,"name":"GPIO 3","roles":["strapping"],"warning":"a strapping pin"},{"pin":4,"name":"GPIO 4","roles":["twai_rx"]},{"pin":5,"name":"GPIO 5","roles":["twai_tx"]},{"pin":6,"name":"GPIO 6","roles":[]},{"pin":7,"name":"GPIO 7","roles":[]},{"pin":8,"name":"GPIO 8","roles":["i2c_sda"]},{"pin":9,"name":"GPIO 9","roles":["i2c_scl"]},{"pin":10,"name":"GPIO 10","roles":["mcp2515_cs"]},{"pin":11,"name":"GPIO 11","roles":["spi_mosi"]},{"pin":12,"name":"GPIO 12","roles":["spi_sck"]},{"pin":13,"name":"GPIO 13","roles":["spi_miso"]},{"pin":14,"name":"GPIO 14","roles":[]},{"pin":15,"name":"GPIO 15","roles":[]},{"pin":16,"name":"GPIO 16","roles":[]},{"pin":17,"name":"GPIO 17","roles":[]},{"pin":18,"name":"GPIO 18","roles":[]},{"pin":19,"name":"GPIO 19","roles":[],"warning":"native USB D- (in use when Serial is the USB-C port)"},{"pin":20,"name":"GPIO 20","roles":[],"warning":"native USB D+ (in use when Serial is the USB-C port)"},{"pin":21,"name":"GPIO 21","roles":[]},{"pin":26,"name":"GPIO 26","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":27,"name":"GPIO 27","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":28,"name":"GPIO 28","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":29,"name":"GPIO 29","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":30,"name":"GPIO 30","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":31,"name":"GPIO 31","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":32,"name":"GPIO 32","roles":["reserved"],"reserved":"used by the flash chip","warning":"used by the flash chip"},{"pin":33,"name":"GPIO 33","roles":[],"warning":"used by the PSRAM on octal-PSRAM modules (N8R8, N16R8)"},{"pin":34,"name":"GPIO 34","roles":[],"warning":"used by the PSRAM on octal-PSRAM modules (N8R8, N16R8)"},{"pin":35,"name":"GPIO 35","roles":[],"warning":"used by the PSRAM on octal-PSRAM modules (N8R8, N16R8)"},{"pin":36,"name":"GPIO 36","roles":[],"warning":"used by the PSRAM on octal-PSRAM modules (N8R8, N16R8)"},{"pin":37,"name":"GPIO 37","roles":[],"warning":"used by the PSRAM on octal-PSRAM modules (N8R8, N16R8)"},{"pin":38,"name":"GPIO 38","roles":[]},{"pin":39,"name":"GPIO 39","roles":[]},{"pin":40,"name":"GPIO 40","roles":[]},{"pin":41,"name":"GPIO 41","roles":[]},{"pin":42,"name":"GPIO 42","roles":[]},{"pin":43,"name":"GPIO 43","roles":[],"warning":"UART0 TX (in use when Serial is the USB-UART port)"},{"pin":44,"name":"GPIO 44","roles":[],"warning":"UART0 RX (in use when Serial is the USB-UART port)"},{"pin":45,"name":"GPIO 45","roles":["strapping"],"warning":"a strapping pin"},{"pin":46,"name":"GPIO 46","roles":["strapping"],"warning":"a strapping pin"},{"pin":47,"name":"GPIO 47","roles":[]},{"pin":48,"name":"GPIO 48","roles":[]}]},{"id":"arduino_mega2560","title":"Arduino Mega 2560","family":"avr","simple_api":"no","sketch":false,"arduino_board":"Arduino Mega or Mega 2560","links":["usb"],"can_backends":[],"pin_checks":true,"defaults":{"spi":{"sck":52,"miso":50,"mosi":51},"i2c":{"sda":20,"scl":21}},"doc":"docs/boards/arduino-mega2560.md","notes":"Pins 54 to 69 are A0 to A15. Encoders need interrupt pins (2, 3, 18, 19, 20, 21). Its firmware is the arduino_mega2560 build; the simple Arduino API doesn't run on it.","pins":[{"pin":0,"name":"pin 0","roles":["reserved"],"reserved":"the USB serial port's RX (the link to the computer)","warning":"the USB serial port's RX (the link to the computer)"},{"pin":1,"name":"pin 1","roles":["reserved"],"reserved":"the USB serial port's TX (the link to the computer)","warning":"the USB serial port's TX (the link to the computer)"},{"pin":2,"name":"pin 2","roles":["encoder"]},{"pin":3,"name":"pin 3","roles":["encoder"]},{"pin":4,"name":"pin 4","roles":[]},{"pin":5,"name":"pin 5","roles":[]},{"pin":6,"name":"pin 6","roles":[]},{"pin":7,"name":"pin 7","roles":[]},{"pin":8,"name":"pin 8","roles":[]},{"pin":9,"name":"pin 9","roles":[]},{"pin":10,"name":"pin 10","roles":[]},{"pin":11,"name":"pin 11","roles":[]},{"pin":12,"name":"pin 12","roles":[]},{"pin":13,"name":"pin 13","roles":[],"warning":"the onboard LED"},{"pin":14,"name":"pin 14","roles":[]},{"pin":15,"name":"pin 15","roles":[]},{"pin":16,"name":"pin 16","roles":[]},{"pin":17,"name":"pin 17","roles":[]},{"pin":18,"name":"pin 18","roles":["encoder"]},{"pin":19,"name":"pin 19","roles":["encoder"]},{"pin":20,"name":"pin 20","roles":["encoder","i2c_sda"]},{"pin":21,"name":"pin 21","roles":["encoder","i2c_scl"]},{"pin":22,"name":"pin 22","roles":[]},{"pin":23,"name":"pin 23","roles":[]},{"pin":24,"name":"pin 24","roles":[]},{"pin":25,"name":"pin 25","roles":[]},{"pin":26,"name":"pin 26","roles":[]},{"pin":27,"name":"pin 27","roles":[]},{"pin":28,"name":"pin 28","roles":[]},{"pin":29,"name":"pin 29","roles":[]},{"pin":30,"name":"pin 30","roles":[]},{"pin":31,"name":"pin 31","roles":[]},{"pin":32,"name":"pin 32","roles":[]},{"pin":33,"name":"pin 33","roles":[]},{"pin":34,"name":"pin 34","roles":[]},{"pin":35,"name":"pin 35","roles":[]},{"pin":36,"name":"pin 36","roles":[]},{"pin":37,"name":"pin 37","roles":[]},{"pin":38,"name":"pin 38","roles":[]},{"pin":39,"name":"pin 39","roles":[]},{"pin":40,"name":"pin 40","roles":[]},{"pin":41,"name":"pin 41","roles":[]},{"pin":42,"name":"pin 42","roles":[]},{"pin":43,"name":"pin 43","roles":[]},{"pin":44,"name":"pin 44","roles":[]},{"pin":45,"name":"pin 45","roles":[]},{"pin":46,"name":"pin 46","roles":[]},{"pin":47,"name":"pin 47","roles":[]},{"pin":48,"name":"pin 48","roles":[]},{"pin":49,"name":"pin 49","roles":[]},{"pin":50,"name":"pin 50","roles":["spi_miso"]},{"pin":51,"name":"pin 51","roles":["spi_mosi"]},{"pin":52,"name":"pin 52","roles":["spi_sck"]},{"pin":53,"name":"pin 53","roles":[]},{"pin":54,"name":"pin 54","roles":[]},{"pin":55,"name":"pin 55","roles":[]},{"pin":56,"name":"pin 56","roles":[]},{"pin":57,"name":"pin 57","roles":[]},{"pin":58,"name":"pin 58","roles":[]},{"pin":59,"name":"pin 59","roles":[]},{"pin":60,"name":"pin 60","roles":[]},{"pin":61,"name":"pin 61","roles":[]},{"pin":62,"name":"pin 62","roles":[]},{"pin":63,"name":"pin 63","roles":[]},{"pin":64,"name":"pin 64","roles":[]},{"pin":65,"name":"pin 65","roles":[]},{"pin":66,"name":"pin 66","roles":[]},{"pin":67,"name":"pin 67","roles":[]},{"pin":68,"name":"pin 68","roles":[]},{"pin":69,"name":"pin 69","roles":[]}]},{"id":"stm32_nucleo_f446re","title":"STM32 Nucleo-F446RE","family":"stm32","simple_api":"no","sketch":false,"arduino_board":"Nucleo-64 (board part number Nucleo F446RE)","links":["usb"],"can_backends":[],"pin_checks":false,"defaults":{},"doc":"docs/boards/stm32-nucleo-f446re.md","notes":"Its pins have port names (PB10), which this catalog doesn't hold yet, so they aren't checked. Its firmware is the stm32_nucleo_f446re build; the simple Arduino API doesn't run on it.","pins":[]}],"links":[{"id":"usb","title":"USB cable","notes":"The protocol over the board's USB serial port, 921600 baud by default."},{"id":"wifi","title":"Wi-Fi","notes":"The board joins your network and listens on TCP port 5757; the USB serial port shows its address. Anyone on the network can connect: use one you trust."}],"can_backends":[{"id":"twai","title":"The ESP32's own CAN (TWAI) + a transceiver","pins":["tx","rx"],"crystals_hz":[],"warning":null,"notes":"A transceiver chip between the ESP32's TX/RX pins and the CAN wires. A 3.3 V one (SN65HVD230, TJA1051T/3) can be wired straight to the ESP32.","pin_roles":[{"role":"tx","title":"CAN TX","direction":"out","required":true,"fixed":null},{"role":"rx","title":"CAN RX","direction":"in","required":true,"fixed":null}]},{"id":"mcp2515","title":"An MCP2515 SPI CAN module","pins":["cs","sck","miso","mosi","int"],"crystals_hz":[8000000,16000000,20000000],"warning":"Most MCP2515 modules run at 5 V, so their SO (MISO) line puts out 5 V: put a 1 kΩ / 2 kΩ divider on it, or the ESP32 pin can be damaged.","notes":"The crystal is printed on the module's metal can (8.000 = 8 MHz): a wrong value gives a wrong bit rate and nothing is received. Needs the autowp-mcp2515 library (Library Manager: \"mcp2515\"). INT isn't used.","pin_roles":[{"role":"cs","title":"MCP2515 CS","direction":"out","required":true,"fixed":null},{"role":"sck","title":"SPI SCK","direction":"out","required":false,"fixed":18},{"role":"miso","title":"SPI MISO","direction":"in","required":false,"fixed":19},{"role":"mosi","title":"SPI MOSI","direction":"out","required":false,"fixed":23},{"role":"int","title":"MCP2515 INT","direction":"in","required":false,"fixed":null}]}],"bitrates":[125000,250000,500000,1000000],"transceivers":[{"id":"SN65HVD230","title":"SN65HVD230 (3.3 V)","backend":"twai","warning":null},{"id":"TJA1051T/3","title":"TJA1051T/3 (3.3 V I/O)","backend":"twai","warning":null},{"id":"MCP2562","title":"MCP2562 (5 V, VIO at 3.3 V)","backend":"twai","warning":null},{"id":"TJA1050","title":"TJA1050 or MCP2551 (5 V)","backend":"twai","warning":"Its RX output is 5 V: put a 1 kΩ / 2 kΩ divider (or a level shifter) on RX, or use a 3.3 V transceiver, or the ESP32 pin can be damaged."},{"id":"MCP2515","title":"MCP2515 module (its own TJA1050)","backend":"mcp2515","warning":null}],"drivers":[{"id":"odrive_can","title":"ODrive / MKS ODrive Mini (CAN)","sketch":"ODrive(can, node)","needs_can":true,"variants":[{"motor":"odrive_can","encoder":"odrive"}],"pins":[],"settings":[{"name":"node_id","title":"CAN node id","min":0,"max":63,"required":true}],"notes":"The ODrive runs the motor's loop. Set it up with odrivetool first (docs/boards/esp32-can-odrive.md), and give the sketch its current limit.","pin_roles":[]},{"id":"step_dir","title":"Stepper on a step/dir driver (A4988, DRV8825, TMC2209)","sketch":"StepDir(step, dir, en)","needs_can":false,"variants":[{"motor":"stepper_open_loop","encoder":"step_count"},{"motor":"stepper_closed_loop","encoder":"quadrature"}],"pins":["step","dir","en"],"settings":[{"name":"steps_per_rev","title":"Full steps per turn","min":1,"max":100000,"required":false},{"name":"microsteps","title":"Microsteps","min":1,"max":256,"required":false}],"notes":"Put a resistor on EN so the driver stays off while the board boots.","pin_roles":[{"role":"step","title":"STEP","direction":"out","required":true,"fixed":null},{"role":"dir","title":"DIR","direction":"out","required":true,"fixed":null},{"role":"en","title":"EN","direction":"out","required":false,"fixed":null}]},{"id":"pwm_hbridge","title":"DC motor on an H-bridge (L298N, TB6612FNG, MD10C)","sketch":"PwmHBridge(pwm, dir)","needs_can":false,"variants":[{"motor":"dc","encoder":"quadrature"}],"pins":["pwm","dir","in2","en"],"settings":[],"notes":"A DC motor always needs an encoder.","pin_roles":[{"role":"pwm","title":"PWM","direction":"out","required":true,"fixed":null},{"role":"dir","title":"DIR (or IN1)","direction":"out","required":true,"fixed":null},{"role":"in2","title":"IN2","direction":"out","required":false,"fixed":null},{"role":"en","title":"EN / STBY","direction":"out","required":false,"fixed":null}]}],"encoders":[{"id":"odrive","title":"The ODrive's own encoder","sketch":null,"pins":[],"settings":[],"pin_roles":[]},{"id":"step_count","title":"None (open loop, counts the steps sent)","sketch":null,"pins":[],"settings":[],"pin_roles":[]},{"id":"quadrature","title":"A/B quadrature encoder","sketch":"Quadrature(a, b, cpr)","pins":["enc_a","enc_b"],"settings":[{"name":"cpr","title":"Counts per turn (4 × lines)","min":1,"max":10000000,"required":true}],"pin_roles":[{"role":"enc_a","title":"encoder A","direction":"in","required":true,"fixed":null},{"role":"enc_b","title":"encoder B","direction":"in","required":true,"fixed":null}]}]}`) as HardwareCatalogJson;

const TWO_LINK: JointInfo[] = [
  { name: 'shoulder', type: 'revolute', hardware: null },
  { name: 'elbow', type: 'revolute', hardware: null },
];
const repo = new URL('../../../', import.meta.url);
const BENCH = JSON.parse(readFileSync(new URL('backend/tests/data/sketch/owner_bench.json', repo), 'utf-8')) as unknown;

/** The owner's bench, picked as a user would on the page. */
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
  s = setJointDriver(CATALOG, s, 'shoulder', 'odrive_can', new Map());
  s = updateJoint(s, 'shoulder', { motor: { node_id: '2' }, gear: '100' });
  s = setJointBoard(CATALOG, s, 'elbow', null, new Map());
  return s;
}

/** A FakeDevice's CAPABILITIES (hardware/devices/fake.py defaults). */
function fakeCaps(channels = 2): CapabilitiesJson {
  return {
    watchdog_ms: 250,
    max_telemetry_hz: 500,
    features: ['set_zero'],
    channels: Array.from({ length: channels }, (_, ch) => ({
      ch,
      motor: ['stepper_closed_loop'],
      encoder: ['quadrature', 'as5047_spi'],
      control: ['position', 'velocity'],
      telemetry: ['pos', 'vel'],
      max_rate_hz: 500,
    })),
  };
}

function live(...devices: Partial<LiveDevice>[]): Map<string, LiveDevice> {
  return new Map(
    devices.map((d) => [
      d.id ?? 'dev1',
      { id: 'dev1', board: 'fake', fw: '0.1', transport: { kind: 'fake' }, capabilities: fakeCaps(), ...d },
    ]),
  );
}

describe('the setup a robot starts with', () => {
  it('has one board and wires every joint to the next channel, with a CAN bus when a driver needs one', () => {
    const s = initialState(CATALOG, 'two_link_arm', TWO_LINK);
    expect(s.boards).toHaveLength(1);
    const board = s.boards[0]!;
    expect(board.boardId).toBe(CATALOG.boards[0]!.id);
    expect(s.joints.map((j) => [j.joint, j.board, j.channel])).toEqual([
      ['shoulder', board.key, 0],
      ['elbow', board.key, 1],
    ]);
    // The catalog's first driver drives over CAN, so the board gets its first back end and default pins.
    expect(s.joints[0]!.driver).toBe(CATALOG.drivers[0]!.id);
    expect(board.can.backend).toBe(CATALOG.boards[0]!.can_backends[0]);
    expect(board.can.pins).toEqual(CATALOG.boards[0]!.defaults[board.can.backend!]);
    expect(board.can.bitrate).toBe(250000);
  });

  it("takes a joint's gear ratio and direction from the robot file's hardware block", () => {
    const s = initialState(CATALOG, 'r', [{ name: 'j', type: 'revolute', hardware: { gear_ratio: 5.18, direction: -1 } }]);
    expect(s.joints[0]).toMatchObject({ gear: '5.18', direction: -1 });
  });
});

describe("the owner's bench", () => {
  it('builds the golden profile the backend saves and turns into owner_bench.ino', () => {
    const { profile, index } = buildProfile(CATALOG, ownerBench());
    expect(profile).toEqual(BENCH);
    expect(index).toEqual({ devices: ['b1'], channels: [['shoulder']] });
    // The fixed SPI pins come from the catalog, not the page.
    expect(JSON.stringify(profile)).toContain('"pins":{"cs":5,"sck":18,"miso":19,"mosi":23}');
  });

  it('keeps the key order the backend writes', () => {
    const { profile } = buildProfile(CATALOG, ownerBench());
    expect(Object.keys(profile)).toEqual(['schema', 'robot', 'devices', 'mapping']);
    const device = (profile['devices'] as Record<string, unknown>[])[0]!;
    expect(Object.keys(device)).toEqual(['name', 'transport', 'channels', 'board']);
  });
});

describe('the options', () => {
  it('are the whole catalog without a device', () => {
    expect(driverChoices(CATALOG, null).map((d) => d.id)).toEqual(CATALOG.drivers.map((d) => d.id));
    expect(encoderChoices(CATALOG, 'step_dir', null).map((e) => e.id)).toEqual(['step_count', 'quadrature']);
    expect(motorType(CATALOG, 'step_dir', 'quadrature')).toBe('stepper_closed_loop');
    expect(motorType(CATALOG, 'step_dir', 'step_count')).toBe('stepper_open_loop');
    expect(channelChoices(undefined, new Map())).toEqual([0, 1, 2, 3, 4, 5, 6, 7]);
  });

  it("are what a connected device's channel reports", () => {
    const devices = live({});
    let s = initialState(CATALOG, 'two_link_arm', TWO_LINK);
    s = linkDevice(CATALOG, s, 'b1', 'dev1', devices);
    const board = s.boards[0]!;
    expect(board.live).toBe('dev1');
    expect(board.transport).toEqual({ type: 'fake' });
    const caps = channelCaps(board, 0, devices);
    expect(driverChoices(CATALOG, caps).map((d) => d.id)).toEqual(['step_dir']);
    expect(encoderChoices(CATALOG, 'step_dir', caps).map((e) => e.id)).toEqual(['quadrature']);
    expect(s.joints.map((j) => [j.driver, j.encoder])).toEqual([
      ['step_dir', 'quadrature'],
      ['step_dir', 'quadrature'],
    ]);
    expect(channelChoices(board, devices)).toEqual([0, 1]);
    // No ODrive on the bus any more, but the CAN bus stays as the user set it.
    const { profile } = buildProfile(CATALOG, s);
    const ch = (profile['devices'] as { channels: unknown[] }[])[0]!.channels;
    expect(ch).toEqual([
      { ch: 0, motor: { type: 'stepper_closed_loop' }, encoder: { type: 'quadrature' } },
      { ch: 1, motor: { type: 'stepper_closed_loop' }, encoder: { type: 'quadrature' } },
    ]);
    expect(jointPinRoles(CATALOG, s.joints[0]!).map((r) => r.role)).toEqual(['step', 'dir', 'en', 'enc_a', 'enc_b']);
  });

  it('move a joint off a channel the device does not have, and unwire it when no channel is free', () => {
    const devices = live({ capabilities: fakeCaps(1) });
    let s = initialState(CATALOG, 'two_link_arm', TWO_LINK);
    s = linkDevice(CATALOG, s, 'b1', 'dev1', devices);
    // Never two joints on one channel: that profile wouldn't load (no check, no wiring).
    expect(s.joints.map((j) => [j.board, j.channel])).toEqual([
      ['b1', 0],
      [null, 1],
    ]);
  });

  it('follow devices as they come and go, unless the user picked the catalog', () => {
    let s = initialState(CATALOG, 'two_link_arm', TWO_LINK);
    s = followDevices(CATALOG, s, live({}));
    expect(s.boards[0]!.live).toBe('dev1');
    s = followDevices(CATALOG, s, new Map());
    expect(s.boards[0]!.live).toBeNull();
    expect(s.joints[0]!.driver).toBe('step_dir'); // kept: it is in the catalog too
    s = followDevices(CATALOG, s, live({}), new Set(['b1']));
    expect(s.boards[0]!.live).toBeNull();
  });

  it('pick the catalog board a device names, and its serial port', () => {
    let s = initialState(CATALOG, 'two_link_arm', TWO_LINK);
    const devices = live({ board: 'firebeetle2_esp32e', transport: { kind: 'serial', port: '/dev/ttyUSB0', baud: 115200 } });
    s = linkDevice(CATALOG, s, 'b1', 'dev1', devices);
    expect(s.boards[0]).toMatchObject({
      boardId: 'firebeetle2_esp32e',
      transport: { type: 'serial', port: '/dev/ttyUSB0', vidPid: '', baud: '115200' },
    });
    expect(transportOf({ kind: 'tcp', host: 'x', port: 5757 })).toBeNull();
  });
});

describe('changing the setup', () => {
  it('keeps a CAN back end the new board offers, and drops one it does not', () => {
    let s = ownerBench();
    s = setBoardId(CATALOG, s, 'b1', 'esp32_devkit');
    expect(s.boards[0]!.can).toMatchObject({ backend: 'mcp2515', crystal: 8000000, transceiver: 'MCP2515' });
    s = setBoardId(CATALOG, s, 'b1', 'esp32_s3_devkitc');
    // No MCP2515 on that board: its own CAN instead, since the ODrive needs one.
    expect(s.boards[0]!.can.backend).toBe('twai');
    expect(s.boards[0]!.can.pins).toEqual({ tx: 5, rx: 4 });
    s = setBoardId(CATALOG, s, 'b1', 'arduino_mega2560');
    expect(s.boards[0]!.can.backend).toBeNull();
    expect(s.boards[0]!.link).toBe('usb');
  });

  it('wires a joint on the lowest free channel, and unwires the joints of a removed board', () => {
    let s = initialState(CATALOG, 'two_link_arm', TWO_LINK);
    s = addBoard(CATALOG, s);
    expect(s.boards.map((b) => [b.key, b.name])).toEqual([
      ['b1', 'board'],
      ['b2', 'board2'],
    ]);
    s = setJointBoard(CATALOG, s, 'elbow', 'b2', new Map());
    expect(s.joints[1]).toMatchObject({ board: 'b2', channel: 0 });
    s = setJointChannel(CATALOG, s, 'elbow', 3, new Map());
    expect(s.joints[1]!.channel).toBe(3);
    const { index } = buildProfile(CATALOG, s);
    expect(index.devices).toEqual(['b1', 'b2']);
    s = removeBoard(s, 'b2');
    expect(s.boards).toHaveLength(1);
    expect(s.joints[1]!.board).toBeNull();
    expect(removeBoard(s, 'b1')).toBe(s); // the last board stays
  });

  it('sends what was typed when it is not a number, so the backend can say why', () => {
    expect(numberOrText(' 100 ')).toBe(100);
    expect(numberOrText('')).toBeUndefined();
    expect(numberOrText('ten')).toBe('ten');
    let s = updateJoint(ownerBench(), 'shoulder', { gear: 'ten', motor: { node_id: '' } });
    s = setJointBoard(CATALOG, s, 'elbow', 'b1', new Map());
    const { profile } = buildProfile(CATALOG, s);
    expect((profile['mapping'] as Record<string, { gear_ratio: unknown; channel: number }>)['shoulder']!.gear_ratio).toBe('ten');
    expect((profile['mapping'] as Record<string, { channel: number }>)['elbow']!.channel).toBe(1);
  });
});

describe('problems', () => {
  const index = { devices: ['b1', 'b2'], channels: [['shoulder', 'elbow'], ['wrist']] };
  const at = (path: string) => routeProblem({ level: 'error', path, pin: null, message: 'x' }, index);

  it('go next to the field the path names', () => {
    expect(at('devices[0].board.can.pins.cs')).toEqual({ scope: 'board', key: 'b1', field: 'can.pins.cs' });
    expect(at('devices[1].board.can.backend')).toEqual({ scope: 'board', key: 'b2', field: 'can.backend' });
    expect(at('devices[0].board.can.crystal_hz')).toEqual({ scope: 'board', key: 'b1', field: 'can.crystal_hz' });
    expect(at('devices[0].board.can')).toEqual({ scope: 'board', key: 'b1', field: 'can.backend' });
    expect(at('devices[0].board.id')).toEqual({ scope: 'board', key: 'b1', field: 'board' });
    expect(at('devices[0].board')).toEqual({ scope: 'board', key: 'b1', field: '' });
    expect(at('devices[0].transport.match_vid_pid')).toEqual({ scope: 'board', key: 'b1', field: 'transport' });
    expect(at('devices[0].channels[1].motor.node_id')).toEqual({ scope: 'joint', joint: 'elbow', field: 'motor.node_id' });
    expect(at('devices[0].channels[0].motor.type')).toEqual({ scope: 'joint', joint: 'shoulder', field: 'driver' });
    expect(at('devices[1].channels[0].encoder.cpr')).toEqual({ scope: 'joint', joint: 'wrist', field: 'encoder.cpr' });
    expect(at('devices[1].channels[0].encoder')).toEqual({ scope: 'joint', joint: 'wrist', field: 'encoder' });
    expect(at('devices[0].board.channels[1].pins.step')).toEqual({ scope: 'joint', joint: 'elbow', field: 'pins.step' });
    expect(at('mapping.shoulder.gear_ratio')).toEqual({ scope: 'joint', joint: 'shoulder', field: 'gear_ratio' });
    expect(at('mapping.elbow.device')).toEqual({ scope: 'joint', joint: 'elbow', field: 'board' });
    expect(at('mapping.elbow')).toEqual({ scope: 'joint', joint: 'elbow', field: '' });
    expect(at('robot')).toEqual({ scope: 'robot' });
  });

  it('without a place they belong to go to the top', () => {
    expect(at('')).toEqual({ scope: 'general' });
    expect(at('schema')).toEqual({ scope: 'general' });
    expect(at('devices[5].board.can')).toEqual({ scope: 'general' });
    expect(at('devices[0].channels[9].motor')).toEqual({ scope: 'board', key: 'b1', field: '' });
  });

  it('the page finds itself: a bad or repeated board name, a board with no joint', () => {
    let s = addBoard(CATALOG, initialState(CATALOG, 'two_link_arm', TWO_LINK));
    s = updateBoard(s, 'b2', { name: 'board' });
    s = updateBoard(s, 'b1', { name: 'Board 1' });
    const found = localProblems(s);
    expect(found.map((p) => [p.place, p.problem.level])).toEqual([
      [{ scope: 'board', key: 'b1', field: 'name' }, 'error'],
      [{ scope: 'board', key: 'b2', field: '' }, 'info'],
    ]);
    s = updateBoard(s, 'b1', { name: 'board' });
    expect(localProblems(s)[0]!.problem.message).toMatch(/Another board is already called 'board'/);
    expect(tally(localProblems(s).map((p) => p.problem))).toEqual({ errors: 1, warnings: 0, notes: 1 });
    expect(localProblems(ownerBench())).toEqual([]);
  });
});

describe('pins', () => {
  it('say why to think twice about one', () => {
    const board = CATALOG.boards.find((b) => b.id === 'esp32_devkit');
    expect(pinLabel(board, 6)).toBe('GPIO 6 (used by the flash chip)');
    expect(pinLabel(board, 34)).toBe('GPIO 34 (input only)');
    expect(pinLabel(board, 12)).toBe('GPIO 12 (strapping pin)');
    expect(pinLabel(board, 18)).toBe('GPIO 18');
    expect(pinLabel(undefined, 7)).toBe('GPIO 7');
  });
});

describe('the UI code', () => {
  it('names no board, driver or CAN back end: it renders the catalog', () => {
    const dir = new URL('../../src/editor/hardware/', import.meta.url);
    const words = [
      ...CATALOG.boards.flatMap((b) => [b.id, b.title, b.family]),
      ...CATALOG.drivers.map((d) => d.id),
      ...CATALOG.can_backends.map((c) => c.id),
      ...CATALOG.transceivers.map((t) => t.id),
      'esp32',
      'mega',
      'pico',
      'odrive',
    ];
    for (const file of readdirSync(dir)) {
      const text = readFileSync(new URL(file, dir), 'utf-8').toLowerCase();
      for (const word of words) expect(text.includes(word.toLowerCase()), `${file} names ${word}`).toBe(false);
    }
  });
});
