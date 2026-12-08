"""An Arduino sketch for one board of a hardware profile (✅ P6-T9; ADR-0015, ADR-0019).

``generate_sketch(profile, device)`` writes the sketch for the device's
``board`` block with the simple Arduino API (``#include <RoboSim.h>``,
docs/ARDUINO_API.md): one ``robot.addJoint(...)`` per channel, in channel
order (channel 0 first: the board numbers its joints in ``addJoint`` order),
the CAN bus if an ODrive uses it, and ``robot.begin()`` or
``robot.beginWiFi(...)``. Joints are named after the joints the profile maps
to them.

What the sketch never holds: the gear ratio, the joint limits, the direction
and the gains. They live in the robot file and the profile on the computer,
and reach the board in ``CONFIGURE_JOINT`` (SAFETY.md rule 2).

**The ODrive current limit is a placeholder.** ``ODrive(can, node)`` needs
``.currentLimit(amps)`` before the app can enable it, and only odrivetool
knows the right value (``motor.config.current_lim``). The sketch declares one
constant per ODrive set to ``0.0f`` and marked ``FILL IN``: with 0 the board
doesn't start and says why (``currentLimit() must be a current above 0 A``),
so a sketch nobody filled in can't move a motor. This generator never guesses
a current.

**Phase 7** (area E) adds, with the simple API's new names: RC servos
(``Servo(pin, min_us, max_us, range_deg)``), dual-PWM H-bridges
(``PwmHBridge::inIn(in1, in2).frequency(hz)``, when the channel's pins name
``in1``), AS5047 and AS5600 encoders (``As5047(cs)``, ``As5600()``), a joint
encoder (``.jointEncoder(enc)`` on the driver, ADR-0025) and encoder-only
joints (``robot.addEncoder(name, enc)``). A planned driver model (no firmware
yet) has no sketch. Which encoder the PID follows (``pid_source``) is sent in
``CONFIGURE_JOINT``, so it isn't in the sketch either. A channel without
``driver_model`` writes exactly what Phase 6 wrote.

Only boards whose catalog entry says the simple API runs on them
(``simple_api: tested | untested``) get a sketch; the others have firmware
ports of their own (docs/boards/). ``SketchError`` lists what stops a sketch,
in plain words. The pin checks (``hardware.catalog``) run separately, first.
"""

from __future__ import annotations

import math
import textwrap
from collections.abc import Sequence
from dataclasses import dataclass

from robotic_simulator.hardware.catalog import (
    JOINT_PREFIX,
    Board,
    DriverModel,
    HardwareCatalog,
    PinProblem,
    joint_names,
    load_catalog,
)
from robotic_simulator.hardware.profiles import schema as ps
from robotic_simulator.hardware.transports.serial import DEFAULT_BAUD
from robotic_simulator.model.units import Kind, parse_quantity

MAX_JOINTS = 7
"""``ROBOSIM_MAX_CHANNELS`` of the simple API's ESP32 build (firmware config.h)."""
DEFAULT_PWM_HZ = 20000
"""A dual-PWM bridge's frequency when its model doesn't give one."""


class SketchError(ValueError):
    """The profile can't become a sketch. ``problems`` says why, each in plain words."""

    def __init__(self, problems: Sequence[PinProblem]) -> None:
        self.problems = list(problems)
        super().__init__("; ".join(p.message for p in self.problems))


@dataclass(frozen=True)
class Sketch:
    """A sketch, ready to save as ``<filename>`` in a folder of the same name."""

    filename: str
    text: str

    def to_json(self) -> dict[str, str]:
        return {"filename": self.filename, "text": self.text}


@dataclass(frozen=True)
class _Joint:
    ch: int
    name: str
    call: str  # robot.addJoint(...)
    wiring: str
    limit_constant: str | None = None
    node: int | None = None


def _number(value: float) -> str:
    return f"{value:g}"


def _comment(text: str) -> list[str]:
    """A paragraph as ``//`` lines of at most 80 characters."""
    return textwrap.wrap(text, width=80, initial_indent="// ", subsequent_indent="// ")


def _pick_device(profile: ps.ProfileFile, device: str | None) -> tuple[int, ps.Device]:
    if device is not None:
        for i, d in enumerate(profile.devices):
            if d.name == device:
                return i, d
        names = ", ".join(d.name for d in profile.devices)
        raise SketchError(
            [PinProblem("error", "device", f"the profile has no device '{device}' ({names})")]
        )
    boards = [(i, d) for i, d in enumerate(profile.devices) if d.board is not None]
    if not boards:
        raise SketchError(
            [
                PinProblem(
                    "error",
                    "devices",
                    "no device in the profile has a board block (devices[].board):"
                    " pick a board first",
                )
            ]
        )
    if len(boards) > 1:
        names = ", ".join(d.name for _, d in boards)
        raise SketchError(
            [PinProblem("error", "device", f"say which device's sketch to make ({names})")]
        )
    return boards[0]


class _Writer:
    def __init__(
        self, catalog: HardwareCatalog, profile: ps.ProfileFile, index: int, device: ps.Device
    ) -> None:
        self.catalog = catalog
        self.profile = profile
        self.device = device
        self.root = f"devices[{index}]"
        assert device.board is not None
        self.block = device.board
        self.problems: list[PinProblem] = []
        self.joints = joint_names(profile, device.name)
        self.board_pins = {c.ch: c.pins for c in self.block.channels}

    def fail(self, path: str, message: str) -> None:
        self.problems.append(PinProblem("error", f"{self.root}.{path}", message))

    def board(self) -> Board | None:
        board = self.catalog.board(self.block.id)
        if board is None:
            self.fail("board.id", f"board '{self.block.id}' isn't in the hardware catalog")
            return None
        if board.simple_api == "no":
            self.fail(
                "board.id",
                f"the simple Arduino API doesn't run on the {board.title}: it uses its own"
                f" firmware build ({board.doc or 'docs/boards/'}), so there is no sketch to make",
            )
            return None
        return board

    # ----- the joints -----
    def joint_list(self, board: Board) -> list[_Joint]:
        channels = sorted(self.device.channels, key=lambda c: c.ch)
        numbers = [c.ch for c in channels]
        if numbers != list(range(len(numbers))):
            self.fail(
                "channels",
                "the sketch adds joints in channel order from 0, so the channels must be"
                f" 0, 1, 2…: this device has {', '.join(map(str, numbers))}",
            )
            return []
        if len(channels) > MAX_JOINTS:
            self.fail(
                "channels", f"the simple Arduino API takes up to {MAX_JOINTS} joints per board"
            )
            return []
        out = []
        for k, entry in enumerate(self.device.channels):
            joint = self._joint(board, k, entry)
            if joint is not None:
                out.append(joint)
        return sorted(out, key=lambda j: j.ch)

    def _pin(self, board: Board, entry: ps.ChannelEntry, role: str, label: str) -> int | None:
        gpio = self.board_pins.get(entry.ch, {}).get(role)
        if gpio is None:
            self.fail("board.channels", f"channel {entry.ch}: its {label} pin is missing ({role})")
        return gpio

    def _setting(self, k: int, part: ps.Part, part_name: str, key: str) -> int | None:
        value = (part.model_extra or {}).get(key)
        if not isinstance(value, int) or isinstance(value, bool):
            self.fail(
                f"channels[{k}].{part_name}.{key}",
                f"channel {self.device.channels[k].ch}: {part_name}.{key} must be a whole number",
            )
            return None
        return value

    def _joint(self, board: Board, k: int, entry: ps.ChannelEntry) -> _Joint | None:
        name = self.joints.get(entry.ch, f"channel_{entry.ch}")
        motor = entry.motor.type
        p = board.pin
        model = self.catalog.channel_model(entry)
        named = getattr(entry, "driver_model", None) is not None
        if named and model is not None and model.firmware is None:
            self.fail(
                f"channels[{k}].driver_model",
                f"channel {entry.ch}: the {model.title} is planned only, so it has no sketch."
                f" {model.planned}",
            )
            return None
        joint_enc = ""
        joint_wiring = ""
        second = getattr(entry, "encoder2", None)
        if second is not None and motor != "none":
            found = self._encoder(
                board, k, entry, second, "encoder2", JOINT_PREFIX, "joint encoder"
            )
            if found is None:
                return None
            joint_enc = f".jointEncoder({found[0]})"
            joint_wiring = f"; {found[1]}"
        if motor == "odrive_can":
            node = self._setting(k, entry.motor, "motor", "node_id")
            if node is None:
                return None
            constant = f"{name.upper()}_CURRENT_LIMIT_A"
            return _Joint(
                entry.ch,
                name,
                f'robot.addJoint("{name}", ODrive(can, {node}).currentLimit({constant})'
                f"{joint_enc});",
                f"ODrive axis, CAN node {node}{joint_wiring}",
                limit_constant=constant,
                node=node,
            )
        if motor == "rc_servo":
            return self._servo(board, k, entry, name, model, joint_enc, joint_wiring)
        if motor == "none":
            found = self._encoder(board, k, entry, entry.encoder, "encoder", "", "encoder")
            if found is None:
                return None
            return _Joint(
                entry.ch,
                name,
                f'robot.addEncoder("{name}", {found[0]});',
                f"no motor (encoder only); {found[1]}",
            )
        if motor in ("stepper_open_loop", "stepper_closed_loop", "dc"):
            pins = self.board_pins.get(entry.ch, {})
            in_in = motor == "dc" and "in1" in pins
            if in_in:
                first, second_pin = (
                    self._pin(board, entry, "in1", "IN1"),
                    self._pin(board, entry, "in2", "IN2"),
                )
            elif motor == "dc":
                first, second_pin = (
                    self._pin(board, entry, "pwm", "PWM"),
                    self._pin(board, entry, "dir", "DIR"),
                )
            else:
                first, second_pin = (
                    self._pin(board, entry, "step", "STEP"),
                    self._pin(board, entry, "dir", "DIR"),
                )
            encoder = ""
            encoder_wiring = ""
            if motor != "stepper_open_loop":
                found = self._encoder(board, k, entry, entry.encoder, "encoder", "", "encoder")
                if found is None:
                    return None
                encoder = f", {found[0]}"
                encoder_wiring = f"; {found[1]}"
            if first is None or second_pin is None:
                return None
            en = pins.get("en")
            if in_in:
                hz = (model.pwm_hz if model is not None else None) or DEFAULT_PWM_HZ
                a, b = self._driver_pin_names(model, ("in1", "IN1"), ("in2", "IN2"))
                driver = f"PwmHBridge::inIn({first}, {second_pin}).frequency({hz})"
                wiring = f"{a} -> {p(first)}, {b} -> {p(second_pin)} (PWM {_number(hz / 1000)} kHz)"
            elif motor == "dc":
                driver = f"PwmHBridge({first}, {second_pin})"
                wiring = f"PWM -> {p(first)}, DIR -> {p(second_pin)}"
                if pins.get("in2") is not None:
                    driver += f".in2({pins['in2']})"
                    wiring = f"PWM -> {p(first)}, IN1 -> {p(second_pin)}, IN2 -> {p(pins['in2'])}"
                if en is not None:
                    driver += f".enablePin({en})"
                    wiring += f", EN -> {p(en)}"
            else:
                driver = f"StepDir({first}, {second_pin}{f', {en}' if en is not None else ''})"
                wiring = f"STEP -> {p(first)}, DIR -> {p(second_pin)}"
                if en is not None:
                    wiring += f", EN -> {p(en)}"
            if named and model is not None:
                wiring = f"{model.title}: {wiring}"
                if getattr(entry, "level_shifter", None):
                    wiring += " (through the level shifter)"
            return _Joint(
                entry.ch,
                name,
                f'robot.addJoint("{name}", {driver}{joint_enc}{encoder});',
                wiring + encoder_wiring + joint_wiring,
            )
        self.fail(
            f"channels[{k}].motor.type",
            f"channel {entry.ch}: the simple Arduino API has no driver for motor type"
            f" '{motor}' (it has odrive_can, stepper_open_loop, stepper_closed_loop, dc,"
            " rc_servo and none)",
        )
        return None

    @staticmethod
    def _driver_pin_names(model: DriverModel | None, *roles: tuple[str, str]) -> tuple[str, ...]:
        """The driver's names for these pin roles (RPWM, AIN1…), else the given ones."""
        names = {s.role: s.driver_pin for s in model.signals} if model is not None else {}
        return tuple(names.get(role) or fallback for role, fallback in roles)

    def _servo(
        self,
        board: Board,
        k: int,
        entry: ps.ChannelEntry,
        name: str,
        model: DriverModel | None,
        joint_enc: str,
        joint_wiring: str,
    ) -> _Joint | None:
        servo = getattr(entry, "servo", None)
        pin = self._pin(board, entry, "signal", "servo signal")
        if servo is None:
            self.fail(
                f"channels[{k}].servo",
                f"channel {entry.ch}: an RC servo needs its pulse range and travel (servo)",
            )
            return None
        try:
            travel = math.degrees(parse_quantity(servo.range, Kind.ANGLE))
        except ValueError:
            self.fail(
                f"channels[{k}].servo.range", f"channel {entry.ch}: servo.range isn't an angle"
            )
            return None
        if pin is None:
            return None
        title = f"{model.title}: " if model is not None and not model.default else ""
        return _Joint(
            entry.ch,
            name,
            f'robot.addJoint("{name}", Servo({pin}, {servo.min_us}, {servo.max_us},'
            f" {_number(round(travel, 3))}){joint_enc});",
            f"{title}servo signal -> {board.pin(pin)} ({servo.min_us} to {servo.max_us} µs"
            f" = {_number(round(travel, 3))}°); power it from its own supply{joint_wiring}",
        )

    def _encoder(
        self,
        board: Board,
        k: int,
        entry: ps.ChannelEntry,
        part: ps.Part,
        part_name: str,
        prefix: str,
        what: str,
    ) -> tuple[str, str] | None:
        """(the encoder's expression, its wiring) for a motor or joint encoder."""
        p = board.pin
        kind = part.type
        if kind == "quadrature":
            a = self._pin(board, entry, f"{prefix}enc_a", f"{what} A")
            b = self._pin(board, entry, f"{prefix}enc_b", f"{what} B")
            cpr = self._setting(k, part, part_name, "cpr")
            if a is None or b is None or cpr is None:
                return None
            return (
                f"Quadrature({a}, {b}, {cpr})",
                f"{what} A -> {p(a)}, B -> {p(b)} ({cpr} counts per turn)",
            )
        if kind == "as5047_spi":
            cs = self._pin(board, entry, f"{prefix}cs", f"{what} CS")
            if cs is None:
                return None
            return (
                f"As5047({cs})",
                f"{what} AS5047 CS -> {p(cs)}, SCK -> {p(18)}, MISO -> {p(19)}, MOSI -> {p(23)}",
            )
        if kind == "as5600":
            return "As5600()", f"{what} AS5600 SDA -> {p(21)}, SCL -> {p(22)}"
        self.fail(
            f"channels[{k}].{part_name}.type",
            f"channel {entry.ch}: the simple Arduino API has no {what} '{kind}'"
            " (it has quadrature, as5047_spi and as5600)",
        )
        return None

    # ----- the CAN bus -----
    def can_lines(self, board: Board) -> tuple[list[str], list[str], list[str]]:
        """(declaration, wiring comment lines, extra libraries)."""
        can = self.block.can
        if can is None:
            self.fail("board", "an ODrive needs the board's CAN bus: add board.can")
            return [], [], []
        p = board.pin
        rate = f"{_number(can.bitrate / 1000)} kbit/s"
        if can.backend == "twai":
            tx, rx = can.pins.get("tx"), can.pins.get("rx")
            if tx is None or rx is None:
                self.fail("board.can.pins", "TWAI needs its tx and rx pins")
                return [], [], []
            chip = f"; transceiver: {can.transceiver}" if can.transceiver else ""
            return (
                [
                    f"CanBus can = CanBus::twai({tx}, {rx}, {can.bitrate});"
                    "  // TX pin, RX pin, bit/s"
                ],
                [
                    f"CAN TX -> {p(tx)} (the transceiver's TXD)    CAN RX -> {p(rx)}"
                    " (the transceiver's RXD)",
                    f"CAN bus: {rate}{chip}",
                ],
                [],
            )
        cs = can.pins.get("cs")
        if cs is None or can.crystal_hz is None:
            self.fail("board.can", "an MCP2515 needs its cs pin and crystal_hz")
            return [], [], []
        return (
            [
                f"CanBus can = CanBus::mcp2515({cs}, {can.bitrate}, {can.crystal_hz});"
                "  // CS pin, bit/s, crystal (Hz)"
            ],
            [
                f"MCP2515 CS -> {p(cs)}    SCK -> {p(18)}    SO (MISO) -> {p(19)}"
                f"    SI (MOSI) -> {p(23)}",
                f"MCP2515 crystal: {_number(can.crystal_hz / 1e6)} MHz; CAN bus: {rate}",
                "Most MCP2515 modules run at 5 V: put a 1 k / 2 k divider on SO (MISO).",
            ],
            ['autowp-mcp2515 (Library Manager: "mcp2515")'],
        )

    # ----- the whole sketch -----
    def write(self) -> Sketch:
        board = self.board()
        if board is None:
            raise SketchError(self.problems)
        joints = self.joint_list(board)
        odrives = [j for j in joints if j.limit_constant]
        can_decl: list[str] = []
        can_wiring: list[str] = []
        libraries = ["RoboSimDevice (this project's firmware/lib/RoboSimDevice)"]
        if odrives:
            can_decl, can_wiring, extra = self.can_lines(board)
            libraries += extra
        if self.problems:
            raise SketchError(self.problems)

        filename = f"{self.profile.robot}_{self.device.name}.ino"
        gears = [
            f"{joint}: {_number(entry.gear_ratio)}"
            for joint, entry in self.profile.mapping.items()
            if entry is not None and entry.device == self.device.name
        ]
        out = _comment(
            f'{filename}: the board of device "{self.device.name}" in a hardware profile for'
            f' the robot "{self.profile.robot}". Made by the Robotic Simulator\'s hardware'
            " setup (docs/HARDWARE_SETUP.md) with the simple Arduino API"
            " (docs/ARDUINO_API.md)."
        )
        out += [
            "//",
            f"// Board: {board.title}",
            f"// Arduino IDE: Tools > Board > {board.arduino_board}",
        ]
        if board.simple_api == "untested":
            out.append("// The simple Arduino API isn't tested on this board yet.")
        out += ["// Libraries:", *(f"//   {lib}" for lib in libraries)]
        out += ["//", "// Wiring:"]
        out += [f"//   {line}" for line in can_wiring]
        out += [f"//   {j.name} (channel {j.ch}): {j.wiring}" for j in joints]
        out += ["//"]
        out += _comment(
            f"The gear ratios ({', '.join(gears) or 'none mapped yet'}), the joint limits and"
            " the gains are NOT here: they are in the robot file and the hardware profile on"
            " the computer, and the app sends them to the board when it connects."
        )
        out += ["", "#include <RoboSim.h>"]
        if self.block.link == "wifi":
            out += [
                "",
                "// Your network's name and password: copy wifi_secrets.example.h from the",
                "// library's 03_WiFi example to wifi_secrets.h (git-ignored) and fill it in.",
                '#if __has_include("wifi_secrets.h")',
                '#include "wifi_secrets.h"',
                "#else",
                '#define WIFI_SSID "your-ssid"          // FILL IN in wifi_secrets.h',
                '#define WIFI_PASSWORD "your-password"  // FILL IN in wifi_secrets.h',
                "#endif",
            ]
        if odrives:
            rule = "// " + "-" * 75
            out += [
                "",
                rule,
                "// FILL IN before you upload: each ODrive's current limit, in amps.",
                "// Read it with odrivetool (odrv0.axis0.motor.config.current_lim) and put that",
                "// value here, or a lower one. 0 is a placeholder, not a value: with 0 the board",
                '// doesn\'t start and says "currentLimit() must be a current above 0 A".',
                rule,
            ]
            out += [
                f"const float {j.limit_constant} = 0.0f;  // FILL IN: CAN node {j.node}'s"
                " current_lim (A)"
                for j in odrives
            ]
            out += ["", *can_decl]
        out += ["", "void setup() {"]
        out += [f"  {j.call}  // channel {j.ch}" for j in joints]
        if self.block.link == "wifi":
            out.append("  robot.beginWiFi(WIFI_SSID, WIFI_PASSWORD);  // TCP port 5757")
        else:
            baud = self.device.transport.baud if self.device.transport.type == "serial" else None
            if baud is None or baud == DEFAULT_BAUD:
                out.append(f"  robot.begin();  // USB serial, {DEFAULT_BAUD} baud")
            else:
                out.append(f"  robot.begin({baud});  // USB serial, {baud} baud (the profile's)")
        out += ["}", "", "void loop() { robot.update(); }", ""]
        return Sketch(filename, "\n".join(out))


def generate_sketch(
    profile: ps.ProfileFile, device: str | None = None, catalog: HardwareCatalog | None = None
) -> Sketch:
    """The sketch for ``device`` (by default the one device with a ``board`` block).

    Raises ``SketchError`` when the profile can't become a sketch.
    """
    index, chosen = _pick_device(profile, device)
    if chosen.board is None:
        raise SketchError(
            [
                PinProblem(
                    "error",
                    f"devices[{index}]",
                    f"device '{chosen.name}' has no board block (board): pick a board first",
                )
            ]
        )
    return _Writer(catalog or load_catalog(), profile, index, chosen).write()
