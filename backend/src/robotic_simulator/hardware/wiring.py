"""One joint's wiring diagram as data (Phase 7, area E; docs/HARDWARE_SETUP.md).

``wiring(profile, device, channel)`` reads the hardware catalog and a
hardware profile and says what to wire, as **nodes** (the board, a CAN
transceiver and the bus with its 120 Ω, a level shifter, the driver, the
motor, the supplies, the encoders) and **wires** between their pins. The
editor draws it as SVG (``frontend/src/editor/hardware/wiring.ts``) without
knowing any driver: everything here is catalog data.

A wire's ``kind``: ``signal`` (a digital level), ``pwm`` (PWM or step
pulses), ``can``, ``feedback`` (an encoder), ``logic`` (logic power),
``motor_power``, ``phase`` (driver to motor) or ``ground``. ``missing``: a
required pin the profile doesn't map yet (drawn dashed red).

Two rules hold for every model, and are tested for each: **motor power
always comes from a supply node, never from the board**, and every
required signal is either wired to a pin or marked missing.

Pure: no I/O, no device. ``api/editor/wiring.py`` serves it.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Literal

from robotic_simulator.hardware.catalog import (
    JOINT_PREFIX,
    Board,
    DriverModel,
    Encoder,
    HardwareCatalog,
    PinRole,
    joint_names,
    load_catalog,
    model_signals,
    volts_text,
)
from robotic_simulator.hardware.profiles import schema as ps

WireKind = Literal["signal", "pwm", "can", "feedback", "logic", "motor_power", "phase", "ground"]
NodeKind = Literal["mcu", "transceiver", "bus", "shifter", "driver", "motor", "supply", "encoder"]


class WiringError(ValueError):
    """The profile has no such device or channel."""


@dataclass
class Node:
    """A box of the diagram. ``col``/``row``: where it goes (the board is column 0)."""

    id: str
    kind: NodeKind
    label: str
    col: int
    row: int
    note: str | None = None
    pins: list[str] = field(default_factory=list)

    def to_json(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "kind": self.kind,
            "label": self.label,
            "pins": list(self.pins),
            "col": self.col,
            "row": self.row,
            "note": self.note,
        }


@dataclass(frozen=True)
class Wire:
    """From ``node:pin`` to ``node:pin``."""

    source: str
    target: str
    kind: WireKind
    label: str = ""
    missing: bool = False

    def to_json(self) -> dict[str, Any]:
        return {
            "from": self.source,
            "to": self.target,
            "kind": self.kind,
            "label": self.label,
            "missing": self.missing,
        }


@dataclass
class Wiring:
    title: str
    architecture: str | None
    nodes: list[Node] = field(default_factory=list)
    wires: list[Wire] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)

    def node(self, node_id: str) -> Node:
        return next(n for n in self.nodes if n.id == node_id)

    def to_json(self) -> dict[str, Any]:
        return {
            "title": self.title,
            "architecture": self.architecture,
            "nodes": [n.to_json() for n in self.nodes],
            "wires": [w.to_json() for w in self.wires],
            "notes": list(self.notes),
        }


def _pick(profile: ps.ProfileFile, device: str, channel: int) -> tuple[ps.Device, ps.ChannelEntry]:
    found = next((d for d in profile.devices if d.name == device), None)
    if found is None:
        names = ", ".join(d.name for d in profile.devices)
        raise WiringError(f"the profile has no device '{device}' (it has {names})")
    entry = next((c for c in found.channels if c.ch == channel), None)
    if entry is None:
        chans = ", ".join(str(c.ch) for c in found.channels)
        raise WiringError(f"device '{device}' has no channel {channel} (it has {chans})")
    return found, entry


class _Builder:
    def __init__(
        self, catalog: HardwareCatalog, profile: ps.ProfileFile, device: ps.Device, entry: Any
    ) -> None:
        self.catalog = catalog
        self.device = device
        self.entry = entry
        block = device.board
        self.board: Board | None = catalog.board(block.id) if block is not None else None
        self.can = block.can if block is not None else None
        self.pins: dict[str, int] = {}
        if block is not None:
            self.pins = next((c.pins for c in block.channels if c.ch == entry.ch), {})
        joint = joint_names(profile, device.name).get(entry.ch, f"channel {entry.ch}")
        self.model: DriverModel | None = catalog.channel_model(entry)
        arch = self.model.architecture if self.model is not None else None
        self.out = Wiring(title=f"{joint} (channel {entry.ch})", architecture=arch)
        board_title = self.board.title if self.board is not None else "Board (none picked)"
        logic = self.board.logic_v if self.board is not None else 3.3
        self.mcu = self.node("mcu", "mcu", board_title, 0, 0, f"{logic:g} V logic")

    # ----- helpers -----
    def node(
        self, node_id: str, kind: NodeKind, label: str, col: int, row: int, note: str | None = None
    ) -> Node:
        n = Node(node_id, kind, label, col, row, note)
        self.out.nodes.append(n)
        return n

    def wire(
        self,
        a: Node,
        a_pin: str,
        b: Node,
        b_pin: str,
        kind: WireKind,
        label: str = "",
        missing: bool = False,
    ) -> None:
        for n, pin in ((a, a_pin), (b, b_pin)):
            if pin not in n.pins:
                n.pins.append(pin)
        self.out.wires.append(Wire(f"{a.id}:{a_pin}", f"{b.id}:{b_pin}", kind, label, missing))

    def pin_name(self, gpio: int | None) -> str:
        if gpio is None:
            return "not mapped"
        return self.board.pin(gpio) if self.board is not None else f"GPIO {gpio}"

    def mcu_pin(self, gpio: int | None, title: str) -> str:
        return f"{self.pin_name(gpio)} · {title}"

    def ground(self, a: Node, b: Node, b_pin: str = "GND") -> None:
        self.wire(a, "GND", b, b_pin, "ground")

    # ----- the parts -----
    def supply(self, target: Node, model: DriverModel, title: str) -> None:
        volts = getattr(self.entry, "supply_v", None)
        label = f"{volts:g} V" if volts is not None else volts_text(model.motor_supply)
        psu = self.node("supply", "supply", title, target.col, -1, label)
        pin = (model.motor_supply.pin if model.motor_supply else None) or "V motor"
        self.wire(psu, "+V", target, pin, "motor_power", label)
        self.wire(psu, "GND", target, "GND (power)", "ground")

    def encoder(self, enc: Encoder, prefix: str, title: str, node_id: str, col: int) -> None:
        box = self.node(node_id, "encoder", title, col, 1, enc.title)
        for role in enc.pins:
            gpio = role.fixed if role.fixed is not None else self.pins.get(prefix + role.role)
            self.wire(
                self.mcu,
                self.mcu_pin(gpio, f"{title} {role.title}"),
                box,
                role.title,
                "feedback",
                missing=gpio is None and role.required,
            )
        if enc.pins:
            self.wire(self.mcu, "3V3", box, "VCC", "logic")
            self.ground(self.mcu, box)

    def motor_encoder(self, col: int) -> None:
        enc = self.catalog.encoder(self.entry.encoder.type)
        if enc is not None and enc.pins:
            self.encoder(enc, "", "Motor encoder", "motor_encoder", col)

    def joint_encoder(self, col: int) -> None:
        second = getattr(self.entry, "encoder2", None)
        enc = self.catalog.encoder(second.type) if second is not None else None
        if enc is not None and enc.pins:
            self.encoder(enc, JOINT_PREFIX, "Joint encoder", "joint_encoder", col)
            if getattr(self.entry, "pid_source", None) == "joint":
                self.out.notes.append("The position loop follows the joint encoder.")

    def motor(self, driver: Node, model: DriverModel, col: int) -> None:
        kind = self.catalog.motor_kind(model.motor_kind) if model.motor_kind else None
        motor = self.node("motor", "motor", f"{kind.title if kind else ''} motor".strip(), col, 0)
        for out in model.outputs:
            self.wire(driver, out, motor, out, "phase")

    # ----- by architecture -----
    def build(self) -> Wiring:
        model = self.model
        if model is None:
            self.out.notes.append(
                f"No driver in the hardware catalog has motor type '{self.entry.motor.type}',"
                " so there is nothing to draw."
            )
            return self.out
        arch = self.catalog.architecture(model.architecture)
        assert arch is not None
        if arch.motor == "none":
            self.motor_encoder(1)
            self.joint_encoder(2)
            self.out.notes.append("Encoder only: no motor, no driver.")
        elif model.firmware is not None and self.catalog.driver(model.firmware) is not None:
            driver = self.catalog.driver(model.firmware)
            assert driver is not None
            if driver.needs_can:
                self.can_chain(model)
            elif arch.motor == "module":
                self.module(model)
            else:
                self.pin_driver(model)
        else:  # planned: no firmware, drawn all the same
            self.pin_driver(model)
        for note in model.notes:
            if note not in self.out.notes:
                self.out.notes.append(note)
        return self.out

    def can_chain(self, model: DriverModel) -> None:
        can = self.can
        mcp = can is not None and can.backend == "mcp2515"
        chip = can.transceiver if can is not None else None
        title = "MCP2515 module" if mcp else (chip or "CAN transceiver")
        xcvr = self.node(
            "transceiver", "transceiver", title, 1, 0, "SPI CAN controller" if mcp else None
        )
        pins = can.pins if can is not None else {}
        backend = self.catalog.can_backend(can.backend) if can is not None else None
        roles: tuple[PinRole, ...] = backend.pins if backend is not None else ()
        if not roles:  # no CAN bus set up: the two pins a TWAI bus needs
            twai = self.catalog.can_backend("twai")
            roles = twai.pins if twai is not None else ()
        for role in roles:
            if role.role == "int":
                continue  # not used
            gpio = role.fixed if role.fixed is not None else pins.get(role.role)
            self.wire(
                self.mcu,
                self.mcu_pin(gpio, role.title),
                xcvr,
                role.title.replace("MCP2515 ", "").replace("CAN ", ""),
                "can",
                missing=gpio is None and role.required,
            )
        five = mcp or (chip is not None and "5 V" in self._transceiver_title(chip))
        self.wire(self.mcu, "5V" if five else "3V3", xcvr, "VCC", "logic")
        self.ground(self.mcu, xcvr)
        bus = self.node("bus", "bus", "CAN bus", 2, 0, "120 Ω across CANH and CANL at both ends")
        self.wire(xcvr, "CANH", bus, "CANH", "can")
        self.wire(xcvr, "CANL", bus, "CANL", "can")
        node = (self.entry.motor.model_extra or {}).get("node_id")
        driver = self.node(
            "driver", "driver", model.title, 3, 0, f"CAN node {node if node is not None else '?'}"
        )
        self.wire(bus, "CANH to the drive", driver, "CANH", "can")
        self.wire(bus, "CANL to the drive", driver, "CANL", "can")
        self.wire(bus, "GND", driver, "GND", "ground")
        self.motor(driver, model, 4)
        self.supply(driver, model, "Motor supply")
        feedback = model.motor_feedback.get(getattr(self.entry, "motor_feedback", None) or "")
        if feedback is None and model.motor_feedback:
            feedback = next(iter(model.motor_feedback.values()))
        if feedback is not None:
            enc = self.node("motor_encoder", "encoder", "Motor encoder", 3, 1, feedback.title)
            for pin in feedback.pins:
                kind: WireKind = (
                    "ground" if pin == "GND" else "logic" if pin in ("5V", "3V3") else "feedback"
                )
                self.wire(driver, pin, enc, pin, kind)
            self.out.notes.append("The motor's encoder is wired to the ODrive, not to the board.")
        self.joint_encoder(1)
        if mcp:
            self.out.notes.append(
                "Most MCP2515 modules run at 5 V: put a 1 kΩ / 2 kΩ divider on SO (MISO)."
            )
        self.out.notes.append(
            "The board, the transceiver and the drive share GND. Keep CANH and CANL a twisted pair."
        )

    def _transceiver_title(self, chip: str) -> str:
        found = self.catalog.transceiver(chip)
        return found.title if found is not None else chip

    def signals(self, model: DriverModel, target: Node, through: Node | None) -> None:
        for k, role in enumerate(model_signals(self.catalog, model)):
            gpio = self.pins.get(role.role)
            if gpio is None and not role.required:
                continue  # optional and not used
            kind: WireKind = (
                "pwm" if role.kind == "pwm" or role.role in ("step", "pwm") else "signal"
            )
            missing = gpio is None
            start = self.mcu_pin(gpio, role.title)
            end = role.driver_pin or role.title
            if through is None:
                self.wire(self.mcu, start, target, end, kind, missing=missing)
            else:
                self.wire(self.mcu, start, through, f"A{k + 1}", kind, missing=missing)
                self.wire(through, f"B{k + 1}", target, end, kind, missing=missing)

    def pin_driver(self, model: DriverModel) -> None:
        logic_v = self.board.logic_v if self.board is not None else 3.3
        logic = model.logic
        high = logic.input_high_min if logic is not None else None
        needs_shifter = high is not None and high > logic_v * 0.9
        fitted = bool(getattr(self.entry, "level_shifter", None))
        shifter = None
        col = 1
        if needs_shifter and fitted:
            shifter = self.node(
                "shifter", "shifter", "Level shifter", 1, 0, f"{logic_v:g} V to 5 V"
            )
            self.wire(self.mcu, "3V3", shifter, "VA (low side)", "logic")
            self.ground(self.mcu, shifter)
            col = 2
        driver = self.node("driver", "driver", model.title, col, 0, model.vendor or None)
        self.signals(model, driver, shifter)
        if logic is not None and logic.pin:
            if logic.from_mcu:
                self.wire(self.mcu, "3V3", driver, logic.pin, "logic")
            else:
                five = self.node("logic_supply", "supply", "5 V logic supply", col - 1, -1, "5 V")
                self.wire(five, "+5V", driver, logic.pin, "logic", "5 V")
                self.wire(five, "GND", driver, "GND", "ground")
                if shifter is not None:
                    self.wire(five, "+5V", shifter, "VB (high side)", "logic", "5 V")
        self.ground(self.mcu, driver)
        self.supply(driver, model, "Motor supply")
        self.motor(driver, model, col + 1)
        for tie in model.tie_offs:
            self.out.notes.append(f"{tie.pin}: {tie.to}.")
        self.motor_encoder(1)
        self.joint_encoder(2)
        self.out.notes.append(
            "Motor power goes to the driver only. The board and the driver share GND."
        )
        if needs_shifter and not fitted:
            self.out.notes.append(
                f"The {model.title} needs at least {high:g} V for a logic high: put a"
                f" {logic_v:g} V to 5 V level shifter on its signal lines."
            )
        elif shifter is not None:
            self.out.notes.append("The signals go through the 3.3 V to 5 V level shifter.")

    def module(self, model: DriverModel) -> None:
        servo = getattr(self.entry, "servo", None)
        note = f"{servo.min_us} to {servo.max_us} µs" if servo is not None else "driver inside"
        box = self.node("motor", "motor", model.title, 1, 0, note)
        self.signals(model, box, None)
        self.ground(self.mcu, box, "GND (common)")
        self.supply(box, model, "Servo supply")
        self.joint_encoder(1)
        self.out.notes.append(
            "Never power the servo from the board's pins: give it its own supply and join the"
            " grounds."
        )


def wiring(
    profile: ps.ProfileFile, device: str, channel: int, catalog: HardwareCatalog | None = None
) -> Wiring:
    """The wiring of one channel of ``device`` (raises ``WiringError`` if there is none)."""
    found, entry = _pick(profile, device, channel)
    return _Builder(catalog or load_catalog(), profile, found, entry).build()
