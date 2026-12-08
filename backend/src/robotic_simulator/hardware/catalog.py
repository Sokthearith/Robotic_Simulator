"""The hardware catalog and the pin checks (✅ P6-T9; ADR-0019, docs/HARDWARE_SETUP.md).

The **catalog** is data, in ``hardware/catalog/*.yaml``: the boards (GPIOs,
input-only, reserved and strapping pins, default pins), the links, the CAN
back ends (TWAI, MCP2515) with their pins, bit rates and crystals, the motor
drivers and the encoders. Boards were ported from the owner's v6 prototype
(``legacy/v6``, ``hw-catalog.js``). The frontend renders ``to_json()`` and
never names a board itself.

The **pin checks** read a hardware profile's ``board`` blocks against the
catalog and return plain-words problems (``PinProblem``):

- ``error``: the board can't work like this (a GPIO that doesn't exist, one
  the flash chip uses, an output on an input-only pin, a pin used twice, a
  CAN node id used twice, a missing pin or setting);
- ``warning``: it works, but read this first (a strapping pin, a 5 V line
  into a 3.3 V pin);
- ``info``: something the checks skipped.

Nothing here talks to a device: the ``board`` block is never sent to one.
"""

from __future__ import annotations

import functools
import re
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Literal

import yaml
from pydantic import BaseModel, ConfigDict, Field, ValidationError

from robotic_simulator.hardware.profiles import schema as ps
from robotic_simulator.model.loader import did_you_mean

CATALOG_DIR = Path(__file__).resolve().parent / "catalog"
"""The shipped catalog: ``boards.yaml``, ``links.yaml``, ``can.yaml``, ``drivers.yaml``,
``encoders.yaml``."""

Level = Literal["error", "warning", "info"]
Direction = Literal["in", "out"]
SimpleApi = Literal["tested", "untested", "no"]


class CatalogError(ValueError):
    """A catalog file that doesn't load (a bug in the shipped data, or a bad edit)."""


@dataclass(frozen=True)
class PinProblem:
    """One problem in a profile's ``board`` block, in plain words.

    ``path`` points into the profile (``devices[0].board.can.pins.cs``);
    ``pin`` is the GPIO the problem is about, when there is one.
    """

    level: Level
    path: str
    message: str
    pin: int | None = None

    def to_json(self) -> dict[str, Any]:
        return {"level": self.level, "path": self.path, "pin": self.pin, "message": self.message}


# --------------------------------------------------------------------------
# The catalog's data
# --------------------------------------------------------------------------
class _Data(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


Id = str


class PinRole(_Data):
    """A pin a part takes: ``step``, ``cs``, ``enc_a``…"""

    role: str = Field(pattern=r"^[a-z][a-z0-9_]{0,31}$")
    title: str
    direction: Direction
    required: bool = False
    fixed: int | None = Field(
        default=None, description="The simple Arduino API always uses this GPIO"
    )


class Setting(_Data):
    """A whole-number setting of a motor or encoder (``node_id``, ``cpr``…)."""

    name: str
    title: str
    min: int
    max: int
    required: bool = False


class Board(_Data):
    id: Id = Field(pattern=r"^[a-z][a-z0-9_]*$")
    title: str
    family: Literal["esp32", "esp32s3", "esp32c3", "avr", "rp2040", "stm32"]
    simple_api: SimpleApi
    arduino_board: str
    links: tuple[Id, ...]
    can_backends: tuple[Id, ...] = ()
    pin_checks: bool = True
    pin_format: str = "GPIO {}"
    gpios: frozenset[int] = frozenset()
    input_only: frozenset[int] = frozenset()
    reserved: Mapping[int, str] = Field(default_factory=dict)
    strapping: Mapping[int, str] = Field(default_factory=dict)
    caution: Mapping[int, str] = Field(default_factory=dict)
    encoder_pins: frozenset[int] | None = None
    defaults: Mapping[str, Mapping[str, int]] = Field(default_factory=dict)
    doc: str | None = None
    notes: str | None = None

    def pin(self, gpio: int) -> str:
        """How this board names a pin: ``GPIO 5``, ``pin 22``, ``GP2``."""
        return self.pin_format.format(gpio)


class Link(_Data):
    id: Id
    title: str
    notes: str | None = None


class CanBackend(_Data):
    id: Id
    title: str
    pins: tuple[PinRole, ...]
    crystals_hz: tuple[int, ...] = ()
    warning: str | None = None
    notes: str | None = None


class Transceiver(_Data):
    id: str
    title: str
    backend: Id
    warning: str | None = None


class Variant(_Data):
    """A motor type and the encoder type that goes with it (as CAPABILITIES says)."""

    motor: str
    encoder: str


class Driver(_Data):
    id: Id
    title: str
    sketch: str
    needs_can: bool = False
    variants: tuple[Variant, ...] = Field(min_length=1)
    pins: tuple[PinRole, ...] = ()
    settings: tuple[Setting, ...] = ()
    notes: str | None = None


class Encoder(_Data):
    id: Id
    title: str
    sketch: str | None = None
    pins: tuple[PinRole, ...] = ()
    settings: tuple[Setting, ...] = ()


_RANGE = re.compile(r"^\s*(\d+)\s*-\s*(\d+)\s*$")


def _pins(items: Iterable[Any], where: str) -> list[int]:
    """``[0-3, 5]`` → ``[0, 1, 2, 3, 5]`` (YAML reads ``0-3`` as a string)."""
    out: list[int] = []
    for item in items:
        if isinstance(item, int) and not isinstance(item, bool):
            out.append(item)
            continue
        match = _RANGE.match(str(item))
        if match is None or int(match[1]) > int(match[2]):
            raise CatalogError(f"{where}: '{item}' isn't a GPIO or a range like 6-11")
        out.extend(range(int(match[1]), int(match[2]) + 1))
    return out


def _notes(notes: Mapping[Any, str], where: str) -> dict[int, str]:
    out: dict[int, str] = {}
    for key, text in notes.items():
        for pin in _pins([key], where):
            out[pin] = text
    return out


def _board_data(raw: dict[str, Any], where: str) -> dict[str, Any]:
    data = dict(raw)
    for key in ("gpios", "input_only", "encoder_pins"):
        if data.get(key) is not None:
            data[key] = _pins(data[key], f"{where}.{key}")
    for key in ("reserved", "strapping", "caution"):
        if data.get(key) is not None:
            data[key] = _notes(data[key], f"{where}.{key}")
    return data


def _read(path: Path) -> dict[str, Any]:
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        raise CatalogError(f"{path.name}: {exc}") from exc
    if not isinstance(data, dict):
        raise CatalogError(f"{path.name}: expected a YAML mapping")
    return data


def _list(data: dict[str, Any], key: str, file: str) -> list[dict[str, Any]]:
    items = data.get(key)
    if not isinstance(items, list) or not all(isinstance(i, dict) for i in items):
        raise CatalogError(f"{file}: '{key}' must be a list of mappings")
    return items


def _boards(raw: list[dict[str, Any]]) -> list[Board]:
    """Resolve ``extends`` (a shallow copy of an earlier board), then validate."""
    by_id: dict[str, dict[str, Any]] = {}
    out: list[Board] = []
    for i, item in enumerate(raw):
        where = f"boards.yaml: boards[{i}]"
        item = dict(item)
        parent = item.pop("extends", None)
        if parent is not None:
            if parent not in by_id:
                raise CatalogError(f"{where}: extends '{parent}', which isn't listed above it")
            item = {**{k: v for k, v in by_id[parent].items() if k not in ("doc", "notes")}, **item}
        by_id[str(item.get("id"))] = item
        try:
            out.append(Board.model_validate(_board_data(item, where)))
        except ValidationError as exc:
            raise CatalogError(f"{where}: {exc}") from exc
    return out


def _validated(model: type[BaseModel], items: list[dict[str, Any]], where: str) -> list[Any]:
    out = []
    for i, item in enumerate(items):
        try:
            out.append(model.model_validate(item))
        except ValidationError as exc:
            raise CatalogError(f"{where}[{i}]: {exc}") from exc
    return out


def _unique(kind: str, ids: Iterable[str]) -> None:
    seen: set[str] = set()
    for i in ids:
        if i in seen:
            raise CatalogError(f"{kind} '{i}' is listed twice")
        seen.add(i)


@dataclass(frozen=True)
class HardwareCatalog:
    """Everything the hardware setup offers. ``load_catalog()`` reads it."""

    boards: tuple[Board, ...]
    links: tuple[Link, ...]
    can_backends: tuple[CanBackend, ...]
    bitrates: tuple[int, ...]
    transceivers: tuple[Transceiver, ...]
    drivers: tuple[Driver, ...]
    encoders: tuple[Encoder, ...]
    _by_motor: dict[str, tuple[Driver, Variant]] = field(
        default_factory=dict, compare=False, repr=False
    )

    def __post_init__(self) -> None:
        for kind, items in (
            ("board", self.boards),
            ("link", self.links),
            ("CAN back end", self.can_backends),
            ("driver", self.drivers),
            ("encoder", self.encoders),
        ):
            _unique(kind, (x.id for x in items))
        links = {x.id for x in self.links}
        backends = {x.id for x in self.can_backends}
        encoders = {x.id for x in self.encoders}
        for board in self.boards:
            for link in board.links:
                if link not in links:
                    raise CatalogError(f"board '{board.id}': unknown link '{link}'")
            for backend in board.can_backends:
                if backend not in backends:
                    raise CatalogError(f"board '{board.id}': unknown CAN back end '{backend}'")
        for t in self.transceivers:
            if t.backend not in backends:
                raise CatalogError(f"transceiver '{t.id}': unknown CAN back end '{t.backend}'")
        for driver in self.drivers:
            for v in driver.variants:
                if v.encoder not in encoders:
                    raise CatalogError(f"driver '{driver.id}': unknown encoder '{v.encoder}'")
                if v.motor in self._by_motor:
                    raise CatalogError(f"motor type '{v.motor}' belongs to two drivers")
                self._by_motor[v.motor] = (driver, v)

    # ----- lookups -----
    def board(self, board_id: str) -> Board | None:
        return next((b for b in self.boards if b.id == board_id), None)

    def can_backend(self, backend_id: str) -> CanBackend | None:
        return next((c for c in self.can_backends if c.id == backend_id), None)

    def encoder(self, encoder_id: str) -> Encoder | None:
        return next((e for e in self.encoders if e.id == encoder_id), None)

    def transceiver(self, name: str) -> Transceiver | None:
        return next((t for t in self.transceivers if t.id.lower() == name.lower()), None)

    def driver_for(self, motor_type: str) -> tuple[Driver, Variant] | None:
        """The driver whose variant has this motor type, and that variant."""
        return self._by_motor.get(motor_type)

    # ----- JSON for the frontend (HardwareCatalogJson) -----
    def to_json(self) -> dict[str, Any]:
        return {
            "boards": [_board_json(b) for b in self.boards],
            "links": [x.model_dump() for x in self.links],
            "can_backends": [
                {**c.model_dump(), "pins": [p.role for p in c.pins], "pin_roles": _roles(c.pins)}
                for c in self.can_backends
            ],
            "bitrates": list(self.bitrates),
            "transceivers": [t.model_dump() for t in self.transceivers],
            "drivers": [
                {**d.model_dump(), "pins": [p.role for p in d.pins], "pin_roles": _roles(d.pins)}
                for d in self.drivers
            ],
            "encoders": [
                {**e.model_dump(), "pins": [p.role for p in e.pins], "pin_roles": _roles(e.pins)}
                for e in self.encoders
            ],
        }

    # ----- checks -----
    def check(self, profile: ps.ProfileFile) -> list[PinProblem]:
        """Every problem in the profile's ``board`` blocks (devices without one: none)."""
        problems: list[PinProblem] = []
        for i, device in enumerate(profile.devices):
            if device.board is not None:
                problems += _DeviceCheck(self, profile, i).run()
        return problems


def _roles(pins: Iterable[PinRole]) -> list[dict[str, Any]]:
    return [p.model_dump() for p in pins]


def _board_json(board: Board) -> dict[str, Any]:
    roles: dict[int, list[str]] = {}
    for group, pins in board.defaults.items():
        for role, gpio in pins.items():
            roles.setdefault(gpio, []).append(f"{group}_{role}")
    pins_json = []
    for gpio in sorted(board.gpios):
        entry: dict[str, Any] = {"pin": gpio, "name": board.pin(gpio), "roles": []}
        if gpio in board.input_only:
            entry["roles"].append("input_only")
        if board.encoder_pins is not None and gpio in board.encoder_pins:
            entry["roles"].append("encoder")
        entry["roles"] += roles.get(gpio, [])
        if gpio in board.reserved:
            entry["roles"].append("reserved")
            entry["reserved"] = board.reserved[gpio]
            entry["warning"] = board.reserved[gpio]
        elif gpio in board.strapping:
            entry["roles"].append("strapping")
            entry["warning"] = board.strapping[gpio]
        elif gpio in board.caution:
            entry["warning"] = board.caution[gpio]
        pins_json.append(entry)
    return {
        "id": board.id,
        "title": board.title,
        "family": board.family,
        "simple_api": board.simple_api,
        "sketch": board.simple_api != "no",
        "arduino_board": board.arduino_board,
        "links": list(board.links),
        "can_backends": list(board.can_backends),
        "pin_checks": board.pin_checks,
        "defaults": {k: dict(v) for k, v in board.defaults.items()},
        "doc": board.doc,
        "notes": board.notes,
        "pins": pins_json,
    }


def load_catalog(directory: Path | None = None) -> HardwareCatalog:
    """Read the catalog's YAML files (the shipped ones by default, read once)."""
    if directory is None:
        return _shipped()
    return _load(directory)


@functools.cache
def _shipped() -> HardwareCatalog:
    return _load(CATALOG_DIR)


def _load(directory: Path) -> HardwareCatalog:
    boards = _read(directory / "boards.yaml")
    links = _read(directory / "links.yaml")
    can = _read(directory / "can.yaml")
    drivers = _read(directory / "drivers.yaml")
    encoders = _read(directory / "encoders.yaml")
    bitrates = can.get("bitrates")
    if not isinstance(bitrates, list) or not all(isinstance(b, int) for b in bitrates):
        raise CatalogError("can.yaml: 'bitrates' must be a list of whole numbers (bit/s)")
    return HardwareCatalog(
        boards=tuple(_boards(_list(boards, "boards", "boards.yaml"))),
        links=tuple(_validated(Link, _list(links, "links", "links.yaml"), "links.yaml: links")),
        can_backends=tuple(
            _validated(CanBackend, _list(can, "backends", "can.yaml"), "can.yaml: backends")
        ),
        bitrates=tuple(bitrates),
        transceivers=tuple(
            _validated(
                Transceiver, _list(can, "transceivers", "can.yaml"), "can.yaml: transceivers"
            )
        ),
        drivers=tuple(
            _validated(Driver, _list(drivers, "drivers", "drivers.yaml"), "drivers.yaml: drivers")
        ),
        encoders=tuple(
            _validated(
                Encoder, _list(encoders, "encoders", "encoders.yaml"), "encoders.yaml: encoders"
            )
        ),
    )


# --------------------------------------------------------------------------
# The checks
# --------------------------------------------------------------------------
def _listed(items: Iterable[object]) -> str:
    words = [str(x) for x in items]
    if len(words) <= 1:
        return "".join(words)
    return ", ".join(words[:-1]) + " or " + words[-1]


def joint_names(profile: ps.ProfileFile, device: str) -> dict[int, str]:
    """Channel → the joint the profile maps to it, for one device."""
    return {
        entry.channel: joint
        for joint, entry in profile.mapping.items()
        if entry is not None and entry.device == device
    }


class _DeviceCheck:
    """The checks of one device's ``board`` block."""

    def __init__(self, catalog: HardwareCatalog, profile: ps.ProfileFile, index: int) -> None:
        self.catalog = catalog
        self.device = profile.devices[index]
        assert self.device.board is not None
        self.block = self.device.board
        self.root = f"devices[{index}]"
        self.joints = joint_names(profile, self.device.name)
        self.problems: list[PinProblem] = []
        self.claims: dict[int, str] = {}
        self.board: Board | None = None

    def add(self, level: Level, path: str, message: str, pin: int | None = None) -> None:
        self.problems.append(PinProblem(level, f"{self.root}.{path}", message, pin))

    def channel_name(self, ch: int) -> str:
        joint = self.joints.get(ch)
        return f"channel {ch} ({joint})" if joint else f"channel {ch}"

    def run(self) -> list[PinProblem]:
        board = self.catalog.board(self.block.id)
        if board is None:
            known = [b.id for b in self.catalog.boards]
            self.add(
                "error",
                "board.id",
                f"board '{self.block.id}' isn't in the hardware catalog"
                f"{did_you_mean(self.block.id, known)} (boards: {', '.join(known)})",
            )
            return self.problems
        self.board = board
        if self.block.link not in board.links:
            self.add(
                "error",
                "board.link",
                f"the {board.title} can't use the link '{self.block.link}'"
                f" (it offers: {', '.join(board.links)})",
            )
        if not board.pin_checks:
            self.add(
                "info",
                "board.id",
                f"pins on the {board.title} aren't checked yet: {board.notes or 'see its page'}",
            )
        self.check_can()
        self.check_channels()
        return self.problems

    # ----- pins -----
    def claim(self, gpio: int, title: str, path: str, role: PinRole, encoder: bool = False) -> None:
        board = self.board
        assert board is not None
        if not board.pin_checks:
            return
        name = board.pin(gpio)
        if gpio not in board.gpios:
            self.add("error", path, f"{title}: {name} doesn't exist on the {board.title}", gpio)
            return
        if gpio in board.reserved:
            self.add(
                "error",
                path,
                f"{title}: {name} is {board.reserved[gpio]}: pick another pin",
                gpio,
            )
            return
        if role.direction == "out" and gpio in board.input_only:
            self.add(
                "error",
                path,
                f"{title}: {name} is input-only, so it can't drive an output: pick another pin",
                gpio,
            )
            return
        if encoder and board.encoder_pins is not None and gpio not in board.encoder_pins:
            allowed = _listed(sorted(board.encoder_pins))
            self.add(
                "error",
                path,
                f"{title}: {name} isn't an interrupt pin; encoders on the {board.title}"
                f" need one of {allowed}",
                gpio,
            )
            return
        if gpio in self.claims:
            self.add("error", path, f"{title}: {name} is already used by {self.claims[gpio]}", gpio)
            return
        self.claims[gpio] = title
        note = board.strapping.get(gpio) or board.caution.get(gpio)
        if note:
            self.add("warning", path, f"{title}: {name} is {note}", gpio)

    def pin_set(
        self,
        given: Mapping[str, int],
        roles: Iterable[tuple[PinRole, bool]],
        where: str,
        prefix: str,
        owner: str,
    ) -> None:
        """Check one pin map against the roles it may have (role, is an encoder pin)."""
        roles = list(roles)
        known = {r.role for r, _ in roles}
        for role in given:
            if role not in known:
                listed = ", ".join(sorted(known)) or "none"
                self.add(
                    "error",
                    f"{where}.{role}",
                    f"{prefix}'{role}' isn't a pin of {owner}"
                    f"{did_you_mean(role, known)} (its pins: {listed})",
                )
        for role, encoder in roles:
            title = f"{prefix}{role.title}"
            gpio = given.get(role.role)
            path = f"{where}.{role.role}"
            if role.fixed is not None:
                if gpio is not None and gpio != role.fixed:
                    assert self.board is not None
                    self.add(
                        "error",
                        path,
                        f"{title}: the simple Arduino API wires it to"
                        f" {self.board.pin(role.fixed)}, not {self.board.pin(gpio)}:"
                        f" set {role.fixed} or leave it out",
                        gpio,
                    )
                    continue
                gpio = role.fixed
            if gpio is None:
                if role.required:
                    self.add("error", path, f"{title}: choose a pin ({role.role})")
                continue
            self.claim(gpio, title, path, role, encoder)

    # ----- CAN -----
    def odrive_channels(self) -> list[ps.ChannelEntry]:
        out = []
        for entry in self.device.channels:
            found = self.catalog.driver_for(entry.motor.type)
            if found is not None and found[0].needs_can:
                out.append(entry)
        return out

    def check_can(self) -> None:
        board = self.board
        assert board is not None
        can = self.block.can
        odrives = self.odrive_channels()
        if can is None:
            if odrives:
                names = _listed(self.channel_name(c.ch) for c in odrives)
                self.add(
                    "error",
                    "board",
                    f"{names} drives an ODrive over CAN, but the board has no CAN bus:"
                    " add one (board.can: twai or mcp2515)",
                )
            return
        backend = self.catalog.can_backend(can.backend)
        if can.backend not in board.can_backends or backend is None:
            offers = (
                f"it offers: {', '.join(board.can_backends)}"
                if board.can_backends
                else "it has no CAN back end in this catalog"
            )
            self.add(
                "error",
                "board.can.backend",
                f"the {board.title} can't run the CAN back end '{can.backend}' ({offers})",
            )
            return
        if not odrives:
            self.add(
                "info",
                "board.can",
                "the CAN bus is set up but no channel is an ODrive: the sketch leaves it out",
            )
        if can.bitrate not in self.catalog.bitrates:
            self.add(
                "error",
                "board.can.bitrate",
                f"CAN bit rate {can.bitrate} isn't one the board can run:"
                f" use {_listed(self.catalog.bitrates)} (an ODrive's default is 250000)",
            )
        if backend.crystals_hz:
            if can.crystal_hz is None:
                self.add(
                    "error",
                    "board.can.crystal_hz",
                    "the module's crystal is missing: crystal_hz"
                    f" ({_listed(backend.crystals_hz)}); it is printed on the module's"
                    " metal can (8.000 = 8 MHz)",
                )
            elif can.crystal_hz not in backend.crystals_hz:
                self.add(
                    "error",
                    "board.can.crystal_hz",
                    f"crystal_hz {can.crystal_hz} isn't an MCP2515 crystal:"
                    f" use {_listed(backend.crystals_hz)}",
                )
        elif can.crystal_hz is not None:
            self.add(
                "warning",
                "board.can.crystal_hz",
                f"crystal_hz is for an MCP2515 module: {backend.title} ignores it",
            )
        if backend.warning:
            self.add("warning", "board.can.backend", backend.warning)
        if can.transceiver:
            chip = self.catalog.transceiver(can.transceiver)
            if chip is not None and chip.backend != can.backend:
                self.add(
                    "warning",
                    "board.can.transceiver",
                    f"the {chip.id} goes with the back end '{chip.backend}',"
                    f" but this bus is '{can.backend}'",
                )
            elif chip is not None and chip.warning:
                self.add("warning", "board.can.transceiver", chip.warning)
        self.pin_set(
            can.pins,
            ((r, False) for r in backend.pins),
            "board.can.pins",
            "",
            f"the {backend.title}",
        )
        self.check_nodes(odrives)

    def check_nodes(self, odrives: list[ps.ChannelEntry]) -> None:
        seen: dict[int, int] = {}
        for entry in odrives:
            node = (entry.motor.model_extra or {}).get("node_id")
            if not isinstance(node, int) or isinstance(node, bool):
                continue  # check_settings says it
            if node in seen:
                k = self.channel_index(entry.ch)
                self.add(
                    "error",
                    f"channels[{k}].motor.node_id",
                    f"CAN node id {node} is used by {self.channel_name(seen[node])} and"
                    f" {self.channel_name(entry.ch)}: every ODrive axis needs its own",
                )
            else:
                seen[node] = entry.ch

    # ----- channels -----
    def channel_index(self, ch: int) -> int:
        return next(k for k, c in enumerate(self.device.channels) if c.ch == ch)

    def check_channels(self) -> None:
        pins_of = {entry.ch: (k, entry.pins) for k, entry in enumerate(self.block.channels)}
        for k, entry in enumerate(self.device.channels):
            name = self.channel_name(entry.ch)
            label = name[0].upper() + name[1:]
            found = self.catalog.driver_for(entry.motor.type)
            board_k, given = pins_of.get(entry.ch, (None, {}))
            where = f"board.channels[{board_k}].pins" if board_k is not None else "board.channels"
            if found is None:
                self.add(
                    "warning",
                    f"channels[{k}].motor.type",
                    f"{name}: no driver in the hardware catalog has motor type"
                    f" '{entry.motor.type}', so its pins aren't checked",
                )
                continue
            driver, variant = found
            if entry.encoder.type != variant.encoder:
                self.add(
                    "error",
                    f"channels[{k}].encoder.type",
                    f"{name}: motor type '{entry.motor.type}' ({driver.title}) goes with"
                    f" encoder '{variant.encoder}', not '{entry.encoder.type}'",
                )
                continue
            encoder = self.catalog.encoder(variant.encoder)
            assert encoder is not None
            self.check_settings(k, name, "motor", entry.motor, driver.settings)
            self.check_settings(k, name, "encoder", entry.encoder, encoder.settings)
            roles = [(r, False) for r in driver.pins] + [(r, True) for r in encoder.pins]
            what = f"a {driver.title}" + (f" with an {encoder.title}" if encoder.pins else "")
            self.pin_set(given, roles, where, f"{label} ", what)

    def check_settings(
        self, k: int, name: str, part: str, given: ps.Part, settings: Iterable[Setting]
    ) -> None:
        extra = given.model_extra or {}
        for s in settings:
            path = f"channels[{k}].{part}.{s.name}"
            value = extra.get(s.name)
            if value is None:
                if s.required:
                    self.add(
                        "error",
                        path,
                        f"{name} needs its {s.title}: {part}.{s.name} ({s.min} to {s.max})",
                    )
                continue
            if not isinstance(value, int) or isinstance(value, bool) or not s.min <= value <= s.max:
                self.add(
                    "error",
                    path,
                    f"{name}: {s.title} ({part}.{s.name}) must be a whole number"
                    f" from {s.min} to {s.max}, not {value!r}",
                )


def check_profile(
    profile: ps.ProfileFile, catalog: HardwareCatalog | None = None
) -> list[PinProblem]:
    """The pin problems of ``profile`` against ``catalog`` (the shipped one by default)."""
    return (catalog or load_catalog()).check(profile)


def errors(problems: Iterable[PinProblem]) -> list[PinProblem]:
    return [p for p in problems if p.level == "error"]
