"""Serial port discovery and display-only board hints (Phase 2, P2-T2)."""

from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path

import pytest

from robotic_simulator.hardware import discovery
from robotic_simulator.hardware.discovery import (
    PortInfo,
    board_hint,
    list_ports,
    list_ports_async,
    port_info,
    sort_ports,
)

ROOT = Path(__file__).resolve().parents[2]


@dataclass
class FakeListPortInfo:
    """The fields pyserial's ``ListPortInfo`` has."""

    device: str
    description: str | None = "n/a"
    vid: int | None = None
    pid: int | None = None
    manufacturer: str | None = None
    serial_number: str | None = None


@pytest.mark.parametrize(
    ("vid", "pid", "hint"),
    [
        (0x10C4, 0xEA60, "CP2102/CP2104 USB-UART bridge"),  # known product
        (0x1A86, 0x7523, "CH340 USB-UART bridge"),
        (0x303A, 0x1001, "ESP32-S3/C3 USB Serial/JTAG"),
        (0x0483, 0x374B, "ST-LINK/V2-1 virtual COM port (STM32 Nucleo/Discovery)"),
        (0x2E8A, 0x000A, "RP2040 (Pico SDK USB CDC)"),
        (0x10C4, 0x1234, "Silicon Labs CP210x USB-UART bridge"),  # known vendor only
        (0x2341, 0x0043, "Arduino board"),
        (0xDEAD, 0xBEEF, None),  # unknown
        (None, None, None),  # not USB
    ],
)
def test_board_hint(vid: int | None, pid: int | None, hint: str | None) -> None:
    assert board_hint(vid, pid) == hint


def test_port_info_formats_usb_ids_and_falls_back_to_the_path() -> None:
    usb = port_info(
        FakeListPortInfo(
            "/dev/ttyUSB0",
            "CP2102 USB to UART Bridge Controller",
            0x10C4,
            0xEA60,
            "Silicon Labs",
            "0001",
        )
    )
    assert usb == PortInfo(
        port="/dev/ttyUSB0",
        description="CP2102 USB to UART Bridge Controller",
        vid_pid="10C4:EA60",
        manufacturer="Silicon Labs",
        serial_number="0001",
        hint="CP2102/CP2104 USB-UART bridge",
    )
    assert usb.to_json()["vid_pid"] == "10C4:EA60"
    plain = port_info(FakeListPortInfo("/dev/ttyS0"))  # pyserial says "n/a"
    assert (plain.description, plain.vid_pid, plain.hint) == ("/dev/ttyS0", None, None)
    assert port_info(FakeListPortInfo("COM7", None)).description == "COM7"
    assert port_info(FakeListPortInfo("COM8", "x", 0x0ABC, 0x0001)).vid_pid == "0ABC:0001"


def test_usb_ports_come_first_in_natural_order() -> None:
    ports = [
        port_info(FakeListPortInfo(p, vid=v, pid=1))
        for p, v in [
            ("/dev/ttyS1", None),
            ("/dev/ttyUSB10", 0x10C4),
            ("/dev/ttyACM0", 0x2E8A),
            ("/dev/ttyUSB2", 0x1A86),
            ("/dev/ttyS0", None),
        ]
    ]
    assert [p.port for p in sort_ports(ports)] == [
        "/dev/ttyACM0",
        "/dev/ttyUSB2",
        "/dev/ttyUSB10",
        "/dev/ttyS0",
        "/dev/ttyS1",
    ]


async def test_list_ports_reads_the_os_list(monkeypatch: pytest.MonkeyPatch) -> None:
    from serial.tools import list_ports as pyserial_list_ports

    fake = [
        FakeListPortInfo("/dev/ttyS0"),
        FakeListPortInfo("/dev/ttyACM0", "Pico", 0x2E8A, 0x000A, "Raspberry Pi"),
    ]
    monkeypatch.setattr(pyserial_list_ports, "comports", lambda: fake)
    ports = list_ports()
    assert [(p.port, p.hint) for p in ports] == [
        ("/dev/ttyACM0", "RP2040 (Pico SDK USB CDC)"),
        ("/dev/ttyS0", None),
    ]
    assert await list_ports_async() == ports


def test_list_ports_works_on_this_machine() -> None:
    # Whatever is plugged in: it returns PortInfo and never raises.
    assert all(isinstance(p, PortInfo) for p in list_ports())


def test_nothing_branches_on_a_board_hint() -> None:
    """Hints are display-only: no code compares one with a value (CLAUDE.md)."""
    compare = re.compile(r"""\bhint\s*(?:===?|!==?)\s*['"]|['"]\s*(?:===?|!==?)\s*\S*\bhint\b""")
    offenders = []
    sources = ((ROOT / "backend" / "src", "*.py"), (ROOT / "frontend" / "src", "*.ts"))
    for folder, pattern in sources:
        for path in folder.rglob(pattern):
            if path == Path(discovery.__file__):
                continue
            for n, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
                if compare.search(line):
                    offenders.append(f"{path.relative_to(ROOT)}:{n}: {line.strip()}")
    assert offenders == []
