"""The conformance tool against the simple Arduino API's own sketch (P5-T12).

``native_easy`` (firmware/src/native_easy/) is the ``01_ODriveCAN`` example
sketch, unchanged, built for the PC: its CAN bus is a ``SimCanBus`` with a
``SimODrive`` on node 2. It serves on a pseudo-terminal (``--pty``) or on TCP
(``--tcp``) like a board, so the tool connects to it as to a board
(``--serial PORT`` / ``--tcp HOST:PORT``): one device for the whole run, no
test hooks. Checks that need a device program or two channels are skipped,
as on the owner's bench.

PLAN-phase-5.md, Step 6 acceptance: the sketch "passes the conformance suite
at both levels". That needs the ODrive channel driver (P5-T11): until
``odrive/ODriveChannel.h`` is in the library the sketch can't start, so those
tests are skipped, and one test checks that it says why instead.

The binary is ``$ROBOSIM_EASY_BIN``, else this module builds it with
PlatformIO (``pio run -e native_easy -d firmware``); without PlatformIO the
tests are skipped.
"""

from __future__ import annotations

import io
import os
import select
import shutil
import subprocess
import sys
import time
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

import pytest

from robotic_simulator.conformance import cli as tool

REPO = Path(__file__).resolve().parents[2]
FIRMWARE = REPO / "firmware"
DEFAULT_BINARY = FIRMWARE / ".pio" / "build" / "native_easy" / "program"
CONFIGURED = os.environ.get("ROBOSIM_EASY_BIN")
HAS_ODRIVE_CHANNEL = (FIRMWARE / "lib/RoboSimDevice/src/odrive/ODriveChannel.h").is_file()

pytestmark = pytest.mark.skipif(sys.platform == "win32", reason="pseudo-terminals")

needs_odrive_channel = pytest.mark.skipif(
    not HAS_ODRIVE_CHANNEL,
    reason="TODO(P5-T12): the sketch's ODrive needs ODriveChannel (P5-T11), not merged yet",
)


def find_pio() -> str | None:
    """PlatformIO on PATH, or in its default install folder."""
    found = shutil.which("pio") or shutil.which("platformio")
    if found:
        return found
    default = Path.home() / ".platformio" / "penv" / "bin" / "pio"
    return str(default) if default.is_file() else None


@pytest.fixture(scope="module")
def program() -> Path:
    if CONFIGURED:
        binary = Path(CONFIGURED)
        assert binary.is_file(), f"ROBOSIM_EASY_BIN={CONFIGURED}: no such file"
        return binary
    pio = find_pio()
    if pio is None:
        pytest.skip("PlatformIO isn't installed: can't build native_easy")
    build = subprocess.run(
        [pio, "run", "-e", "native_easy", "-d", str(FIRMWARE)],
        capture_output=True,
        text=True,
        timeout=900,
        check=False,
    )
    assert build.returncode == 0, build.stdout[-4000:] + build.stderr[-4000:]
    return DEFAULT_BINARY


@contextmanager
def serving(program: Path, link: str) -> Iterator[str]:
    """Run the sketch on a pty or TCP; yields its port or address (its first stdout line)."""
    where = ["--pty"] if link == "pty" else ["--tcp", "127.0.0.1:0"]
    proc = subprocess.Popen(
        [str(program), *where],
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        assert proc.stdout is not None
        ready, _, _ = select.select([proc.stdout], [], [], 10.0)
        assert ready, "native_easy didn't print its port or address"
        yield proc.stdout.readline().strip()
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def conformance(*argv: str) -> tuple[int, str]:
    """Run the tool in-process; its exit code and output."""
    out = io.StringIO()
    try:
        code = tool.main(list(argv), out=out)
    except SystemExit as exc:  # argparse
        code = int(exc.code or 0)
    return code, out.getvalue()


@needs_odrive_channel
@pytest.mark.parametrize("link", ["pty", "tcp"])
@pytest.mark.parametrize("level", ["protocol", "motion"])
def test_the_odrive_sketch_passes_both_levels(program: Path, level: str, link: str) -> None:
    with serving(program, link) as where:
        target = ["--serial", where] if link == "pty" else ["--tcp", where]
        motion = ["--allow-motion"] if level == "motion" else []
        code, out = conformance(*target, "--level", level, *motion)
    assert code == 0, out
    assert "robosim-easy" in out and "0 failed" in out


@pytest.mark.skipif(HAS_ODRIVE_CHANNEL, reason="ODriveChannel is in: the sketch starts")
def test_until_p5_t11_the_sketch_says_why_it_cannot_start(program: Path) -> None:
    with serving(program, "pty") as port:
        fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            seen = b""
            deadline = time.monotonic() + 5.0
            while b"\n" not in seen and time.monotonic() < deadline:
                if select.select([fd], [], [], 0.5)[0]:
                    seen += os.read(fd, 4096)
        finally:
            os.close(fd)
    assert seen.startswith(b"# robosim: not started: "), seen
    assert b"ODriveChannel" in seen or b"ODrive channel driver" in seen, seen
