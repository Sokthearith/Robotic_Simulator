"""The v0 telemetry bandwidth table in DEVICE_PROTOCOL.md §8 (P5-T9).

``tools/measure_bandwidth.py`` writes the table; these tests check it against
what the Python codec produces, that it is a true worst case for the values a
device sends, that the rates follow from the stated link budgets, and that the
committed doc is current (run ``python tools/measure_bandwidth.py --write``).
When the firmware's PC build is there, they also check that ``native_device``
never sends a longer line than the table says.
"""

from __future__ import annotations

import importlib.util
import math
import os
import random
import sys
from pathlib import Path

import pytest

from robotic_simulator.hardware.protocol import encode
from robotic_simulator.hardware.protocol import messages as m

ROOT = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location(
    "measure_bandwidth", ROOT / "tools" / "measure_bandwidth.py"
)
assert _spec and _spec.loader
tool = importlib.util.module_from_spec(_spec)
sys.modules["measure_bandwidth"] = tool
_spec.loader.exec_module(tool)

SIZES = [(c, f) for c in range(1, 8) for f in range(1, 6)]


def round6(x: float) -> float:
    """The firmware's rounding of telemetry values (Device.cpp)."""
    r = round(x * 1e6) / 1e6
    return r if math.isfinite(r) else x


@pytest.mark.parametrize(("channels", "fields"), SIZES)
def test_table_is_the_codec_line_length(channels: int, fields: int) -> None:
    line = encode(m.Telemetry(s=65535, t_us=999_999_999_999, d=[[-12.345678] * fields] * channels))
    assert line.endswith(b"\n") and line[-6:-5] == b"*"
    assert tool.table()[channels, fields] == len(line)


def test_the_table_is_a_worst_case_for_device_values() -> None:
    """Values |x| < 100 rounded to 6 decimals, any s, t_us < 10**12: never longer."""
    rng = random.Random(9)
    edge = [-99.999999, 99.999999, -0.000001, -5e-06, -1.5e-05, -0.000123, -0.0, 0.0]
    worst = tool.table()
    for channels, fields in SIZES:
        for _ in range(60):
            rows = [
                [
                    round6(rng.choice(edge) if rng.random() < 0.3 else rng.uniform(-100, 100))
                    for _ in range(fields)
                ]
                for _ in range(channels)
            ]
            assert all(abs(v) < 100 for row in rows for v in row)
            msg = m.Telemetry(s=rng.randrange(65536), t_us=rng.randrange(10**12), d=rows)
            assert len(encode(msg)) <= worst[channels, fields], msg


def test_rates_follow_from_the_budgets() -> None:
    assert tool.serial_budget() == 921_600 / 10 / 2 == 46_080
    assert tool.tcp_budget() == 2_000_000 / 8 / 2 == 125_000
    for nbytes in tool.table().values():
        hz = tool.serial_hz(nbytes)
        assert hz * nbytes <= 46_080 < (hz + 1) * nbytes
        hz = tool.tcp_hz(nbytes)
        assert hz * (nbytes + 40) <= 125_000 < (hz + 1) * (nbytes + 40)


def test_decision_6_verdict() -> None:
    """500 Hz x 2 channels x pos, vel, err against 50 % of 921,600 baud."""
    v = tool.verdict()
    assert v.line_bytes == tool.line_bytes(2, 3)
    assert v.needed == 500 * v.line_bytes
    assert v.budget == 46_080
    assert v.v0_carries_it == (v.needed <= v.budget)
    assert v.max_hz == tool.serial_hz(v.line_bytes)
    text = tool.render_block()
    if v.v0_carries_it:
        assert "stays 🔮 future" in text
    else:
        assert "v0 can't carry it" in text and "goes into the Phase 6 plan" in text


def test_doc_table_is_current() -> None:
    text = tool.DOC.read_text(encoding="utf-8")
    block = tool.doc_block(text)
    assert block is not None, "DEVICE_PROTOCOL.md §8 has no bandwidth table markers"
    assert block == tool.render_block(), "run: python tools/measure_bandwidth.py --write"
    section = text[text.index("## 8.") :]
    assert block in section, "the table belongs in §8"


CONFIGURED = os.environ.get("ROBOSIM_FIRMWARE_BIN")
BINARY = (
    Path(CONFIGURED)
    if CONFIGURED
    else ROOT / "firmware" / ".pio" / "build" / "native_device" / "program"
)


@pytest.mark.skipif(sys.platform == "win32", reason="native_device needs Linux or macOS")
@pytest.mark.skipif(
    not (BINARY.is_file() and os.access(BINARY, os.X_OK)),
    reason="the firmware's PC build isn't built: pio run -e native_device -d firmware",
)
@pytest.mark.parametrize(("channels", "fields"), [(2, 3), (7, 5)])
def test_native_device_lines_fit_the_worst_case(channels: int, fields: int) -> None:
    longest, mean, count = tool.measure_native(BINARY, channels, fields, seconds=0.3)
    assert count >= 10
    assert mean <= longest <= tool.table()[channels, fields]
