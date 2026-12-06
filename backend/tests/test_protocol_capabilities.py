"""CAPABILITIES over several lines (ADR-0009): split on the device, merge on the host."""

from __future__ import annotations

import pytest

from robotic_simulator.hardware.protocol import (
    MAX_PAYLOAD,
    CapabilitiesCollector,
    FrameTooLong,
    Json0Decoder,
    Received,
    SequenceCounter,
    encode,
    split_capabilities,
)
from robotic_simulator.hardware.protocol import messages as m


def channel(ch: int) -> m.ChannelCapabilities:
    """The channel from DEVICE_PROTOCOL.md §4."""
    return m.ChannelCapabilities(
        ch=ch,
        motor=["stepper_closed_loop"],
        encoder=["quadrature", "as5047_spi"],
        control=["position", "velocity"],
        telemetry=["pos", "vel", "err", "out"],
        max_rate_hz=1000,
    )


def caps(n: int, re: int = 7) -> m.Capabilities:
    return m.Capabilities(
        s=0,
        re=re,
        channels=[channel(i) for i in range(n)],
        watchdog_ms=250,
        max_telemetry_hz=500,
        features=["set_zero", "pid_tuning", "step_test"],
    )


@pytest.mark.parametrize("n", [0, 1, 2, 3, 6, 16, 64])
def test_split_then_collect_gives_back_the_same_capabilities(n: int) -> None:
    original = caps(n)
    seq = SequenceCounter(65530)  # wraps during the split for large n
    parts = split_capabilities(original, seq)

    assert all(p.re == original.re for p in parts)
    assert [bool(p.more) for p in parts] == [True] * (len(parts) - 1) + [False]
    assert len({p.s for p in parts}) == len(parts)  # every line has its own s

    # Over the wire: every line fits and decodes.
    decoder = Json0Decoder("device")
    collector = CapabilitiesCollector(re=original.re)
    merged = None
    for part in parts:
        line = encode(part)
        assert len(line) <= MAX_PAYLOAD + len("*XXXX\n")
        [event] = decoder.feed(line)
        assert isinstance(event, Received)
        assert merged is None  # nothing before the last part
        merged = collector.add(event.message)

    assert merged is not None
    assert merged.channels == original.channels
    assert merged.more is None
    assert (merged.watchdog_ms, merged.max_telemetry_hz, merged.features) == (
        250,
        500,
        ["set_zero", "pid_tuning", "step_test"],
    )


def test_small_boards_still_send_one_line_without_more() -> None:
    for n in (0, 1, 2):
        [part] = split_capabilities(caps(n), SequenceCounter())
        assert part.more is None
        assert b'"more"' not in encode(part)


def test_lines_are_packed() -> None:
    parts = split_capabilities(caps(6), SequenceCounter())
    assert [len(p.channels) for p in parts] == [2, 2, 2]


def test_a_channel_too_big_for_one_line_is_refused() -> None:
    huge = channel(0).model_copy(update={"motor": ["m" * 600]})
    with pytest.raises(FrameTooLong):
        split_capabilities(caps(0).model_copy(update={"channels": [huge]}), SequenceCounter())
    with pytest.raises(FrameTooLong):
        split_capabilities(
            caps(0).model_copy(update={"channels": [channel(0), huge]}), SequenceCounter()
        )


def test_the_collector_rejects_replies_that_do_not_belong() -> None:
    first, second = split_capabilities(caps(3), SequenceCounter())[:2]
    with pytest.raises(ValueError, match="re=8"):
        CapabilitiesCollector(re=7).add(second.model_copy(update={"re": 8}))

    collector = CapabilitiesCollector(re=7)
    collector.add(first)
    with pytest.raises(ValueError, match="watchdog_ms"):
        collector.add(second.model_copy(update={"watchdog_ms": 100}))

    collector = CapabilitiesCollector(re=7)
    collector.add(first)
    with pytest.raises(ValueError, match="repeat"):
        collector.add(first.model_copy(update={"more": None}))
