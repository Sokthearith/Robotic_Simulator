"""The telemetry rate a link can sustain, and ``hw.telemetry_auto`` (Phase 7, P7-T23).

``frame_bytes`` is one worst-case ``TELEMETRY`` frame on the wire for the
encoding (``v0`` line or ``bin1`` frame, DEVICE_PROTOCOL.md §8), channels and
fields; ``link_bytes_per_s`` what the link carries (a serial port: baud / 10,
a network device: 2 Mbit/s with 40 bytes of TCP/IP per frame). ``best_rate``
is the highest whole rate that keeps the link ≤ ``LINK_BUDGET`` busy, never
above the device's ``max_telemetry_hz``. All pure.

``hw.telemetry_auto {device, on}``: with ``on``, the device is set to
``best_rate`` (like ``hw.telemetry_rate``, so ``hw.device`` follows when the
rate changes) and the answer is ``hw.telemetry_budget {auto: true, hz, load,
encoding}``; ``on: false`` keeps the rate it has and answers the same message
with ``auto: false``. While the rate is automatic, the frames are counted
every ``CHECK_S`` of device time: when fewer than ``DROP_SHARE`` of the
expected ones arrived, an unsolicited ``hw.telemetry_budget`` says how many
were lost (``dropped``).
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

from pydantic import BaseModel

from robotic_simulator.api import schemas as s
from robotic_simulator.hardware.manager import DeviceChanged, TelemetryFrame
from robotic_simulator.hardware.protocol import bin1
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.hardware.protocol.json0 import encode
from robotic_simulator.session.robot_session import SessionError

if TYPE_CHECKING:
    from robotic_simulator.hardware.manager import HwEvent
    from robotic_simulator.session.hardware import SessionHardware

LINK_BUDGET = 0.5
"""The share of a link the automatic telemetry rate may use (Phase 5 decision 6)."""
TCP_BITS_PER_S = 2_000_000
TCP_HEADER_BYTES = 40
BITS_PER_BYTE = 10
"""A serial byte: start + 8 data + stop."""
CHECK_S = 1.0
DROP_SHARE = 0.9


def frame_bytes(encoding: str, channels: int, fields: int) -> int:
    """Bytes of one worst-case ``TELEMETRY`` on the wire (``*XXXX\\n`` or COBS included)."""
    row = [-123.456789] * max(fields, 1)
    msg = m.Telemetry(s=65535, t_us=999_999_999_999, d=[row] * max(channels, 1))
    return len(bin1.encode(msg) if encoding == "bin1" else encode(msg))


def link_bytes_per_s(transport: str, baud: int) -> float:
    """What the link carries, bytes per second (a network device: before headers)."""
    if transport == "tcp":
        return TCP_BITS_PER_S / 8
    return baud / BITS_PER_BYTE


def best_rate(
    encoding: str, transport: str, baud: int, channels: int, fields: int, max_hz: int
) -> tuple[int, float]:
    """The highest rate ≤ ``max_hz`` keeping the link ≤ ``LINK_BUDGET`` busy, and the
    share of the link it uses."""
    hz = max(
        1,
        min(
            max_hz,
            math.floor(LINK_BUDGET / per_frame_load(encoding, transport, baud, channels, fields)),
        ),
    )
    return hz, hz * per_frame_load(encoding, transport, baud, channels, fields)


def per_frame_load(encoding: str, transport: str, baud: int, channels: int, fields: int) -> float:
    """The share of the link one frame per second takes."""
    size = frame_bytes(encoding, channels, fields)
    if transport == "tcp":
        size += TCP_HEADER_BYTES
    return size / link_bytes_per_s(transport, baud)


class TelemetryAuto:
    """The automatic telemetry rate of one session's devices (P7-T23)."""

    def __init__(self, hw: SessionHardware) -> None:
        self.hw = hw
        self.auto: set[str] = set()
        self._count: dict[str, tuple[float, int]] = {}
        """Per automatic device: the device time the count started, frames since."""

    def _budget(
        self,
        device: str,
        *,
        auto: bool,
        re: str | None = None,
        dropped: int = 0,
        message: str | None = None,
    ) -> s.HwTelemetryBudget:
        dev = self.hw.manager.device(device)
        encoding = "bin1" if dev.client.encoding == "bin1" else "v0"
        channels = dev.info.hello.channels if dev.info is not None else 1
        load = dev.telemetry_hz * per_frame_load(
            encoding, dev.spec.transport, dev.spec.baud, channels, len(dev.telemetry)
        )
        return s.HwTelemetryBudget(
            re=re,
            device=device,
            auto=auto,
            hz=dev.telemetry_hz,
            load=round(load, 4),
            encoding=encoding,
            dropped=dropped,
            message=message,
        )

    async def handle(self, msg: BaseModel, re: str | None) -> list[BaseModel]:
        """One ``hw.telemetry_auto`` request; the replies to send."""
        assert isinstance(msg, s.HwTelemetryAuto)
        dev = self.hw.manager.device(msg.device)  # HW_NOT_CONNECTED
        if not msg.on:
            self.auto.discard(msg.device)
            self._count.pop(msg.device, None)
            return [self._budget(msg.device, auto=False, re=re)]
        if not dev.telemetry or dev.info is None:
            raise SessionError(
                "NOT_SUPPORTED",
                f"'{msg.device}' sends no telemetry the app can use",
                hint="Every channel must list the same telemetry fields (see hw.device)",
            )
        encoding = "bin1" if dev.client.encoding == "bin1" else "v0"
        hz, _ = best_rate(
            encoding,
            dev.spec.transport,
            dev.spec.baud,
            dev.info.hello.channels,
            len(dev.telemetry),
            dev.info.capabilities.max_telemetry_hz,
        )
        replies: list[BaseModel] = []
        if hz != dev.telemetry_hz:
            replies = await self.hw.handle(s.HwTelemetryRate(device=msg.device, hz=hz))
            if any(isinstance(r, s.ErrorMessage) for r in replies):
                return [r.model_copy(update={"re": re}) for r in replies]
        self.auto.add(msg.device)
        self._count.pop(msg.device, None)
        return [self._budget(msg.device, auto=True, re=re), *replies]

    def on_event(self, event: HwEvent) -> None:
        """Every hardware event this session sees (frames, to notice drops)."""
        if isinstance(event, DeviceChanged) and event.status == "disconnected":
            self.auto.discard(event.device)
            self._count.pop(event.device, None)
            return
        if not isinstance(event, TelemetryFrame) or event.device not in self.auto:
            return
        start, n = self._count.get(event.device, (event.t, 0))
        n += 1
        if event.t - start < CHECK_S:
            self._count[event.device] = (start, n)
            return
        self._count[event.device] = (event.t, 0)
        dev = self.hw.manager.devices.get(event.device)
        if dev is None or dev.telemetry_hz <= 0:
            return
        expected = round((event.t - start) * dev.telemetry_hz)
        if n < DROP_SHARE * expected:
            lost = expected - n
            self.hw.push(
                self._budget(
                    event.device,
                    auto=True,
                    dropped=lost,
                    message=f"{lost} frames were dropped: the link is too busy at "
                    f"{dev.telemetry_hz} Hz",
                )
            )

    def on_robot_loaded(self) -> None:
        """A new robot was loaded."""

    async def close(self) -> None:
        """The socket closed."""
        self.auto.clear()
        self._count.clear()
