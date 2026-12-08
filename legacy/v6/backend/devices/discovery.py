"""
Serial port discovery and plug/unplug watching.
"""

import asyncio
from typing import Any, Awaitable, Callable, Dict, List

from .board_hints import board_hint
from .transports.serial_transport import SERIAL_AVAILABLE

if SERIAL_AVAILABLE:
    from serial.tools import list_ports
else:
    list_ports = None


def _fmt_id(value) -> str:
    return f"{value:04X}" if value is not None else None


def list_serial_ports() -> List[Dict[str, Any]]:
    if list_ports is None:
        return []
    ports = []
    for info in list_ports.comports():
        hint = board_hint(info.vid, info.pid)
        ports.append({
            "port": info.device,
            "description": info.description if info.description and info.description != "n/a" else info.device,
            "manufacturer": info.manufacturer,
            "product": info.product,
            "serial_number": info.serial_number,
            "vid": _fmt_id(info.vid),
            "pid": _fmt_id(info.pid),
            "usb": info.vid is not None,
            "vendor": hint["vendor"],
            "kind": hint["kind"],
            "hint": hint["hint"],
        })

    def sort_key(p):
        name = p["port"]
        digits = "".join(ch for ch in name if ch.isdigit())
        return (not p["usb"], name.rstrip("0123456789"), int(digits) if digits else 0)

    ports.sort(key=sort_key)
    return ports


class PortWatcher:
    """Polls the OS port list and reports additions/removals."""

    def __init__(self, on_change: Callable[[Dict[str, Any]], Awaitable[None]], interval: float = 1.5):
        self._on_change = on_change
        self._interval = interval
        self._task = None
        self.ports: List[Dict[str, Any]] = []

    async def refresh(self) -> List[Dict[str, Any]]:
        self.ports = await asyncio.to_thread(list_serial_ports)
        return self.ports

    def start(self) -> None:
        if SERIAL_AVAILABLE and self._task is None:
            self._task = asyncio.create_task(self._run())

    async def stop(self) -> None:
        if self._task is not None:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
            self._task = None

    async def _run(self) -> None:
        await self.refresh()
        while True:
            await asyncio.sleep(self._interval)
            before = {p["port"] for p in self.ports}
            try:
                current = await asyncio.to_thread(list_serial_ports)
            except Exception:
                continue
            after = {p["port"] for p in current}
            self.ports = current
            if before != after:
                await self._on_change({
                    "added": sorted(after - before),
                    "removed": sorted(before - after),
                    "ports": current,
                })
