"""
Transport interface: the only thing the device layer needs from a link.

A transport moves bytes. It knows nothing about the controller on the other
end (ESP32, STM32, Arduino, RP2040, custom). Future transports - TCP/UDP,
WebSerial bridge, CAN adapters - implement the same interface.
"""

from abc import ABC, abstractmethod
from typing import Any, Callable, Dict, Optional

DataCallback = Callable[[bytes], None]
CloseCallback = Callable[[Optional[str]], None]  # error text, or None for a normal close


class Transport(ABC):
    kind: str = "abstract"

    def __init__(self, on_data: DataCallback, on_close: CloseCallback):
        self._on_data = on_data
        self._on_close = on_close

    @abstractmethod
    def open(self) -> None:
        """Open the link. Blocking; raise an exception with a readable message on failure."""

    @abstractmethod
    def close(self) -> None:
        """Close the link. Must be safe to call more than once."""

    @abstractmethod
    def write(self, data: bytes) -> None:
        """Send raw bytes."""

    @abstractmethod
    def describe(self) -> Dict[str, Any]:
        """JSON-safe description of the link (shown in the UI)."""
