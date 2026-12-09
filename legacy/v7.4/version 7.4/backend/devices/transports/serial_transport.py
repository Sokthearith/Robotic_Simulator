"""
USB Serial / COM transport (pyserial).

A background reader thread hands received bytes to the device manager. The
transport treats every board the same; opening the port with pyserial's
defaults (8N1, DTR/RTS asserted) is what most USB-serial controllers expect.
"""

import threading
from typing import Any, Dict, Optional

from .base import CloseCallback, DataCallback, Transport

try:
    import serial  # pyserial
except ImportError:  # the studio still runs (simulation only) without pyserial
    serial = None

SERIAL_AVAILABLE = serial is not None


class SerialTransport(Transport):
    kind = "serial"

    def __init__(self, port: str, baud: int, on_data: DataCallback, on_close: CloseCallback):
        super().__init__(on_data, on_close)
        self.port = port
        self.baud = int(baud)
        self._serial = None
        self._reader: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._closed_reported = False
        self.bytes_rx = 0
        self.bytes_tx = 0

    def open(self) -> None:
        if serial is None:
            raise RuntimeError("Serial driver missing. Install it with: pip install pyserial")
        try:
            # serial_for_url accepts COM ports, /dev/tty* and test URLs such as loop://
            self._serial = serial.serial_for_url(self.port, baudrate=self.baud, timeout=0.05, write_timeout=1.0)
        except serial.SerialException as exc:
            raise RuntimeError(self._friendly_error(exc)) from exc
        self._stop.clear()
        self._reader = threading.Thread(target=self._read_loop, name=f"serial-{self.port}", daemon=True)
        self._reader.start()

    def _read_loop(self) -> None:
        error: Optional[str] = None
        try:
            while not self._stop.is_set():
                chunk = self._serial.read(self._serial.in_waiting or 1)
                if chunk:
                    self.bytes_rx += len(chunk)
                    self._on_data(chunk)
        except Exception as exc:  # unplugged cable, driver error, ...
            if not self._stop.is_set():
                error = f"Link lost: {exc}"
        finally:
            self._shutdown_port()
            self._report_close(error)

    def _shutdown_port(self) -> None:
        port = self._serial
        if port is not None:
            try:
                port.close()
            except Exception:
                pass

    def _report_close(self, error: Optional[str]) -> None:
        if not self._closed_reported:
            self._closed_reported = True
            self._on_close(error)

    def close(self) -> None:
        self._stop.set()
        reader = self._reader
        if reader is not None and reader.is_alive() and reader is not threading.current_thread():
            reader.join(timeout=1.0)
        self._shutdown_port()
        self._report_close(None)

    def write(self, data: bytes) -> None:
        if self._serial is None:
            raise RuntimeError("Port is not open")
        self._serial.write(data)
        self.bytes_tx += len(data)

    def describe(self) -> Dict[str, Any]:
        return {
            "transport": self.kind,
            "port": self.port,
            "baud": self.baud,
            "bytes_rx": self.bytes_rx,
            "bytes_tx": self.bytes_tx,
        }

    def _friendly_error(self, exc: Exception) -> str:
        text = str(exc)
        lowered = text.lower()
        if "access is denied" in lowered or "permissionerror" in lowered or "errno 13" in lowered:
            return f"{self.port} is busy - close other programs using it (Arduino IDE, serial monitors, other studio tabs)."
        if "filenotfounderror" in lowered or "cannot find" in lowered or "could not open port" in lowered:
            return f"{self.port} was not found - check the cable and refresh the port list."
        return f"Could not open {self.port}: {text}"
