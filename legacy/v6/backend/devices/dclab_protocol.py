"""
Line protocol spoken by the DCLabRobot Arduino library (firmware/DCLabRobot).

Each frame is one line:   {compact json}*CRC\n
CRC is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over the JSON bytes, written
as 4 uppercase hex digits. Lines starting with '#' are human-readable logs, and any
other text is passed through to the studio log unchanged, so boards that do not use
the library keep working exactly as before.

Device -> studio: HELLO, CONFIG, STATUS, TEL (telemetry), ACK, NACK, FAULT, SCAN
Studio -> device: HELLO, HB, GET_CONFIG, SET_CONFIG, CLEAR_CONFIG, ENABLE, DISABLE,
                  STOP, CLEAR_FAULT, ZERO, POS, VEL, TEL_RATE, SCAN
Units on the wire are radians and rad/s at the joint.
"""

import json
import re
from typing import Any, Dict, Optional, Tuple

FRAME_RE = re.compile(r"^(\{.*\})\*([0-9A-Fa-f]{4})$")


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def encode(message: Dict[str, Any]) -> bytes:
    payload = json.dumps(message, separators=(",", ":"), allow_nan=False)
    return f"{payload}*{crc16(payload.encode('utf-8')):04X}\n".encode("utf-8")


def decode(line: str) -> Tuple[str, Optional[Dict[str, Any]]]:
    """Classify one received line.

    Returns ("frame", message) for a valid frame, ("bad", None) for a frame whose
    CRC or JSON is broken, and ("text", None) for anything else (logs, other firmware).
    """
    match = FRAME_RE.match(line.strip())
    if not match:
        return "text", None
    payload, crc_text = match.group(1), match.group(2)
    if crc16(payload.encode("utf-8")) != int(crc_text, 16):
        return "bad", None
    try:
        message = json.loads(payload)
    except ValueError:
        return "bad", None
    if not isinstance(message, dict) or not isinstance(message.get("t"), str):
        return "bad", None
    return "frame", message
