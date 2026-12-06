"""CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR.

The check value (CRC of the ASCII bytes ``123456789``) is ``0x29B1``.

``crc16_ccitt_false`` uses ``binascii.crc_hqx`` (the same polynomial, in C).
``crc16_reference`` is the plain bitwise loop that firmware ports use; the
tests check that both agree.
"""

from __future__ import annotations

import binascii

POLY = 0x1021
INIT = 0xFFFF


def crc16_ccitt_false(data: bytes, crc: int = INIT) -> int:
    """CRC-16/CCITT-FALSE of ``data`` (pass ``crc`` to continue a running CRC)."""
    return binascii.crc_hqx(data, crc)


def crc16_reference(data: bytes, crc: int = INIT) -> int:
    """The same CRC, bit by bit, as written in C on the microcontroller."""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ POLY) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc
