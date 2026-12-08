"""COBS: Consistent Overhead Byte Stuffing (Cheshire and Baker, 1999), for protocol v1.

COBS rewrites a block of bytes so it contains no ``0x00``; a ``0x00`` then
marks the end of each frame on the wire (ADR-0020). The overhead is one byte,
plus one more for every 254 bytes of data, so a ``bin1`` frame of at most 512
bytes grows by at most 3.

    encode(b"\\x11\\x00\\x22")  == b"\\x02\\x11\\x02\\x22"
    decode(b"\\x02\\x11\\x02\\x22") == b"\\x11\\x00\\x22"

How it works: the data is cut at each ``0x00`` (and after 254 non-zero bytes).
Each piece is written as one *code* byte, ``len(piece) + 1``, then the piece.
A code below ``0xFF`` stands for its piece followed by a ``0x00``, except at
the very end; ``0xFF`` stands for 254 bytes and no ``0x00``.

``decode`` raises ``CobsError`` for a block that no ``encode`` could have
written: a ``0x00`` inside it, or a code that runs past its end.
"""

from __future__ import annotations

MAX_RUN = 254
"""Non-zero bytes a code byte can cover."""


class CobsError(ValueError):
    """The bytes aren't a valid COBS block."""


def max_encoded_size(n: int) -> int:
    """The longest ``encode`` output for ``n`` bytes of data (no delimiter)."""
    return n + n // MAX_RUN + 1


def encode(data: bytes) -> bytes:
    """``data`` with every ``0x00`` stuffed away. The result never contains ``0x00``.

    Data that ends with a full run of 254 non-zero bytes ends with that run: no
    code byte follows it (as in the paper and the usual C implementations).
    """
    out = bytearray(b"\x00")
    code_at = 0  # where the code byte of the current piece goes
    run = 0
    full = False  # a full run of 254 just ended, and nothing came after it
    for byte in data:
        full = False
        if byte == 0:
            out[code_at] = run + 1
            code_at, run = len(out), 0
            out.append(0)
            continue
        out.append(byte)
        run += 1
        if run == MAX_RUN:
            out[code_at] = 0xFF
            code_at, run, full = len(out), 0, True
            out.append(0)
    if full:
        del out[code_at]  # the data ended with a full run: no empty piece after it
    else:
        out[code_at] = run + 1
    return bytes(out)


def decode(block: bytes) -> bytes:
    """The data ``encode`` turned into ``block`` (without the ``0x00`` delimiter)."""
    if not block:
        raise CobsError("an empty block (a COBS block has at least its first code byte)")
    out = bytearray()
    i = 0
    n = len(block)
    while i < n:
        code = block[i]
        if code == 0:
            raise CobsError(f"a 0x00 inside the block, at byte {i}")
        end = i + code
        if end > n:
            raise CobsError(f"the code {code} at byte {i} runs past the end ({n} bytes)")
        run = block[i + 1 : end]
        if 0 in run:
            raise CobsError(f"a 0x00 inside the block, at byte {i + 1 + run.index(0)}")
        out += run
        i = end
        if code != 0xFF and i < n:
            out.append(0)
    return bytes(out)
