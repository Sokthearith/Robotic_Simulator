"""Hardware communication (Phase 2): device protocol, transports, devices.

Layers, kept separate (CLAUDE.md, docs/DEVICE_PROTOCOL.md §1):

- ``protocol``: messages ⇄ bytes (v0: JSON lines + CRC-16, ADR-0007);
- ``transports``: bytes ⇄ a port (serial, loopback; TCP later);
- ``devices``: behaviour on each side (``DeviceClient``, ``FakeDevice``).
"""
