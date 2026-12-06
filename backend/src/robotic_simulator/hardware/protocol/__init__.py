"""Device protocol v0 (docs/DEVICE_PROTOCOL.md): messages, CRC and line framing."""

from robotic_simulator.hardware.protocol.capabilities import (
    CapabilitiesCollector,
    split_capabilities,
)
from robotic_simulator.hardware.protocol.crc import crc16_ccitt_false
from robotic_simulator.hardware.protocol.json0 import (
    MAX_PAYLOAD,
    DebugLine,
    Dropped,
    Event,
    FrameTooLong,
    Json0Decoder,
    Received,
    encode,
)
from robotic_simulator.hardware.protocol.messages import (
    DEVICE_TYPES,
    FAULT_CODES,
    HOST_TYPES,
    IDEMPOTENT_TYPES,
    PROTOCOL_VERSION,
    Message,
    SequenceCounter,
)

__all__ = [
    "DEVICE_TYPES",
    "FAULT_CODES",
    "HOST_TYPES",
    "IDEMPOTENT_TYPES",
    "MAX_PAYLOAD",
    "PROTOCOL_VERSION",
    "CapabilitiesCollector",
    "DebugLine",
    "Dropped",
    "Event",
    "FrameTooLong",
    "Json0Decoder",
    "Message",
    "Received",
    "SequenceCounter",
    "crc16_ccitt_false",
    "encode",
    "split_capabilities",
]
