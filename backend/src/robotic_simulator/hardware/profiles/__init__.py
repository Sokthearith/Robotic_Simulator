"""Hardware profiles, ``hardware-profile/0.1`` (docs/HARDWARE_ABSTRACTION.md §5).

A profile says which boards a robot runs on (transport, channels, motor and
encoder settings) and which joint drives which channel. It lives in its own
file, so the same robot can run on different hardware. Examples: ``profiles/``.
"""

from robotic_simulator.hardware.profiles.loader import (
    HardwareProfileError,
    check_against_model,
    load_profile,
    load_profile_text,
    merge_mapping,
)
from robotic_simulator.hardware.profiles.profile import (
    ChannelConfig,
    DeviceConfig,
    HardwareProfile,
    PidConfig,
    TransportConfig,
)

__all__ = [
    "ChannelConfig",
    "DeviceConfig",
    "HardwareProfile",
    "HardwareProfileError",
    "PidConfig",
    "TransportConfig",
    "check_against_model",
    "load_profile",
    "load_profile_text",
    "merge_mapping",
]
