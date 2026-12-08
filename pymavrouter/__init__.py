"""PyMavRouter: lightweight, thread-safe, callback-driven MAVLink router."""

import logging

from pymavlink import mavutil

from .device import DeviceStats, MavDevice
from .router import MavRouter

__version__ = "0.2.0"
__all__ = ["DeviceStats", "MavDevice", "MavRouter", "mavutil", "__version__"]

if not logging.getLogger().handlers:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )
