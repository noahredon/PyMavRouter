"""Shared pytest helpers and fixtures for PyMavRouter tests."""

import socket
import time

import pytest
from pymavlink import mavutil

from mavrouter import MavRouter


def get_free_udp_port() -> int:
    """Return an unused local UDP port on 127.0.0.1."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def get_free_tcp_port() -> int:
    """Return an unused local TCP port on 127.0.0.1."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def wait_until(predicate, timeout: float = 2.0, interval: float = 0.01) -> bool:
    """Poll predicate() until it returns True or timeout expires."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(interval)
    return bool(predicate())


@pytest.fixture(autouse=True)
def reset_global_mavlink_dialect():
    """Ensure every test starts and finishes on the default MAVLink 2.0 ardupilotmega dialect."""
    MavRouter(dialect="ardupilotmega", mavlink_version=2.0)
    yield
    MavRouter(dialect="ardupilotmega", mavlink_version=2.0)
