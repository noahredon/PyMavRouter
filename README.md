# PyMavRouter

[![PyPI](https://img.shields.io/pypi/v/PyMavRouter.svg)](https://pypi.org/project/PyMavRouter/)
[![CI](https://github.com/noahredon/PyMavRouter/actions/workflows/ci.yml/badge.svg)](https://github.com/noahredon/PyMavRouter/actions/workflows/ci.yml)
![Python](https://img.shields.io/badge/python-3.9%2B-blue)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

**PyMavRouter** is a lightweight, thread-safe, callback-driven MAVLink router built on top of `pymavlink`. Instead of locking you into predefined routing topologies, it gives you a clean Python canvas to inspect, filter, transform, and route MAVLink traffic however you want.

Whether you are connecting a swarm of vehicles to multiple ground control stations (GCS), building a custom logging pipeline, or intercepting telemetry in real time, PyMavRouter lets you write the rules in plain Python.

## Key Capabilities

- **Endpoint Agnostic:** Connect serial ports (USB / telemetry radios), UDP, and TCP endpoints interchangeably using `pymavlink` connection strings.
- **Flexible Callback Routing:** Attach one or many callbacks per device, use `@device.on_message` decorators (with optional message-type filtering), `forward_to()`, or `router.broadcast()`.
- **Fault-Tolerant & Self-Healing:** Exceptions in one callback never crash the router or block sibling callbacks; dropped serial/TCP links are detected and reconnected automatically.
- **Thread-Safe & Dynamic:** Run the router in a background thread, inject messages via `send_msg()` or `master.mav.*_send()`, and add or remove devices live.
- **Built-in Lightweight Metrics:** Track `rx_msgs`, `tx_msgs`, `bad_data`, `errors`, and `last_rx_time` per device with zero external dependencies.

## Installation

Requires **Python 3.9+**.

Install from PyPI:

```bash
pip install pymavrouter
```

Or clone and install locally for development (with `pytest`):

```bash
git clone https://github.com/noahredon/PyMavRouter.git
cd PyMavRouter
pip install -e ".[dev]"
```

## Quick Start

```python
from pymavrouter import MavDevice, MavRouter

# 1. Define your endpoints
drone = MavDevice(address="/dev/ttyUSB0", listen_to=True, baud=57600)
gcs = MavDevice(address="udpout:127.0.0.1:14550", listen_to=True)

# 2. Define your routing logic
drone.forward_to(gcs)
gcs.forward_to(drone)

@drone.on_message("HEARTBEAT")
def log_heartbeat(msg):
    print(f"Heartbeat from system {msg.get_srcSystem()} (mode={msg.custom_mode})")

# 3. Run the router (Ctrl+C to stop; devices disconnect automatically)
with MavRouter(dialect="ardupilotmega", mavlink_version=2.0) as router:
    router.add_device(drone)
    router.add_device(gcs)
    router.route_loop()
```

> Want to try it immediately without any drone hardware? Run the included UDP loopback demo:
> ```bash
> python3 examples/loopback_demo.py
> ```

## Connection Strings Guide

You do not need deep networking knowledge to configure endpoints — pick the pattern that matches your setup:

| Use case | Example `address` | Notes |
|---|---|---|
| Serial / USB telemetry radio | `"/dev/ttyUSB0"`, `"/dev/ttyACM0"`, `"COM3"` | Pass `baud=57600` (radios) or `baud=115200` / `921600` (USB). |
| Wait for incoming UDP packets (e.g. drone or sim sending to your PC) | `"udpin:0.0.0.0:14550"` | Use `127.0.0.1` instead of `0.0.0.0` for local-only apps. |
| Send UDP packets to another app (e.g. QGroundControl / Mission Planner) | `"udpout:127.0.0.1:14550"` | Replace `127.0.0.1` with the target machine's IP if remote. |
| Broadcast UDP on the local network | `"udpbcast:192.168.1.255:14550"` | Sends to all hosts on the subnet. |
| Connect to a TCP server (e.g. ArduPilot SITL) | `"tcp:127.0.0.1:5760"` | Auto-reconnects if the server restarts. |
| Wait for a TCP client to connect to your router | `"tcpin:0.0.0.0:5760"` | Accepts an incoming TCP connection. |

**`listen_to` vs `is_input`:**
- `listen_to=True` means the router reads incoming MAVLink messages from this device and runs its callbacks. Set `listen_to=False` for send-only endpoints (such as a log server).
- `is_input` is **only** used when you write a bare `<ip>:<port>` without a prefix (e.g. `"127.0.0.1:14580"`): `is_input=True` behaves like `udpin:` and `is_input=False` behaves like `udpout:`. Prefer explicit prefixes (`udpin:`, `udpout:`, `tcp:`, `tcpin:`) so connection direction is always clear.

## Routing Patterns

### Forwarding & Filtering

```python
# Forward everything from drone to GCS and log server
drone.forward_to(gcs, log_server)

# Forward only specific messages
telemetry = {"HEARTBEAT", "SYS_STATUS", "GLOBAL_POSITION_INT"}
fwd_cb = drone.forward_to(gcs, filter_fn=lambda msg: msg.get_type() in telemetry)

# Remove a forwarding rule later if needed
drone.remove_callback(fwd_cb)
```

### Decorators & Multiple Callbacks

```python
# Receive all messages from admin
@admin.on_message
def handle_admin(msg):
    router.broadcast(msg, exclude={admin, log_server})

# Receive only HEARTBEAT and STATUSTEXT messages from drone
@drone.on_message("HEARTBEAT", "STATUSTEXT")
def inspect_status(msg):
    print(msg.get_type(), msg)

# Or register multiple callbacks at once
gcs.set_callback([forward_to_drone, log_message])
gcs.add_callback(extra_observer)
gcs.remove_callback(extra_observer)
```

### Background Thread & Dynamic Topology

```python
import time
from pymavrouter import MavDevice, MavRouter, mavutil

drone = MavDevice("/dev/ttyUSB0", listen_to=True, baud=57600)
gcs = MavDevice("udpout:127.0.0.1:14550", listen_to=True)

drone.forward_to(gcs)
gcs.forward_to(drone)

with MavRouter() as router:
    router.add_device(drone)
    router.add_device(gcs)
    router.start_routing_in_thread()

    time.sleep(10)

    # Thread-safe manual message injection
    gcs.master.mav.statustext_send(
        mavutil.mavlink.MAV_SEVERITY_INFO,
        b"Router running smoothly!",
    )

    # Remove an endpoint dynamically while routing continues
    router.remove_device(gcs)
    time.sleep(5)
# Automatically stops the background thread and disconnects all devices
```

## Reconnection, Metrics & Logging

- **Automatic Reconnection:** Enabled by default (`auto_reconnect=True`, `reconnect_interval=2.0`). Disconnected or dropped TCP/serial endpoints are retried periodically without blocking active links.
- **Per-Device Metrics (`DeviceStats`):** Enabled by default (`enable_stats=True`; pass `enable_stats=False` to disable on a device).
  ```python
  for device, stats in router.get_stats().items():
      print(device.address, stats)
      # DeviceStats(rx_msgs=120, tx_msgs=45, bad_data=0, errors=0, last_rx_time=...)

  drone.reset_stats()
  ```
- **Logging:** PyMavRouter uses Python's standard `logging` module (`pymavrouter` logger) and configures `logging.INFO` by default if no root handler is set yet. Override it anytime:
  ```python
  import logging
  logging.getLogger("pymavrouter").setLevel(logging.WARNING)
  ```

## API Quick Reference

### `MavDevice`

```python
MavDevice(
    address: str,
    listen_to: bool,
    is_input: bool = True,
    baud: int = 115200,
    auto_reconnect: bool = True,
    reconnect_interval: float = 2.0,
    enable_stats: bool = True,
    **connection_kwargs,  # e.g. source_system, source_component, udp_timeout
)
```

| Method | Description |
|---|---|
| `connect() -> bool` | Open the underlying `pymavlink` connection. Returns `True` on success. |
| `disconnect()` | Close the connection and reset `master` to `None`. |
| `is_connected() -> bool` | Return whether the connection is currently active. |
| `send_msg(msg)` | Thread-safe send of a MAVLink message object. |
| `set_callback(cb)` | Replace all callbacks with a callable, an iterable of callables, or `None`. |
| `add_callback(cb)` / `remove_callback(cb)` | Dynamically add or remove a callback. |
| `on_message(*msg_types)` | Decorator registering a callback for all messages or specific message types. |
| `forward_to(*targets, filter_fn=None)` | Register a forwarding callback to one or more target devices. |
| `get_stats() -> DeviceStats` / `reset_stats()` | Read a thread-safe snapshot of or reset traffic/error counters. |

### `MavRouter`

```python
MavRouter(
    dialect: str = "ardupilotmega",
    mavlink_version: float = 2.0,
    forward_bad_data: bool = False,
)
```

> **Note:** `dialect` and `mavlink_version` (`1.0` or `2.0`) configure `pymavlink` globally for the Python process. Devices connected before `MavRouter` is instantiated are automatically synchronized when passed to `add_device()`.

| Method | Description |
|---|---|
| `add_device(device)` | Connect (if needed), sync dialect, and register a `MavDevice`. |
| `remove_device(device)` | Unregister and disconnect a `MavDevice`. |
| `broadcast(msg, exclude=None)` | Send a message to all registered devices except `exclude` (single device or iterable). |
| `route_loop()` | Run the routing loop in the current thread until `stop()` or `KeyboardInterrupt`. |
| `start_routing_in_thread()` | Run the routing loop in a background daemon thread. |
| `stop(timeout=1.0)` | Stop the router (works for both blocking and threaded modes). `stop_routing_in_thread()` is kept as an alias. |
| `get_stats() -> dict[MavDevice, DeviceStats]` | Return traffic and error snapshots for all registered devices. |

## Examples

- [examples/loopback_demo.py](examples/loopback_demo.py) — Self-contained UDP loopback demo (runnable right away with no hardware).
- [examples/basic_routing.py](examples/basic_routing.py) — Blocking multi-drone, multi-GCS, admin, and log server routing.
- [examples/threaded_routing.py](examples/threaded_routing.py) — Background thread, dynamic `remove_device()` / `add_device()`, and thread-safe `statustext_send()`.
- [examples/decorators_and_helpers.py](examples/decorators_and_helpers.py) — `@on_message`, `forward_to()`, `set_callback([...])`, and `broadcast()`.
- [examples/stats_and_monitoring.py](examples/stats_and_monitoring.py) — `DeviceStats` health reporting, auto-reconnection, and logging configuration.

## Running Tests

```bash
pytest -v
```

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.
