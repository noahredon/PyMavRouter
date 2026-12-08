"""Demonstrates per-device metrics, reconnection settings, and logging configuration.

Covers:
- Configuring PyMavRouter's log level
- Automatic reconnection (auto_reconnect, reconnect_interval)
- Per-device and router-wide traffic/error statistics (DeviceStats)
- Disabling stats on a specific device (enable_stats=False)
- Context manager (with MavRouter() as router:) with background routing thread
"""

import logging
import time

from mavrouter import MavDevice, MavRouter

# Customize PyMavRouter logging level (defaults to logging.INFO)
logging.getLogger("mavrouter").setLevel(logging.INFO)

# ---------------------------------------------------------
# Step 1: Define devices with reconnection and stats options
# ---------------------------------------------------------

# TCP client that retries every 3 seconds if the remote server is offline or drops
drone = MavDevice(
    address="tcp:127.0.0.1:5760",
    listen_to=True,
    auto_reconnect=True,
    reconnect_interval=3.0,
)

# UDP endpoint forwarding telemetry to a GCS
gcs = MavDevice(
    address="udpout:127.0.0.1:14550",
    listen_to=True,
)

# Fire-and-forget log sink with metrics disabled for minimal overhead
log_sink = MavDevice(
    address="udpout:127.0.0.1:14560",
    listen_to=False,
    enable_stats=False,
)

# Bidirectional forwarding between drone and GCS, plus logging
drone.forward_to(gcs, log_sink)
gcs.forward_to(drone, log_sink)

# ---------------------------------------------------------
# Step 2: Run router in a background thread and monitor health
# ---------------------------------------------------------

with MavRouter(dialect="ardupilotmega", mavlink_version=2.0) as router:
    router.add_device(drone)
    router.add_device(gcs)
    router.add_device(log_sink)
    router.start_routing_in_thread()

    try:
        for cycle in range(1, 7):
            time.sleep(5)
            print(f"\n--- Link Health Report (cycle {cycle}) ---")

            for device, stats in router.get_stats().items():
                status = "UP" if device.is_connected() else "DOWN"
                age = (
                    f"{time.time() - stats.last_rx_time:.1f}s ago"
                    if stats.last_rx_time is not None
                    else "never"
                )
                print(
                    f"  {device.address:<24} [{status:4}] "
                    f"rx={stats.rx_msgs} tx={stats.tx_msgs} "
                    f"bad={stats.bad_data} err={stats.errors} last_rx={age}"
                )

            # Example: reset counters after cycle 3
            if cycle == 3:
                drone.reset_stats()
                print("  (Reset drone stats)")

    except KeyboardInterrupt:
        print("\nStopping monitor...")

# Exiting the 'with' block automatically stops the thread and disconnects all devices.
