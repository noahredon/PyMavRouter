"""Per-device metrics, automatic reconnection, and logging configuration example.

Demonstrates:
- Customizing PyMavRouter's log level
- Automatic TCP/serial reconnection (auto_reconnect, reconnect_interval)
- Reading per-device and router-wide DeviceStats snapshots
- Disabling stats on a specific endpoint (enable_stats=False)
- Resetting stats counters at runtime
"""

import logging
from pathlib import Path
import sys
import time

# Allow running directly from the repository without installing the package first
sys.path.append(str(Path(__file__).resolve().parent.parent))

from pymavrouter import MavDevice, MavRouter


def main():
    # Customize PyMavRouter logging level (defaults to logging.INFO)
    logging.getLogger("pymavrouter").setLevel(logging.INFO)

    # ---------------------------------------------------------
    # Step 1: Define devices with reconnection and stats options
    # ---------------------------------------------------------

    # TCP client (e.g. ArduPilot SITL) that retries every 3 seconds if offline or dropped
    drone = MavDevice(
        address="tcp:127.0.0.1:5760",
        listen_to=True,
        auto_reconnect=True,
        reconnect_interval=3.0,
    )

    # UDP endpoint forwarding telemetry to a GCS
    gcs = MavDevice(address="udpout:127.0.0.1:14550", listen_to=True)

    # Send-only log sink with stats disabled
    log_sink = MavDevice(
        address="udpout:127.0.0.1:14560",
        listen_to=False,
        enable_stats=False,
    )

    drone.forward_to(gcs, log_sink)
    gcs.forward_to(drone, log_sink)

    # ---------------------------------------------------------
    # Step 2: Run router in a background thread and print reports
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

                if cycle == 3:
                    drone.reset_stats()
                    print("  (Reset drone stats)")

        except KeyboardInterrupt:
            print("\nStopping monitor...")


if __name__ == "__main__":
    main()
