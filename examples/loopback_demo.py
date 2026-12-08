"""Self-contained runnable demo using local UDP loopback sockets (no hardware required).

Run directly from the repository root:
    python3 examples/loopback_demo.py

Demonstrates:
- Context manager + background routing thread
- forward_to(), broadcast(), @device.on_message, @device.on_message("HEARTBEAT"),
  and set_callback([cb1, cb2])
- Thread-safe message injection via master.mav.*_send()
- Live per-device metrics via router.get_stats()
"""

from pathlib import Path
import socket
import sys
import time

# Allow running directly from the repository without installing the package first
sys.path.append(str(Path(__file__).resolve().parent.parent))

from pymavrouter import MavDevice, MavRouter, mavutil


def _free_udp_port() -> int:
    """Pick an unused local UDP port so the demo never conflicts with running apps."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def main():
    drone_port = _free_udp_port()
    gcs_port = _free_udp_port()
    monitor_port = _free_udp_port()

    # ---------------------------------------------------------
    # Step 1: Create local loopback UDP endpoints
    # ---------------------------------------------------------

    # Simulated drone -> router link
    sim_drone_tx = MavDevice(f"udpout:127.0.0.1:{drone_port}", listen_to=False)
    drone_link = MavDevice(f"udpin:127.0.0.1:{drone_port}", listen_to=True)

    # Router -> simulated GCS link
    gcs_tx = MavDevice(f"udpout:127.0.0.1:{gcs_port}", listen_to=False)
    sim_gcs_rx = MavDevice(f"udpin:127.0.0.1:{gcs_port}", listen_to=True)

    # Router -> simulated monitor link
    monitor_tx = MavDevice(f"udpout:127.0.0.1:{monitor_port}", listen_to=False)
    sim_monitor_rx = MavDevice(f"udpin:127.0.0.1:{monitor_port}", listen_to=True)

    # ---------------------------------------------------------
    # Step 2: Wire up routing rules using decorators and helpers
    # ---------------------------------------------------------

    # Forward all drone messages to the GCS
    drone_link.forward_to(gcs_tx)

    # Inspect ONLY HEARTBEAT messages from the drone with a filtered decorator
    @drone_link.on_message("HEARTBEAT")
    def on_drone_heartbeat(msg):
        print(f"[Router] Drone heartbeat received (sysid={msg.get_srcSystem()}, mode={msg.custom_mode})")

    # Register a list of callbacks on the simulated GCS using set_callback([...])
    gcs_received = []

    def record_gcs_msg(msg):
        gcs_received.append(msg.get_type())

    def print_gcs_msg(msg):
        print(f"[Sim GCS] Received {msg.get_type()}")

    sim_gcs_rx.set_callback([record_gcs_msg, print_gcs_msg])

    # Inspect all messages arriving on the monitor endpoint using @on_message
    @sim_monitor_rx.on_message
    def on_monitor_msg(msg):
        if msg.get_type() == "STATUSTEXT":
            print(f"[Sim Monitor] Broadcast alert: {msg.text}")

    # ---------------------------------------------------------
    # Step 3: Run the router, inject traffic, and inspect stats
    # ---------------------------------------------------------

    with MavRouter(dialect="ardupilotmega", mavlink_version=2.0) as router:
        for dev in [sim_drone_tx, drone_link, gcs_tx, sim_gcs_rx, monitor_tx, sim_monitor_rx]:
            router.add_device(dev)

        router.start_routing_in_thread()

        # 1. Simulated drone sends 3 heartbeats
        for mode in range(3):
            sim_drone_tx.master.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_QUADROTOR,
                mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
                0,
                mode,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            )
            time.sleep(0.05)

        # 2. Broadcast a STATUSTEXT message to both gcs_tx and monitor_tx
        alert = sim_drone_tx.master.mav.statustext_encode(
            mavutil.mavlink.MAV_SEVERITY_INFO,
            b"Mission ready!",
        )
        alert.pack(sim_drone_tx.master.mav)
        router.broadcast(alert, exclude={sim_drone_tx, drone_link, sim_gcs_rx, sim_monitor_rx})

        time.sleep(0.1)

        # 3. Print traffic statistics for every device
        print("\n--- Final Device Statistics ---")
        for dev, stats in router.get_stats().items():
            print(f"  {dev.address:<24} -> {stats}")

        print(f"\nGCS received messages: {gcs_received}")


if __name__ == "__main__":
    main()
