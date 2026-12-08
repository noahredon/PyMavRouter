"""Self-contained runnable demo using local UDP loopback sockets (no hardware required).

Run directly with:
    python3 example_loopback_demo.py

Demonstrates:
- Context manager + background routing thread
- forward_to(), broadcast(), @device.on_message, @device.on_message("HEARTBEAT"),
  and set_callback([cb1, cb2])
- Thread-safe message injection via master.mav.*_send()
- Live per-device metrics via router.get_stats()
"""

import time

from mavrouter import MavDevice, MavRouter, mavutil

# ---------------------------------------------------------
# Step 1: Create local loopback UDP endpoints
# ---------------------------------------------------------

# Simulated drone -> router link (router listens on 19100)
sim_drone_tx = MavDevice("udpout:127.0.0.1:19100", listen_to=False)
drone_link = MavDevice("udpin:127.0.0.1:19100", listen_to=True)

# Router -> GCS link (router sends to 19101, simulated GCS listens on 19101)
gcs_tx = MavDevice("udpout:127.0.0.1:19101", listen_to=False)
sim_gcs_rx = MavDevice("udpin:127.0.0.1:19101", listen_to=True)

# Router -> Monitor link (router sends to 19102, simulated monitor listens on 19102)
monitor_tx = MavDevice("udpout:127.0.0.1:19102", listen_to=False)
sim_monitor_rx = MavDevice("udpin:127.0.0.1:19102", listen_to=True)

# ---------------------------------------------------------
# Step 2: Wire up routing rules using decorators and helpers
# ---------------------------------------------------------

# Forward all messages from the drone to the GCS
drone_link.forward_to(gcs_tx)

# Also inspect ONLY HEARTBEAT messages from the drone using a filtered decorator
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

# Inspect messages arriving on the monitor endpoint using @on_message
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
    for i in range(3):
        sim_drone_tx.master.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_QUADROTOR,
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            0,
            i,
            mavutil.mavlink.MAV_STATE_ACTIVE,
        )
        time.sleep(0.05)

    # 2. Router broadcasts a STATUSTEXT message to monitor_tx (and gcs_tx)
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
