"""Demonstrates routing helpers and decorators in PyMavRouter.

Covers:
- @device.on_message (all messages)
- @device.on_message("MSG_TYPE", ...) (filtered by MAVLink message type)
- device.forward_to(*targets, filter_fn=...)
- device.set_callback([cb1, cb2]) (registering a list of callbacks)
- device.add_callback() and device.remove_callback()
- router.broadcast(msg, exclude=...)
"""

from mavrouter import MavDevice, MavRouter

# ---------------------------------------------------------
# Step 1: Define devices (Serial with custom baud, UDP, TCP)
# ---------------------------------------------------------

drone_a = MavDevice(
    address="/dev/ttyUSB0",
    listen_to=True,
    baud=57600,
    source_system=255,
    source_component=0,
)
drone_b = MavDevice(address="/dev/ttyUSB1", listen_to=True, baud=921600)

gcs_a = MavDevice(address="udpout:192.168.1.10:14610", listen_to=True)
gcs_b = MavDevice(address="udpout:192.168.2.20:14620", listen_to=True)

admin = MavDevice(address="udpout:127.0.0.1:14550", listen_to=True)
log_server = MavDevice(address="udpout:127.0.0.1:14560", listen_to=False)

router = MavRouter(dialect="ardupilotmega", mavlink_version=2.0)

# ---------------------------------------------------------
# Step 2: Simple forwarding with forward_to()
# ---------------------------------------------------------

# Forward all messages from Drone A and GCS A to each other, Admin, and Log Server
drone_a.forward_to(gcs_a, admin, log_server)
gcs_a.forward_to(drone_a, admin, log_server)

# Forward only telemetry messages (skipping high-rate debug/raw data) from Drone B
telemetry_types = {"HEARTBEAT", "SYS_STATUS", "GLOBAL_POSITION_INT", "ATTITUDE"}
drone_b_fwd = drone_b.forward_to(
    gcs_b,
    admin,
    log_server,
    filter_fn=lambda msg: msg.get_type() in telemetry_types,
)

# You can also register multiple callbacks at once by passing a list to set_callback()
def forward_gcs_b_to_drone(msg):
    drone_b.send_msg(msg)

def forward_gcs_b_to_observers(msg):
    admin.send_msg(msg)
    log_server.send_msg(msg)

gcs_b.set_callback([forward_gcs_b_to_drone, forward_gcs_b_to_observers])

# ---------------------------------------------------------
# Step 3: Decorators (@device.on_message) for custom logic
# ---------------------------------------------------------

# Receive ONLY HEARTBEAT and STATUSTEXT messages from Drone A
@drone_a.on_message("HEARTBEAT", "STATUSTEXT")
def inspect_drone_a_status(msg):
    if msg.get_type() == "HEARTBEAT":
        print(f"[Drone A] Heartbeat (system={msg.get_srcSystem()}, base_mode={msg.base_mode})")
    else:
        print(f"[Drone A] Status: {msg.text}")

# Receive ALL messages from Admin and route based on target_system, or broadcast
@admin.on_message
def route_admin_commands(msg):
    target_sys = getattr(msg, "target_system", 0)

    if target_sys == 1:
        drone_a.send_msg(msg)
        gcs_a.send_msg(msg)
    elif target_sys == 2:
        drone_b.send_msg(msg)
        gcs_b.send_msg(msg)
    else:
        # Broadcast to every registered device except Admin and Log Server
        router.broadcast(msg, exclude={admin, log_server})

    log_server.send_msg(msg)

# Add and remove an extra callback dynamically at any time
def debug_admin_logger(msg):
    print(f"[Admin] Sent {msg.get_type()}")

admin.add_callback(debug_admin_logger)
# Later, if you want to stop debugging:
# admin.remove_callback(debug_admin_logger)
# drone_b.remove_callback(drone_b_fwd)

# ---------------------------------------------------------
# Step 4: Register devices and run using a context manager
# ---------------------------------------------------------

with router:
    for device in [drone_a, drone_b, gcs_a, gcs_b, admin, log_server]:
        router.add_device(device)

    # Press Ctrl+C to stop cleanly (all devices are disconnected automatically)
    router.route_loop()
