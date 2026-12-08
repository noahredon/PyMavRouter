"""Basic blocking routing example (multiple drones, GCS, admin, and log server).

Demonstrates:
- Explicit pymavlink connection strings (serial with baud, udpout)
- Writing custom routing rules with set_callback()
- Target-system-based routing (sending admin commands to Team A, Team B, or all)
- Clean shutdown via the MavRouter context manager (press Ctrl+C to stop)
"""

from pathlib import Path
import sys

# Allow running directly from the repository without installing the package first
sys.path.append(str(Path(__file__).resolve().parent.parent))

from pymavrouter import MavDevice, MavRouter


def main():
    # ---------------------------------------------------------
    # Step 1: Define all devices (Drones, GCS, Admin, Logs)
    # ---------------------------------------------------------

    # Drones connected via USB/serial telemetry radios
    drone_team_a = MavDevice(address="/dev/ttyUSB0", listen_to=True, baud=57600)
    drone_team_b = MavDevice(address="/dev/ttyUSB1", listen_to=True, baud=57600)

    # Ground Control Stations listening over UDP
    gcs_team_a = MavDevice(address="udpout:192.168.1.10:14610", listen_to=True)
    gcs_team_b = MavDevice(address="udpout:192.168.2.20:14620", listen_to=True)

    # Local admin GCS and send-only logging server
    admin = MavDevice(address="udpout:127.0.0.1:14550", listen_to=True)
    # listen_to=False because the log server only receives data; it never sends anything back
    log_server = MavDevice(address="udpout:127.0.0.1:14560", listen_to=False)

    # ---------------------------------------------------------
    # Step 2: Define custom routing callbacks
    # ---------------------------------------------------------

    def callback_drone_a(msg):
        gcs_team_a.send_msg(msg)
        admin.send_msg(msg)
        log_server.send_msg(msg)

    def callback_drone_b(msg):
        gcs_team_b.send_msg(msg)
        admin.send_msg(msg)
        log_server.send_msg(msg)

    def callback_gcs_a(msg):
        drone_team_a.send_msg(msg)
        admin.send_msg(msg)
        log_server.send_msg(msg)

    def callback_gcs_b(msg):
        drone_team_b.send_msg(msg)
        admin.send_msg(msg)
        log_server.send_msg(msg)

    def callback_admin(msg):
        # Route targeted commands to the right team, or broadcast if no specific target
        target_sys = getattr(msg, "target_system", 0)
        if target_sys == 1:
            drone_team_a.send_msg(msg)
            gcs_team_a.send_msg(msg)
        elif target_sys == 2:
            drone_team_b.send_msg(msg)
            gcs_team_b.send_msg(msg)
        else:
            drone_team_a.send_msg(msg)
            gcs_team_a.send_msg(msg)
            drone_team_b.send_msg(msg)
            gcs_team_b.send_msg(msg)

        log_server.send_msg(msg)
        print(f"New msg from admin: {msg.get_type()}")

    drone_team_a.set_callback(callback_drone_a)
    drone_team_b.set_callback(callback_drone_b)
    gcs_team_a.set_callback(callback_gcs_a)
    gcs_team_b.set_callback(callback_gcs_b)
    admin.set_callback(callback_admin)

    # ---------------------------------------------------------
    # Step 3: Register devices and run the blocking loop
    # ---------------------------------------------------------

    with MavRouter(dialect="ardupilotmega", mavlink_version=2.0, forward_bad_data=False) as router:
        for device in [drone_team_a, drone_team_b, gcs_team_a, gcs_team_b, admin, log_server]:
            router.add_device(device)

        # Blocks until Ctrl+C (all devices are disconnected automatically on exit)
        router.route_loop()


if __name__ == "__main__":
    main()
