"""Background-thread routing and dynamic topology management example.

Demonstrates:
- Running MavRouter in a background daemon thread with start_routing_in_thread()
- Dynamically removing and adding devices while routing continues uninterrupted
- Injecting MAVLink messages safely from the main thread via master.mav.*_send()
- Automatic thread shutdown and device disconnection via the context manager
"""

from pathlib import Path
import sys
import time

# Allow running directly from the repository without installing the package first
sys.path.append(str(Path(__file__).resolve().parent.parent))

from pymavrouter import MavDevice, MavRouter, mavutil


def main():
    # ---------------------------------------------------------
    # Step 1: Define devices and routing rules
    # ---------------------------------------------------------

    drone = MavDevice(address="/dev/ttyUSB0", listen_to=True, baud=57600)
    primary_gcs = MavDevice(address="udpout:192.168.1.10:14610", listen_to=True)
    backup_gcs = MavDevice(address="udpout:192.168.1.11:14610", listen_to=True)
    admin = MavDevice(address="udpout:127.0.0.1:14550", listen_to=True)

    # Drone forwards telemetry to both GCS endpoints (if connected) and Admin
    drone.forward_to(primary_gcs, backup_gcs, admin)
    primary_gcs.forward_to(drone)
    backup_gcs.forward_to(drone)

    # ---------------------------------------------------------
    # Step 2: Run the router in a background thread
    # ---------------------------------------------------------

    with MavRouter(dialect="ardupilotmega", mavlink_version=2.0, forward_bad_data=False) as router:
        router.add_device(drone)
        router.add_device(primary_gcs)
        router.add_device(admin)

        print("Starting router in the background...")
        router.start_routing_in_thread()

        try:
            print("Main thread: routing active for 20 seconds...")
            time.sleep(20)

            # Remove the primary GCS while the router keeps running
            print("Main thread: removing primary GCS...")
            router.remove_device(primary_gcs)

            # Inject a MAVLink STATUSTEXT safely from the main thread
            if admin.is_connected():
                print("Main thread: notifying Admin...")
                admin.master.mav.statustext_send(
                    mavutil.mavlink.MAV_SEVERITY_INFO,
                    b"Primary GCS disconnected; switching to backup.",
                )

            # Dynamically bring a backup GCS online
            print("Main thread: adding backup GCS...")
            router.add_device(backup_gcs)

            print("Main thread: routing active for 15 more seconds...")
            time.sleep(15)

        except KeyboardInterrupt:
            print("Interrupted by user.")

    # Exiting the 'with' block automatically stops the background thread
    # and disconnects all registered devices.
    print("Router stopped cleanly.")


if __name__ == "__main__":
    main()
