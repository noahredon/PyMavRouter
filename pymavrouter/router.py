import logging
import os
import select
import threading
import time
from typing import Iterable, Optional, Union

from pymavlink import mavutil

from .device import DeviceStats, MavDevice

logger = logging.getLogger(__name__)


class MavRouter:
    def __init__(self, dialect: str = "ardupilotmega", mavlink_version: float = 2.0, forward_bad_data: bool = False):
        """Create a MAVLink router.

        Note: dialect and mavlink_version configure pymavlink globally for the process.
        """
        if mavlink_version == 2.0:
            os.environ["MAVLINK20"] = "1"
        elif mavlink_version == 1.0:
            os.environ.pop("MAVLINK20", None)
        else:
            raise ValueError(f"Unsupported mavlink_version: {mavlink_version}. Expected 1.0 or 2.0.")
        mavutil.set_dialect(dialect)
        self.forward_bad_data = forward_bad_data
        self._all_devices: list[MavDevice] = []
        self._stop_event = threading.Event()
        self._thread = None
        self._lock = threading.Lock()

    def add_device(self, device: MavDevice):
        if not device.is_connected():
            device.connect()
        with self._lock:
            if device not in self._all_devices:
                self._all_devices.append(device)
                device._sync_dialect()

    def remove_device(self, device: MavDevice):
        with self._lock:
            if device in self._all_devices:
                self._all_devices.remove(device)
            device.disconnect()

    def get_stats(self) -> dict[MavDevice, DeviceStats]:
        """Return a snapshot of traffic and error counters for all registered devices."""
        with self._lock:
            return {device: device.get_stats() for device in self._all_devices}

    def broadcast(
        self,
        msg,
        exclude: Optional[Union[MavDevice, Iterable[MavDevice]]] = None,
    ):
        """Send a MAVLink message to all registered devices except those in exclude.

        Args:
            msg: The MAVLink message to send.
            exclude: Optional MavDevice or iterable of MavDevice instances to skip.
        """
        if exclude is None:
            excluded: set[MavDevice] = set()
        elif isinstance(exclude, MavDevice):
            excluded = {exclude}
        else:
            excluded = set(exclude)

        with self._lock:
            targets = [d for d in self._all_devices if d not in excluded]

        for device in targets:
            device.send_msg(msg)

    def _route_step(self):
        messages_to_dispatch = []
        devices_to_reconnect: list[MavDevice] = []

        # Hold self._lock while collecting file descriptors, waiting in select(),
        # and reading incoming bytes so remove_device() cannot close a descriptor mid-use.
        with self._lock:
            fd_to_device = {}
            for d in self._all_devices:
                master = d.master
                if not d.is_connected() or master is None or master.portdead:
                    if d._should_reconnect():
                        devices_to_reconnect.append(d)
                    continue

                if d.listen_to:
                    fd = master.fd
                    if fd is not None and (not isinstance(fd, int) or fd >= 0):
                        fd_to_device[fd] = d

            if fd_to_device:
                # Wait until at least one file descriptor is ready for reading
                try:
                    ready_fds, _, _ = select.select(list(fd_to_device.keys()), [], [], 0.01)
                except Exception:
                    return

                # Process only the devices that actually have data ready to read
                for fd in ready_fds:
                    device = fd_to_device[fd]
                    msgs = device._process_master()
                    if msgs:
                        messages_to_dispatch.append((device, msgs))

        # Reconnect disconnected devices outside self._lock so slow connections do not block add/remove
        for device in devices_to_reconnect:
            if device.is_connected():
                device.disconnect()
            if device.connect():
                logger.info("Reconnected to %s", device.address)
                with self._lock:
                    if device not in self._all_devices:
                        device.disconnect()

        if not fd_to_device and not devices_to_reconnect:
            time.sleep(0.01)
            return

        # Dispatch callbacks outside self._lock so callbacks can call add_device()/remove_device()
        for device, msgs in messages_to_dispatch:
            callbacks = device._get_callbacks()
            if not callbacks:
                continue
            for msg in msgs:
                if self.forward_bad_data or msg.get_type() != "BAD_DATA":
                    for callback in callbacks:
                        try:
                            callback(msg)
                        except Exception:
                            device._record_error()
                            logger.exception(
                                "Error in callback %s for %s on message %s",
                                getattr(callback, "__name__", repr(callback)),
                                device.address,
                                msg.get_type(),
                            )

    def _disconnect_all(self):
        with self._lock:
            for device in self._all_devices:
                device.disconnect()

    def _run_loop(self):
        logger.info("Router started")
        try:
            while not self._stop_event.is_set():
                self._route_step()
            logger.info("Routing stopped manually")
        except KeyboardInterrupt:
            logger.info("Routing stopped manually")
        except Exception:
            logger.exception("Exception caught in the routing loop")
        finally:
            self._disconnect_all()
            logger.info("Router stopped")

    def route_loop(self):
        """Run the routing loop in the current thread until stop() or KeyboardInterrupt."""
        if self._thread is not None and self._thread.is_alive():
            logger.warning("Router thread is already running; aborting.")
            return
        self._stop_event.clear()
        self._run_loop()

    def start_routing_in_thread(self):
        """Start the routing loop in a background daemon thread."""
        if self._thread is not None and self._thread.is_alive():
            logger.warning("Router thread is already running; aborting.")
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 1.0):
        """Stop the routing loop (works for both blocking and threaded modes)."""
        self._stop_event.set()
        if self._thread is None:
            return
        if not self._thread.is_alive():
            self._thread = None
            return
        if threading.current_thread() is self._thread:
            return
        self._thread.join(timeout=timeout)
        if self._thread.is_alive():
            logger.warning("Router thread did not stop as expected.")
        else:
            self._thread = None

    def stop_routing_in_thread(self, timeout: float = 1.0):
        """Stop the background routing thread (alias for stop())."""
        self.stop(timeout=timeout)

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.stop()
        self._disconnect_all()
        return False
