from dataclasses import dataclass, replace
import logging
import os
import select
import time
import threading
from typing import Callable, Iterable, Optional, Union

from pymavlink import mavutil

logger = logging.getLogger(__name__)
if not logging.getLogger().handlers:
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )


@dataclass
class DeviceStats:
    """Lightweight per-device traffic and error counters."""

    rx_msgs: int = 0
    tx_msgs: int = 0
    bad_data: int = 0
    errors: int = 0
    last_rx_time: Optional[float] = None


class MavDevice:
    def __init__(
        self,
        address: str,
        listen_to: bool,
        is_input: bool = True,
        baud: int = 115200,
        auto_reconnect: bool = True,
        reconnect_interval: float = 2.0,
        enable_stats: bool = True,
        **connection_kwargs,
    ):
        """Create an object representing a MAVLink device (drone, GCS, simulator, log server, etc.).
        Call .connect() (or add the device to a MavRouter) to open the connection.

        Common address examples:
            - Serial / USB radio: ``/dev/ttyUSB0``, ``/dev/ttyACM0``, or ``COM3``
              (set ``baud`` to match your device).
            - Wait for incoming UDP data (e.g. a drone or simulator sending to your PC):
              ``udpin:0.0.0.0:14550`` (or ``udpin:127.0.0.1:14550`` for local apps).
            - Send UDP data to another app (e.g. QGroundControl or Mission Planner):
              ``udpout:127.0.0.1:14550`` (or ``udpout:192.168.1.10:14550`` on another PC).
            - Broadcast UDP data to all devices on the local network:
              ``udpbcast:192.168.1.255:14550``.
            - Connect to a TCP server (e.g. ArduPilot SITL): ``tcp:127.0.0.1:5760``.
            - Wait for a TCP client to connect to your router: ``tcpin:0.0.0.0:5760``.

        Args:
            address (str): Connection address for the device (see examples above).
                Using explicit prefixes (``udpin:``, ``udpout:``, ``tcp:``, ``tcpin:``)
                is recommended so you do not have to worry about ``is_input``.
            listen_to (bool): True if you want to receive messages from this device;
                False if you only send messages to it (e.g. a log server).
            is_input (bool): Only used when ``address`` is a bare ``<ip>:<port>``
                without a prefix (e.g. ``127.0.0.1:14580``). Set to ``True`` to wait for
                data on that address (same as ``udpin:``), or ``False`` to send data to
                that address (same as ``udpout:``). Ignored for serial ports and addresses
                that already start with ``udpin:``, ``udpout:``, ``tcp:``, or ``tcpin:``.
            baud (int): Serial speed in bits per second (e.g. 57600 for telemetry radios,
                115200 or 921600 for USB). Ignored for UDP/TCP connections.
            auto_reconnect (bool): Automatically retry connecting if the link fails or drops.
            reconnect_interval (float): Minimum delay in seconds between reconnection attempts.
            enable_stats (bool): Track per-device message, bad-data, and error counters.
            **connection_kwargs: Additional keyword arguments forwarded to pymavlink's mavlink_connection()
                (e.g. source_system, source_component, robust_parsing, udp_timeout).
        """
        self.address = address
        self.is_input = is_input
        self.listen_to = listen_to
        self.baud = baud
        self.auto_reconnect = auto_reconnect
        self.reconnect_interval = reconnect_interval
        self.enable_stats = enable_stats
        self.connection_kwargs = connection_kwargs
        self.master: mavutil.mavfile = None
        self._is_connected = False
        self._last_connect_attempt = 0.0
        self._stats = DeviceStats()
        self._callbacks: list[Callable] = []
        self._lock = threading.Lock()

    def is_connected(self) -> bool:
        """Returns True if the device is connected."""
        return self._is_connected

    def get_stats(self) -> DeviceStats:
        """Return a thread-safe snapshot of this device's traffic and error counters."""
        with self._lock:
            return replace(self._stats)

    def reset_stats(self):
        """Reset all traffic and error counters for this device."""
        with self._lock:
            self._stats = DeviceStats()

    def _record_error(self):
        if not self.enable_stats:
            return
        with self._lock:
            self._stats.errors += 1

    def _close_master(self):
        """Close the underlying pymavlink connection (caller must hold self._lock)."""
        try:
            if self.master is not None:
                self.master.close()
        except Exception:
            pass
        finally:
            self.master = None
            self._is_connected = False

    def _should_reconnect(self) -> bool:
        """Return True if this device is disconnected or dead and ready to reconnect."""
        if not self.auto_reconnect:
            return False
        master = self.master
        is_dead = not self._is_connected or master is None or master.portdead
        if not is_dead:
            return False
        return (time.monotonic() - self._last_connect_attempt) >= self.reconnect_interval

    def connect(self) -> bool:
        """Connect this object to the MAVLink device.

        Returns:
            bool: True if the connection is active, False otherwise.
        """
        with self._lock:
            if self._is_connected:
                logger.warning("Already connected to %s; aborting connect.", self.address)
                return True

            self._last_connect_attempt = time.monotonic()
            try:
                connection_options = {
                    "baud": self.baud,
                    "input": self.is_input,
                    "autoreconnect": False,
                    "force_connected": False,
                    "retries": 0,
                    **self.connection_kwargs,
                }
                self.master = mavutil.mavlink_connection(
                    self.address,
                    **connection_options,
                )
                self.master.first_byte = False

                # Mark TCP client connections as dead on EOF or reset so the router can reconnect them
                if isinstance(self.master, mavutil.mavtcp):
                    master = self.master
                    def mark_port_dead():
                        master.portdead = True
                    master.handle_eof = mark_port_dead
                    master.handle_disconnect = mark_port_dead

                self.master.mav.send = self.__send
                self._is_connected = True
                return True
            except Exception as e:
                if self.enable_stats:
                    self._stats.errors += 1
                self._close_master()
                logger.error("Error while connecting to %s: %s", self.address, e)
                return False

    def disconnect(self):
        """Disconnect this object from the MAVLink device."""
        with self._lock:
            if not self._is_connected and self.master is None:
                return
            self._close_master()

    def send_msg(self, m):
        """Send a MAVLink message to this device.
        Note: this method is thread-safe, you can send it even if another thread is sending message to this device.

        Args:
            m: The MAVLink message to send.
        """
        mbuf = m.get_msgbuf()
        with self._lock:
            if not self._is_connected or self.master is None:
                return

            try:
                self.master.write(mbuf)
                if self.master.portdead:
                    if self.enable_stats:
                        self._stats.errors += 1
                    self._close_master()
                elif self.enable_stats:
                    self._stats.tx_msgs += 1
            except Exception as e:
                if self.enable_stats:
                    self._stats.errors += 1
                logger.error("Error while writing to %s: %s", self.address, e)
                self._close_master()

    def set_callback(self, callback: Optional[Union[Callable, Iterable[Callable]]]):
        """Replace all registered callbacks on this device with one or more callbacks.
        Each callback must be a callable taking one mandatory argument (the received MAVLink message).

        Args:
            callback: A single callable, an iterable of callables, or None to clear all callbacks.
        """
        with self._lock:
            if callback is None:
                self._callbacks = []
            elif callable(callback):
                self._callbacks = [callback]
            else:
                callbacks = list(callback)
                if not all(callable(cb) for cb in callbacks):
                    raise TypeError("All callbacks must be callable.")
                self._callbacks = list(dict.fromkeys(callbacks))

    def add_callback(self, callback: Callable):
        """Register an additional callback invoked when a MAVLink message is received."""
        if not callable(callback):
            raise TypeError("Callback must be callable.")
        with self._lock:
            if callback not in self._callbacks:
                self._callbacks.append(callback)

    def remove_callback(self, callback: Callable):
        """Remove a previously registered callback from this device."""
        with self._lock:
            if callback in self._callbacks:
                self._callbacks.remove(callback)

    def _get_callbacks(self) -> list[Callable]:
        with self._lock:
            return list(self._callbacks)

    def on_message(self, *msg_types):
        """Decorator to register a callback on this device.

        Can be used without arguments to receive all messages:
            @device.on_message
            def handle(msg): ...

        Or with one or more MAVLink message type names to filter incoming messages:
            @device.on_message("HEARTBEAT", "SYS_STATUS")
            def handle_status(msg): ...
        """
        if len(msg_types) == 1 and callable(msg_types[0]):
            callback = msg_types[0]
            self.add_callback(callback)
            return callback

        allowed_types = set(msg_types)

        def decorator(callback: Callable):
            if not allowed_types:
                self.add_callback(callback)
                return callback

            def filtered_callback(msg):
                if msg.get_type() in allowed_types:
                    callback(msg)

            filtered_callback.__name__ = getattr(callback, "__name__", "filtered_callback")
            self.add_callback(filtered_callback)
            return callback

        return decorator

    def forward_to(
        self,
        *targets: "MavDevice",
        filter_fn: Optional[Callable] = None,
    ) -> Callable:
        """Register a callback forwarding received messages to one or more target devices.

        Args:
            *targets: Target MavDevice instances to forward messages to.
            filter_fn: Optional predicate ``(msg) -> bool``; only messages returning True are forwarded.

        Returns:
            The registered forwarding callback (can be passed to remove_callback() later).
        """
        def _forward(msg):
            if filter_fn is not None and not filter_fn(msg):
                return
            for target in targets:
                target.send_msg(msg)

        self.add_callback(_forward)
        return _forward

    def _process_master(self) -> list:
        """Read available bytes from the port and parse them into MAVLink messages."""
        with self._lock:
            if not self.listen_to or not self._is_connected or self.master is None:
                return []

            try:
                try:
                    data = self.master.recv(16 * 1024)
                except BlockingIOError:
                    return []

                if self.master.portdead:
                    logger.warning("Connection lost on %s", self.address)
                    self._close_master()
                    return []

                if not data:
                    return []

                msgs = self.master.mav.parse_buffer(data)
                if msgs:
                    now = time.time() if self.enable_stats else 0.0
                    for msg in msgs:
                        if getattr(self.master, "_timestamp", None) is None:
                            self.master.post_message(msg)
                        if self.enable_stats:
                            if msg.get_type() == "BAD_DATA":
                                self._stats.bad_data += 1
                            else:
                                self._stats.rx_msgs += 1
                                self._stats.last_rx_time = now
                    return msgs

                return []
            except Exception as e:
                if self.enable_stats:
                    self._stats.errors += 1
                logger.error("Error while listening to %s: %s", self.address, e)
                self._close_master()
                return []

    def _sync_dialect(self):
        """Synchronize the device's MAVLink parser/encoder with the currently active pymavlink dialect."""
        with self._lock:
            if self.master is None or self.master.mav.__class__ is mavutil.mavlink.MAVLink:
                return

            (callback, callback_args, callback_kwargs) = (
                self.master.mav.callback,
                self.master.mav.callback_args,
                self.master.mav.callback_kwargs,
            )
            (send_callback, send_callback_args, send_callback_kwargs) = (
                self.master.mav.send_callback,
                self.master.mav.send_callback_args,
                self.master.mav.send_callback_kwargs,
            )
            self.master.mav = mavutil.mavlink.MAVLink(
                self.master,
                srcSystem=self.master.source_system,
                srcComponent=self.master.source_component,
            )
            self.master.mav.robust_parsing = self.master.robust_parsing
            self.master.WIRE_PROTOCOL_VERSION = mavutil.mavlink.WIRE_PROTOCOL_VERSION
            (self.master.mav.callback, self.master.mav.callback_args, self.master.mav.callback_kwargs) = (
                callback,
                callback_args,
                callback_kwargs,
            )
            (self.master.mav.send_callback, self.master.mav.send_callback_args, self.master.mav.send_callback_kwargs) = (
                send_callback,
                send_callback_args,
                send_callback_kwargs,
            )
            self.master.mav.send = self.__send

    def __send(self, mavmsg, force_mavlink1: bool = False) -> None:
        with self._lock:
            if not self._is_connected or self.master is None:
                return
            mav = self.master.mav
            try:
                buf = mavmsg.pack(mav, force_mavlink1=force_mavlink1)
                mav.file.write(buf)
                mav.seq = (mav.seq + 1) % 256
                mav.total_packets_sent += 1
                mav.total_bytes_sent += len(buf)
                if self.master.portdead:
                    if self.enable_stats:
                        self._stats.errors += 1
                    self._close_master()
                    return
                if self.enable_stats:
                    self._stats.tx_msgs += 1
            except Exception as e:
                if self.enable_stats:
                    self._stats.errors += 1
                logger.error("Error while writing to %s: %s", self.address, e)
                self._close_master()
                return
            send_callback = mav.send_callback
            send_callback_args = mav.send_callback_args
            send_callback_kwargs = mav.send_callback_kwargs
        if send_callback is not None and send_callback_args is not None and send_callback_kwargs is not None:
            send_callback(mavmsg, *send_callback_args, **send_callback_kwargs)


class MavRouter:
    def __init__(self, dialect: str = "ardupilotmega", mavlink_version: float = 2.0, forward_bad_data: bool = False):
        """Create a MAVLink router.

        Note: dialect and mavlink_version configure pymavlink globally for the process.
        """
        if mavlink_version == 2.0:
            os.environ['MAVLINK20'] = '1'
        elif mavlink_version == 1.0:
            os.environ.pop('MAVLINK20', None)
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
