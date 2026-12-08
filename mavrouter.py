import os
import select
import time
import threading

from pymavlink import mavutil


class MavDevice:
    def __init__(self, address: str, listen_to: bool, is_input: bool = True):
        """Create a object for a MAVLink device.
        To initialize connection, use .connect()

        Args:
            address (str): Adress of the device.
            listen_to (bool): True if you want to listen from this device, False otherwise.
            is_input (bool): This flag is set to False only if you want to create a new address (e.g. 127.0.0.1:14580).
        """
        self.address = address
        self.is_input = is_input
        self.listen_to = listen_to
        self.master = None
        self._is_connected = False
        def null_callback(m):
            return
        self._callback = null_callback
        self._lock = threading.Lock()

    def is_connected(self) -> bool:
        """Returns True if the device is connected."""
        return self._is_connected

    def connect(self):
        """Connect this object to the MAVLink device."""
        if self.is_connected():
            print(f"Warning: trying to connect to {self.address} with an already existing connection. Aborting.")
            return

        try:
            self.master = mavutil.mavlink_connection(
                self.address,
                input=self.is_input,
                autoreconnect=True,
                force_connected=True,
                retries=3
            )
            self.master.first_byte = False
            default_write_method = self.master.write
            def new_write(buf):
                with self._lock:
                    default_write_method(buf)
            self.master.write = new_write
            self._is_connected = True
        except Exception as e:
            self._is_connected = False
            self.master = None
            print(f"Error while connecting to {self.address} : {e}")

    def disconnect(self):
        """Disconnect this object from the MAVLink device."""
        if not self.is_connected():
            return

        self.master.close()
        self._is_connected = False

    def send_msg(self, m):
        """Send a MAVLink message to this device.
        Note: this method is thread-safe, you can send it even if another thread is sending message to this device.

        Args:
            m: The MAVLink message to send.
        """
        if not self.is_connected():
            return

        mbuf = m.get_msgbuf()
        try:
            self.master.write(mbuf)
        except Exception as e:
            print(f"Error while writing to {self.master.address} : {e}")
            pass

    def set_callback(self, callback):
        """Set a callback to know what to do after receiving a MAVLink message from this device.
        The callback must be a callable that takes only one mandatory argument:
            - the MAVLink message that we received from this MavDevice

        You can set the callback to None, which is the case by default.
        """
        if callback is None:
            def null_callback(m):
                return
            self._callback = null_callback
        else:
            self._callback = callback

    def _process_master(self) -> list:
        """Read available bytes from the port and parse them into MAVLink messages."""
        if not self.listen_to or not self.is_connected():
            return []

        try:
            try:
                data = self.master.recv(16 * 1024)
            except BlockingIOError:
                return []

            if not data:
                return []

            msgs = self.master.mav.parse_buffer(data)
            if msgs:
                for msg in msgs:
                    if getattr(self.master, "_timestamp", None) is None:
                        self.master.post_message(msg)
                return msgs

            return []
        except Exception as e:
            print(f"Error while listening to {self.address}: {e}")
            return []

    def __eq__(self, other):
        if not isinstance(other, MavDevice):
            return False
        return self.address == other.address




class MavRouter:
    def __init__(self, dialect: str = "ardupilotmega", mavlink_version: float = 2.0, forward_bad_data: bool = False):
        if mavlink_version == 2.0:
            os.environ['MAVLINK20'] = '1'
        else:
            os.environ.pop('MAVLINK20', None)
        mavutil.set_dialect(dialect)
        self.forward_bad_data = forward_bad_data
        self._all_devices: list[MavDevice] = []
        self._stop_event = threading.Event()
        self._thread_stopped_event = threading.Event()
        self._thread = None

    def add_device(self, device: MavDevice):
        if not device.is_connected():
            device.connect()
        self._all_devices.append(device)

    def remove_device(self, device: MavDevice):
        device.disconnect()
        self._all_devices.remove(device)

    def _route_step(self):
        # Collect only connected, listenable devices with a valid file descriptor
        fd_to_device = {}
        for d in self._all_devices:
            if (
                d.listen_to
                and d.is_connected()
                and d.master is not None
                and not d.master.portdead
            ):
                fd = d.master.fd
                if fd is not None and (not isinstance(fd, int) or fd >= 0):
                    fd_to_device[fd] = d

        if not fd_to_device:
            time.sleep(0.01)
            return

        # Wait until at least one file descriptor is ready for reading
        try:
            ready_fds, _, _ = select.select(list(fd_to_device.keys()), [], [], 0.01)
        except Exception:
            return

        # Process only the devices that actually have data ready to read
        for fd in ready_fds:
            device = fd_to_device[fd]
            msgs = device._process_master()

            for msg in msgs:
                if self.forward_bad_data or msg.get_type() != "BAD_DATA":
                    device._callback(msg)

    def route_loop(self):
        print("Router started")
        try:
            while True:
                self._route_step()
        except Exception as e:
            print(f"Exception caught in the routing loop: {e}")
        except KeyboardInterrupt:
            print(f"Routing stopped manually")
        finally:
            for device in self._all_devices:
                device.disconnect()
            print("Router stopped")

    def _route_loop_thread(self):
        print("Router started")
        try:
            while True:
                if self._stop_event.is_set():
                    print(f"Routing stopped manually")
                    break
                self._route_step()
        except Exception as e:
            print(f"Exception caught in the routing loop: {e}")
        finally:
            for device in self._all_devices:
                device.disconnect()
            print("Router stopped")
            self._thread_stopped_event.set()

    def start_routing_in_thread(self):
        self._thread = threading.Thread(target=self._route_loop_thread, args=(), daemon=True)
        self._stop_event.clear()
        self._thread_stopped_event.clear()
        self._thread.start()

    def stop_routing_in_thread(self):
        self._stop_event.set()
        self._thread_stopped_event.wait(timeout=1)
        if not self._thread_stopped_event.is_set():
            print("Warning: thread did not stop as expected")
        else:
            self._thread = None
