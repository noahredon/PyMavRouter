"""Integration and concurrency tests for MavRouter."""

import socket
import threading
import time

import pytest
from pymavlink import mavutil

from pymavrouter import MavDevice, MavRouter
from tests.conftest import get_free_tcp_port, get_free_udp_port, wait_until


def test_select_only_reads_ready_listened_devices_and_no_busy_loop():
    port_active = get_free_udp_port()
    port_idle = get_free_udp_port()
    port_nolisten = get_free_udp_port()

    rx_active = MavDevice(f"udpin:127.0.0.1:{port_active}", listen_to=True)
    rx_idle = MavDevice(f"udpin:127.0.0.1:{port_idle}", listen_to=True)
    no_listen = MavDevice(f"udpin:127.0.0.1:{port_nolisten}", listen_to=False)

    received = []
    rx_active.set_callback(lambda msg: received.append(msg.get_type()))

    idle_calls = 0
    orig_idle_process = rx_idle._process_master

    def counted_idle_process():
        nonlocal idle_calls
        idle_calls += 1
        return orig_idle_process()

    rx_idle._process_master = counted_idle_process

    with MavRouter() as router:
        router.add_device(rx_active)
        router.add_device(rx_idle)
        router.add_device(no_listen)

        sender = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port_active}")
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as raw:
            try:
                sender.mav.heartbeat_send(2, 3, 0, 0, 0)
                # Send unread data to the listen_to=False device; must not trigger a busy-loop
                raw.sendto(b"unread-data", ("127.0.0.1", port_nolisten))
                time.sleep(0.02)

                router._route_step()
                assert received == ["HEARTBEAT"]
                assert idle_calls == 0

                # Next step has no readable listened fds -> must wait ~10ms (select timeout)
                t0 = time.monotonic()
                router._route_step()
                elapsed = time.monotonic() - t0
                assert elapsed >= 0.008, f"Busy-loop detected ({elapsed * 1000:.2f}ms)"
                assert idle_calls == 0
            finally:
                sender.close()


def test_bad_data_filtering():
    port_drop = get_free_udp_port()
    port_forward = get_free_udp_port()

    # forward_bad_data=False drops BAD_DATA
    dropped_msgs = []
    dev_drop = MavDevice(f"udpin:127.0.0.1:{port_drop}", listen_to=True)
    dev_drop.set_callback(lambda msg: dropped_msgs.append(msg.get_type()))

    with MavRouter(forward_bad_data=False) as router:
        router.add_device(dev_drop)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as raw:
            raw.sendto(b"\xfe\x09\x00\x01\x01\x00badcrcbytes!!", ("127.0.0.1", port_drop))
        time.sleep(0.02)
        router._route_step()
        assert dropped_msgs == []
        assert dev_drop.get_stats().bad_data >= 1

    # forward_bad_data=True dispatches BAD_DATA to callbacks
    forwarded_msgs = []
    dev_fwd = MavDevice(f"udpin:127.0.0.1:{port_forward}", listen_to=True)
    dev_fwd.set_callback(lambda msg: forwarded_msgs.append(msg.get_type()))

    with MavRouter(forward_bad_data=True) as router:
        router.add_device(dev_fwd)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as raw:
            raw.sendto(b"\xfe\x09\x00\x01\x01\x00badcrcbytes!!", ("127.0.0.1", port_forward))
        time.sleep(0.02)
        router._route_step()
        assert "BAD_DATA" in forwarded_msgs


def test_callback_exception_isolation():
    port_a = get_free_udp_port()
    port_b = get_free_udp_port()

    dev_a = MavDevice(f"udpin:127.0.0.1:{port_a}", listen_to=True)
    dev_b = MavDevice(f"udpin:127.0.0.1:{port_b}", listen_to=True)

    sibling_received = threading.Event()
    b_received = threading.Event()

    @dev_a.on_message
    def broken_callback(msg):
        raise RuntimeError("boom in callback")

    @dev_a.on_message
    def healthy_sibling(msg):
        sibling_received.set()

    @dev_b.on_message
    def on_b(msg):
        b_received.set()

    with MavRouter() as router:
        router.add_device(dev_a)
        router.add_device(dev_b)
        router.start_routing_in_thread()

        sender_a = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port_a}")
        sender_b = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port_b}")
        try:
            sender_a.mav.heartbeat_send(2, 3, 0, 0, 0)
            sender_b.mav.heartbeat_send(2, 3, 0, 0, 0)

            assert sibling_received.wait(timeout=1.0)
            assert b_received.wait(timeout=1.0)
            assert router._thread is not None and router._thread.is_alive()
            assert dev_a.get_stats().errors == 1
        finally:
            sender_a.close()
            sender_b.close()


def test_broadcast_with_single_and_multiple_exclusions():
    port_1 = get_free_udp_port()
    port_2 = get_free_udp_port()

    tx1 = MavDevice(f"udpout:127.0.0.1:{port_1}", listen_to=False)
    rx1 = MavDevice(f"udpin:127.0.0.1:{port_1}", listen_to=True)
    tx2 = MavDevice(f"udpout:127.0.0.1:{port_2}", listen_to=False)
    rx2 = MavDevice(f"udpin:127.0.0.1:{port_2}", listen_to=True)

    got_1 = []
    got_2 = []
    rx1.set_callback(lambda msg: got_1.append(msg.get_type()))
    rx2.set_callback(lambda msg: got_2.append(msg.get_type()))

    with MavRouter() as router:
        for dev in [tx1, rx1, tx2, rx2]:
            router.add_device(dev)

        hb = tx1.master.mav.heartbeat_encode(2, 3, 0, 0, 0)
        hb.pack(tx1.master.mav)

        # Exclude single device tx1 -> only tx2 sends -> rx2 receives
        router.broadcast(hb, exclude=tx1)
        time.sleep(0.02)
        for _ in range(3):
            router._route_step()
        assert got_1 == []
        assert got_2 == ["HEARTBEAT"]

        # Exclude iterable {tx2, rx1, rx2} -> only tx1 sends -> rx1 receives
        router.broadcast(hb, exclude={tx2, rx1, rx2})
        time.sleep(0.02)
        for _ in range(3):
            router._route_step()
        assert got_1 == ["HEARTBEAT"]
        assert got_2 == ["HEARTBEAT"]


def test_context_manager_and_stop_modes():
    port_1 = get_free_udp_port()
    dev1 = MavDevice(f"udpin:127.0.0.1:{port_1}", listen_to=True)

    # 1. Context manager stops thread and disconnects devices
    with MavRouter() as router:
        router.add_device(dev1)
        router.start_routing_in_thread()
        first_thread = router._thread
        assert first_thread is not None and first_thread.is_alive()

        # Double start must not spawn a second thread
        router.start_routing_in_thread()
        assert router._thread is first_thread

    assert router._thread is None
    assert not dev1.is_connected()

    # 2. Context manager disconnects devices on exception and propagates it
    port_2 = get_free_udp_port()
    dev2 = MavDevice(f"udpin:127.0.0.1:{port_2}", listen_to=True)
    with pytest.raises(ValueError, match="expected failure"):
        with MavRouter() as router:
            router.add_device(dev2)
            assert dev2.is_connected()
            raise ValueError("expected failure")
    assert not dev2.is_connected()

    # 3. stop() when not running returns immediately
    router_idle = MavRouter()
    t0 = time.monotonic()
    router_idle.stop()
    assert (time.monotonic() - t0) < 0.1

    # 4. Blocking route_loop() stopped via router.stop() from inside a callback
    port_3 = get_free_udp_port()
    dev3 = MavDevice(f"udpin:127.0.0.1:{port_3}", listen_to=True)
    router3 = MavRouter()
    seen = []

    @dev3.on_message
    def stop_blocking(msg):
        seen.append(msg.get_type())
        router3.stop()

    router3.add_device(dev3)
    sender = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port_3}")
    try:
        sender.mav.heartbeat_send(2, 3, 0, 0, 0)
        router3.route_loop()
    finally:
        sender.close()
    assert seen == ["HEARTBEAT"]
    assert not dev3.is_connected()

    # 5. Threaded loop stopped via router.stop() from inside its own callback
    port_4 = get_free_udp_port()
    dev4 = MavDevice(f"udpin:127.0.0.1:{port_4}", listen_to=True)
    router4 = MavRouter()
    dev4.set_callback(lambda msg: router4.stop())
    router4.add_device(dev4)
    router4.start_routing_in_thread()
    t = router4._thread

    sender4 = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port_4}")
    try:
        sender4.mav.heartbeat_send(2, 3, 0, 0, 0)
        t.join(timeout=1.0)
        assert not t.is_alive()
        assert not dev4.is_connected()
        router4.stop_routing_in_thread()  # alias still works cleanly
    finally:
        sender4.close()


def test_thread_safety_concurrent_send_remove_and_callback_mutation():
    port_rx = get_free_udp_port()
    port_dyn = get_free_udp_port()
    port_tx = get_free_udp_port()

    rx = MavDevice(f"udpin:127.0.0.1:{port_rx}", listen_to=True)
    dyn = MavDevice(f"udpin:127.0.0.1:{port_dyn}", listen_to=True)
    tx = MavDevice(f"udpout:127.0.0.1:{port_tx}", listen_to=False)

    callback_mutated = threading.Event()

    with MavRouter() as router:
        @rx.on_message
        def mutate_router(msg):
            # Must not deadlock when calling add_device / remove_device inside a callback
            router.add_device(dyn)
            router.remove_device(dyn)
            callback_mutated.set()

        router.add_device(rx)
        router.add_device(tx)
        router.start_routing_in_thread()

        sender = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port_rx}")
        try:
            sender.mav.heartbeat_send(2, 3, 0, 0, 0)
            assert callback_mutated.wait(timeout=1.0), "Deadlock in callback mutation"
            assert not dyn.is_connected() and dyn.master is None

            hb = tx.master.mav.heartbeat_encode(2, 3, 0, 0, 0)
            hb.pack(tx.master.mav)
            mav = tx.master.mav

            errors = []
            stop_spam = threading.Event()

            def spam_send_msg():
                try:
                    while not stop_spam.is_set():
                        tx.send_msg(hb)
                except Exception as exc:
                    errors.append(exc)

            def spam_mav_send():
                try:
                    while not stop_spam.is_set():
                        mav.statustext_send(mavutil.mavlink.MAV_SEVERITY_INFO, b"concurrent")
                except Exception as exc:
                    errors.append(exc)

            t1 = threading.Thread(target=spam_send_msg)
            t2 = threading.Thread(target=spam_mav_send)
            t1.start()
            t2.start()
            time.sleep(0.05)
            router.remove_device(tx)
            time.sleep(0.05)
            stop_spam.set()
            t1.join(timeout=1.0)
            t2.join(timeout=1.0)

            assert not errors, f"Concurrent send/remove raised: {errors}"
            assert not tx.is_connected() and tx.master is None
        finally:
            sender.close()


def test_dialect_sync_and_version_validation():
    with pytest.raises(ValueError):
        MavRouter(mavlink_version=3.0)

    port = get_free_udp_port()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", port))
        sock.settimeout(1.0)

        # Configure v1.0 first and connect a device BEFORE creating the v2.0 router
        MavRouter(dialect="common", mavlink_version=1.0)
        dev = MavDevice(f"udpout:127.0.0.1:{port}", listen_to=False)
        assert dev.connect() is True
        assert dev.master.WIRE_PROTOCOL_VERSION == "1.0"

        with MavRouter(dialect="ardupilotmega", mavlink_version=2.0) as router:
            router.add_device(dev)
            assert dev.master.WIRE_PROTOCOL_VERSION == "2.0"
            assert dev.master.mav.file is dev.master

            dev.master.mav.statustext_send(mavutil.mavlink.MAV_SEVERITY_INFO, b"v2 frame")
            data, _ = sock.recvfrom(1024)
            assert data[0] == 0xFD, f"Expected MAVLink 2.0 magic 0xFD, got {hex(data[0])}"


def test_tcp_disconnect_detection_and_auto_reconnect():
    port_retry = get_free_tcp_port()
    port_no_retry = get_free_tcp_port()

    client = MavDevice(
        f"tcp:127.0.0.1:{port_retry}",
        listen_to=True,
        auto_reconnect=True,
        reconnect_interval=0.1,
    )
    no_retry = MavDevice(
        f"tcp:127.0.0.1:{port_no_retry}",
        listen_to=True,
        auto_reconnect=False,
        reconnect_interval=0.05,
    )

    received = []
    got_first = threading.Event()
    got_second = threading.Event()

    @client.on_message
    def on_msg(msg):
        received.append(msg.get_type())
        if len(received) == 1:
            got_first.set()
        elif len(received) == 2:
            got_second.set()

    with MavRouter() as router:
        router.add_device(client)
        router.add_device(no_retry)
        assert not client.is_connected()
        assert not no_retry.is_connected()

        router.start_routing_in_thread()

        srv1 = mavutil.mavlink_connection(
            f"tcpin:127.0.0.1:{port_retry}",
            autoreconnect=False,
            force_connected=False,
            retries=0,
        )
        srv_no_retry = mavutil.mavlink_connection(
            f"tcpin:127.0.0.1:{port_no_retry}",
            autoreconnect=False,
            force_connected=False,
            retries=0,
        )
        srv2 = None
        try:
            # 1. Auto-connects once server starts
            assert wait_until(client.is_connected, timeout=1.5)
            assert wait_until(lambda: (srv1.recv(1024), srv1.port is not None)[1], timeout=1.0)
            srv1.mav.heartbeat_send(2, 3, 0, 0, 0)
            assert got_first.wait(timeout=1.0)

            # auto_reconnect=False stays disconnected
            time.sleep(0.1)
            assert not no_retry.is_connected()

            # 2. Graceful TCP EOF is detected and cleans up master
            srv1.port.close()
            srv1.close()
            assert wait_until(lambda: not client.is_connected(), timeout=1.0)
            assert client.master is None

            # 3. Server restarts -> client auto-reconnects and receives next message
            srv2 = mavutil.mavlink_connection(
                f"tcpin:127.0.0.1:{port_retry}",
                autoreconnect=False,
                force_connected=False,
                retries=0,
            )
            assert wait_until(client.is_connected, timeout=1.5)
            assert wait_until(lambda: (srv2.recv(1024), srv2.port is not None)[1], timeout=1.0)
            srv2.mav.heartbeat_send(2, 3, 0, 0, 0)
            assert got_second.wait(timeout=1.0)
            assert received == ["HEARTBEAT", "HEARTBEAT"]
        finally:
            srv1.close()
            srv_no_retry.close()
            if srv2 is not None:
                srv2.close()


def test_router_get_stats():
    port = get_free_udp_port()
    rx = MavDevice(f"udpin:127.0.0.1:{port}", listen_to=True)
    tx = MavDevice(f"udpout:127.0.0.1:{port}", listen_to=False)

    with MavRouter() as router:
        router.add_device(rx)
        router.add_device(tx)

        tx.master.mav.heartbeat_send(2, 3, 0, 0, 0)
        time.sleep(0.02)
        router._route_step()

        stats = router.get_stats()
        assert set(stats.keys()) == {rx, tx}
        assert stats[tx].tx_msgs == 1
        assert stats[rx].rx_msgs == 1
