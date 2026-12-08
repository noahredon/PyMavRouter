"""Unit and loopback tests for MavDevice."""

import socket
import time
from unittest.mock import patch

import pytest
from pymavlink import mavutil

from pymavrouter import DeviceStats, MavDevice, MavRouter
from tests.conftest import get_free_tcp_port, get_free_udp_port


def test_connect_disconnect_lifecycle():
    port = get_free_udp_port()
    dev = MavDevice(f"udpin:127.0.0.1:{port}", listen_to=True)

    assert not dev.is_connected()
    assert dev.connect() is True
    assert dev.is_connected()
    assert dev.master is not None

    # Second connect() is a safe no-op returning True
    master_before = dev.master
    assert dev.connect() is True
    assert dev.master is master_before

    dev.disconnect()
    assert not dev.is_connected()
    assert dev.master is None

    # Second disconnect() is a safe no-op
    dev.disconnect()
    assert not dev.is_connected()


def test_failed_connect_returns_false_and_records_error():
    closed_port = get_free_tcp_port()
    dev = MavDevice(f"tcp:127.0.0.1:{closed_port}", listen_to=True, auto_reconnect=False)

    assert dev.connect() is False
    assert not dev.is_connected()
    assert dev.master is None
    assert dev.get_stats().errors == 1


def test_baud_and_connection_kwargs_forwarded():
    port = get_free_udp_port()
    udp_dev = MavDevice(
        f"udpin:127.0.0.1:{port}",
        listen_to=True,
        baud=57600,
        source_system=42,
        source_component=191,
        udp_timeout=5,
    )
    assert udp_dev.connect() is True
    assert udp_dev.master.source_system == 42
    assert udp_dev.master.source_component == 191
    assert udp_dev.master.timeout == 5
    udp_dev.disconnect()

    with patch("pymavrouter.device.mavutil.mavlink_connection") as mock_conn:
        mock_conn.return_value.mav = object()
        serial_dev = MavDevice(
            "/dev/ttyUSB0",
            listen_to=True,
            baud=921600,
            source_system=10,
            retries=1,
        )
        serial_dev.connect()
        mock_conn.assert_called_once_with(
            "/dev/ttyUSB0",
            baud=921600,
            input=True,
            autoreconnect=False,
            force_connected=False,
            retries=1,
            source_system=10,
        )


def test_identity_equality_and_hashability():
    port = get_free_udp_port()
    dev_in = MavDevice(f"127.0.0.1:{port}", listen_to=True, is_input=True)
    dev_out = MavDevice(f"127.0.0.1:{port}", listen_to=False, is_input=False)

    assert dev_in != dev_out
    assert len({dev_in, dev_out}) == 2
    mapping = {dev_in: "in", dev_out: "out"}
    assert mapping[dev_in] == "in"
    assert mapping[dev_out] == "out"


def test_callback_registration_api():
    port = get_free_udp_port()
    dev = MavDevice(f"udpin:127.0.0.1:{port}", listen_to=True)

    cb1 = lambda msg: None  # noqa: E731
    cb2 = lambda msg: None  # noqa: E731

    # Single callable
    dev.set_callback(cb1)
    assert dev._get_callbacks() == [cb1]

    # List of callables (deduplicated, preserving order)
    dev.set_callback([cb1, cb2, cb1])
    assert dev._get_callbacks() == [cb1, cb2]

    # add_callback avoids duplicates, remove_callback removes cleanly
    dev.add_callback(cb1)
    assert dev._get_callbacks() == [cb1, cb2]
    dev.remove_callback(cb1)
    assert dev._get_callbacks() == [cb2]
    dev.remove_callback(cb1)  # no-op if already absent
    assert dev._get_callbacks() == [cb2]

    # None clears all callbacks
    dev.set_callback(None)
    assert dev._get_callbacks() == []

    # Invalid callbacks raise TypeError
    with pytest.raises(TypeError):
        dev.set_callback([cb1, "not_callable"])
    with pytest.raises(TypeError):
        dev.add_callback(123)


def test_on_message_decorator_all_and_filtered():
    port = get_free_udp_port()
    dev = MavDevice(f"udpin:127.0.0.1:{port}", listen_to=True)

    all_seen = []
    hb_seen = []
    empty_parens_seen = []

    @dev.on_message
    def on_all(msg):
        all_seen.append(msg.get_type())

    @dev.on_message()
    def on_all_parens(msg):
        empty_parens_seen.append(msg.get_type())

    @dev.on_message("HEARTBEAT")
    def on_hb(msg):
        hb_seen.append(msg.get_type())

    with MavRouter() as router:
        router.add_device(dev)
        sender = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port}")
        try:
            sender.mav.heartbeat_send(2, 3, 0, 0, 0)
            sender.mav.statustext_send(mavutil.mavlink.MAV_SEVERITY_INFO, b"hi")
            time.sleep(0.02)
            router._route_step()
            router._route_step()
        finally:
            sender.close()

    assert all_seen == ["HEARTBEAT", "STATUSTEXT"]
    assert empty_parens_seen == ["HEARTBEAT", "STATUSTEXT"]
    assert hb_seen == ["HEARTBEAT"]


def test_forward_to_with_filter_and_removal():
    port_in = get_free_udp_port()
    port_out = get_free_udp_port()

    src = MavDevice(f"udpin:127.0.0.1:{port_in}", listen_to=True)
    dst_tx = MavDevice(f"udpout:127.0.0.1:{port_out}", listen_to=False)
    dst_rx = MavDevice(f"udpin:127.0.0.1:{port_out}", listen_to=True)

    received = []
    dst_rx.set_callback(lambda msg: received.append(msg.get_type()))
    fwd_cb = src.forward_to(dst_tx, filter_fn=lambda msg: msg.get_type() == "STATUSTEXT")

    with MavRouter() as router:
        router.add_device(src)
        router.add_device(dst_tx)
        router.add_device(dst_rx)

        sender = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port_in}")
        try:
            sender.mav.heartbeat_send(2, 3, 0, 0, 0)
            sender.mav.statustext_send(mavutil.mavlink.MAV_SEVERITY_INFO, b"only-this")
            time.sleep(0.02)
            for _ in range(5):
                router._route_step()

            assert received == ["STATUSTEXT"]

            # Remove forwarding callback and verify no more messages are forwarded
            src.remove_callback(fwd_cb)
            sender.mav.statustext_send(mavutil.mavlink.MAV_SEVERITY_INFO, b"after-remove")
            time.sleep(0.02)
            for _ in range(5):
                router._route_step()

            assert received == ["STATUSTEXT"]
        finally:
            sender.close()


def test_device_stats_and_reset():
    port_enabled = get_free_udp_port()
    port_disabled = get_free_udp_port()

    rx = MavDevice(f"udpin:127.0.0.1:{port_enabled}", listen_to=True, enable_stats=True)
    tx = MavDevice(f"udpout:127.0.0.1:{port_enabled}", listen_to=False, enable_stats=True)
    disabled = MavDevice(f"udpin:127.0.0.1:{port_disabled}", listen_to=True, enable_stats=False)

    with MavRouter() as router:
        router.add_device(rx)
        router.add_device(tx)
        router.add_device(disabled)

        # Send 1 via send_msg() and 1 via master.mav.statustext_send()
        hb = tx.master.mav.heartbeat_encode(2, 3, 0, 0, 0)
        hb.pack(tx.master.mav)
        tx.send_msg(hb)
        tx.master.mav.statustext_send(mavutil.mavlink.MAV_SEVERITY_INFO, b"stats")

        # Send corrupt bytes to trigger BAD_DATA
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as raw:
            raw.sendto(b"\xfe\x09\x00\x01\x01\x00badcrcbytes!!", ("127.0.0.1", port_enabled))
            raw.sendto(b"\xfe\x09\x00\x01\x01\x00badcrcbytes!!", ("127.0.0.1", port_disabled))

        time.sleep(0.02)
        for _ in range(5):
            router._route_step()

        rx_stats = rx.get_stats()
        tx_stats = tx.get_stats()

        assert rx_stats.rx_msgs == 2
        assert rx_stats.bad_data >= 1
        assert rx_stats.errors == 0
        assert rx_stats.last_rx_time is not None

        assert tx_stats.tx_msgs == 2
        assert tx_stats.errors == 0

        assert disabled.get_stats() == DeviceStats()

        # Snapshot mutation must not affect internal stats
        rx_stats.rx_msgs = 999
        assert rx.get_stats().rx_msgs == 2

        # reset_stats() zeroes all counters
        rx.reset_stats()
        assert rx.get_stats() == DeviceStats()


def test_portdead_during_mav_send_closes_cleanly():
    port = get_free_udp_port()
    dev = MavDevice(f"udpout:127.0.0.1:{port}", listen_to=False)
    assert dev.connect() is True

    dev.master.portdead = True
    dev.master.mav.statustext_send(mavutil.mavlink.MAV_SEVERITY_INFO, b"after dead")

    assert not dev.is_connected()
    assert dev.master is None
    assert dev.get_stats().errors == 1
