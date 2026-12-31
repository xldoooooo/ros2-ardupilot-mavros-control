"""Byte-exact protocol tests using only a synthetic peer on an ephemeral loopback port."""

import math
import os
import socket
import time
from concurrent.futures import ThreadPoolExecutor
from struct import pack
from unittest.mock import Mock

import pytest

from tests.support.mavlink import frame
from visual_simulation import mavlink_io
from visual_simulation.mavlink_io.build import build
from visual_simulation.sitl import telemetry

pytestmark = pytest.mark.integration

# The independent fixtures use the wire order and CRC_EXTRA from common / ardupilotmega.
HEARTBEAT = pack("<IBBBBB", 0, 2, 3, 81, 4, 3)
ORIGIN = (-353632610, 1491652300, 584000)
PREARM = 1 << 28


@pytest.fixture(scope="module")
def connection():
    if not mavlink_io.binary().is_file():
        build()
    return mavlink_io.load().Connection


@pytest.fixture
def pair(connection):
    with socket.socket() as server:
        server.settimeout(3)
        server.bind(("127.0.0.1", 0))
        server.listen()
        link = connection(server.getsockname()[1])
        with server.accept()[0] as peer:
            peer.settimeout(3)
            try:
                yield link, peer
            finally:
                link.close()


def receive(link, count):
    """Only the deadline guards against tests hanging on a broken parser."""
    rows = []
    deadline = time.monotonic() + 5
    while len(rows) < count and time.monotonic() < deadline:
        rows.extend(link.receive())
    assert len(rows) == count
    return rows


def read_exact(peer, length):
    data = bytearray()
    while len(data) < length:
        chunk = peer.recv(length - len(data))
        assert chunk
        data.extend(chunk)
    return bytes(data)


def test_all_rx_types_crc_recovery_and_zero_extension(pair):
    link, peer = pair
    name = b"TEST012345678901"
    state = tuple((i - 10) * 0.25 for i in range(21))
    fields = ("q1 q2 q3 q4 roll pitch yaw xacc yacc zacc xgyro ygyro zgyro "
              "lat lon alt std_dev_horz std_dev_vert vn ve vd")
    expected = dict(zip(fields.split(), state, strict=True), mavpackettype="SIM_STATE", lat_int=-1, lon_int=2147483647)
    rpm = [0, 1, 32768, 65535]
    pwm = [1000, 1220, 1535, 2000]
    frames = [
        frame(0, 50, HEARTBEAT, seq=255),
        frame(1, 124, pack("<III", 0, PREARM, PREARM)),
        frame(1, 124, pack("<III", 0, 0, PREARM)),
        frame(36, 222, pack("<I4H", 0, *pwm)),
        frame(11030, 144, pack("<24x4H", *rpm)),
        frame(108, 32, pack("<21fii", *state, -1, 2147483647)),
        frame(108, 32, pack("<f", 1.0)),  # No extension or tail should leak from the prior frame.
        frame(253, 83, pack("<B50sHB", 6, b"x" * 50, 0xffff, 1)),
        frame(253, 83, b"\x04bad\xff\0extra"),
        frame(22, 220, pack("<fHH16sB", -1.25, 1024, 2, name, 9)),
        frame(49, 39, pack("<iii", *ORIGIN)),
    ]
    damaged = frames[0][:-1] + bytes([frames[0][-1] ^ 1])
    companion = frame(0, 50, pack("<IBBBBB", 0, 18, 8, 0, 0, 3), component=191)
    foreign = frame(49, 39, pack("<iii", 0, 1, 0), system=2)
    other_port = frame(36, 222, pack("<20xB", 1))
    unrelated = frame(2, 137, pack("<QI", 1, 2))
    signed = frame(0, 50, HEARTBEAT, flags=1) + b"\x00" * 13
    start = time.time_ns()
    peer.sendall(b"\x00junk" + damaged + companion + foreign + other_port + unrelated + signed)
    peer.sendall(frames[0][:1])
    assert not link.receive()
    peer.sendall(frames[0][1:8])
    peer.sendall(frames[0][8:] + b"".join(frames[1:]) + damaged + frames[0][:6])
    peer.shutdown(socket.SHUT_WR)
    rows = receive(link, len(frames))
    ns, kinds, data = zip(*rows)
    assert start <= ns[0] <= ns[-1] <= time.time_ns() and list(ns) == sorted(ns)
    assert kinds == ("HEARTBEAT", "SYS_STATUS", "SYS_STATUS", "SERVO_OUTPUT_RAW", "ESC_TELEMETRY_1_TO_4",
                     "SIM_STATE", "SIM_STATE", "STATUSTEXT", "STATUSTEXT", "PARAM_VALUE", "GPS_GLOBAL_ORIGIN")
    assert data[:6] == ((2, 3), True, False, pwm, rpm, expected)
    assert data[6] == dict.fromkeys(expected, 0) | {"mavpackettype": "SIM_STATE", "q1": 1.0}
    assert data[7:] == ("x" * 50, "bad\ufffd", (name.decode(), -1.25), list(ORIGIN))
    with pytest.raises(RuntimeError, match="断开"):
        receive(link, 1)
    stats = link.stats()
    assert stats["bad_frames"] == 3 and stats["foreign"] == 2


def test_tx_wire_values_boundaries_and_sequence_wrap(pair):
    link, peer = pair
    name = b"TEST012345678901"
    expected = []

    def append(msgid, crc, payload):
        expected.append(frame(msgid, crc, payload, seq=len(expected) % 256, system=255, component=0))

    def command(code, msgid, interval):
        append(76, 152, pack("<7fHBBB", msgid, interval, 0, 0, 0, 0, 0, code, 1, 1, 0))

    for invalid in ("", "a" * 17, "a\0b"):
        with pytest.raises(ValueError):
            link.read_parameter(invalid)
    with pytest.raises(ValueError):
        link.set_shove(math.nan, 1000)
    link.subscribe(True)
    for msgid, interval in ((36, 10000), (11030, 10000), (108, 10000), (1, 250000)):
        command(511, msgid, interval)
    link.read_parameter(name.decode())
    append(20, 214, pack("<hBB16s", -1, 1, 1, name))
    link.set_origin(1777777711222333, *ORIGIN)
    append(2, 137, pack("<QI", 1777777711222333, 0))
    append(48, 41, pack("<iiiBQ", *ORIGIN, 1, 0))
    command(512, 49, 0)
    link.set_shove(-1.25, 1200)
    for param, value in ((b"SIM_SHOVE_Y", -1.25), (b"SIM_SHOVE_TIME", 1200)):
        append(23, 168, pack("<fBB16sB", value, 1, 1, param, 9))
    link.subscribe(False)
    command(511, 108, 10000)
    command(511, 1, 250000)
    for _ in range(250):
        link.read_parameter("A")
        append(20, 214, pack("<hBB16s", -1, 1, 1, b"A"))
    wire = b"".join(expected)
    assert read_exact(peer, len(wire)) == wire


def test_v1_receive_does_not_downgrade_v2_sender(pair):
    link, peer = pair
    # Full v1 HEARTBEAT, then v2 ESC telemetry with all 44 payload bytes zero before trimming.
    peer.sendall(bytes.fromhex("fe09000101000000000002035104037ddd") + frame(11030, 144, bytes(44)))
    rows = receive(link, 2)
    assert [(k, data) for _, k, data in rows] == [("HEARTBEAT", (2, 3)), ("ESC_TELEMETRY_1_TO_4", [0] * 4)]
    link.read_parameter("GUID_OPTIONS")
    wire = frame(20, 214, pack("<hBB16s", -1, 1, 1, b"GUID_OPTIONS"), system=255, component=0)
    assert read_exact(peer, len(wire)) == wire


@pytest.mark.parametrize("system,vehicle,autopilot", [(2, 2, 3), (1, 1, 3), (1, 2, 12)])
def test_autopilot_identity_is_checked_even_after_a_valid_heartbeat(pair, system, vehicle, autopilot):
    link, peer = pair
    peer.sendall(frame(0, 50, HEARTBEAT))
    assert receive(link, 1)[0][1] == "HEARTBEAT"
    peer.sendall(frame(0, 50, pack("<IBBBBB", 0, vehicle, autopilot, 0, 0, 3), system=system))
    with pytest.raises(RuntimeError, match="心跳来源"):
        receive(link, 1)


def test_remote_eof_drains_complete_frames_and_stops_writes(pair):
    link, peer = pair
    packet = frame(0, 50, HEARTBEAT)
    peer.sendall(packet + packet[:-1])
    peer.shutdown(socket.SHUT_WR)
    assert receive(link, 1)[0][1] == "HEARTBEAT"
    with pytest.raises(RuntimeError, match="断开"):
        receive(link, 1)
    with pytest.raises(RuntimeError, match="断开"):
        link.read_parameter("EK3_SRC1_POSXY")
    link.close()
    link.close()


def test_bounded_burst_and_shutdown_with_unread_data(pair):
    link, peer = pair
    packets = b"".join(frame(49, 39, pack("<iii", i, -i, 1), seq=i % 256) for i in range(8192))
    peer.sendall(packets)
    assert [r[2][0] for r in receive(link, 8192)] == list(range(8192))
    assert 0 < link.stats()["peak"] < 8192
    peer.sendall(packets)
    link.close()
    with pytest.raises(RuntimeError, match="断开"):
        link.receive()


def test_repeated_reset_and_concurrent_close_release_descriptors(connection):
    """Cover close during a poll, immediate TCP resets and repeated failed opens."""
    with socket.socket() as server, ThreadPoolExecutor(max_workers=1) as pool:
        server.settimeout(3)
        server.bind(("127.0.0.1", 0))
        port = server.getsockname()[1]
        before = len(os.listdir("/proc/self/fd"))
        for _ in range(4):
            with pytest.raises(RuntimeError, match="连接失败"):
                connection(port)
        server.listen()
        for i in range(32):
            link = connection(port)
            with server.accept()[0] as peer:
                if i % 2:
                    future = pool.submit(link.receive)
                    link.close()
                    try:
                        assert future.result(timeout=3) == []
                    except RuntimeError as exc:
                        assert "断开" in str(exc)
                else:
                    link.subscribe(True)
                    peer.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, pack("ii", 1, 0))
                    peer.close()
                    with pytest.raises(RuntimeError, match="断开"):
                        receive(link, 1)
                link.close()
        assert len(os.listdir("/proc/self/fd")) <= before


def test_worker_refuses_host_namespace_and_missing_bridge(monkeypatch, tmp_path):
    with pytest.raises(RuntimeError, match="隔离"):
        telemetry.Telemetry(None)
    mavlink_io.load.cache_clear()
    monkeypatch.setattr(mavlink_io, "binary", lambda: tmp_path / "absent.so")
    with pytest.raises(RuntimeError, match="mavlink_io.build"):
        mavlink_io.load()


def test_readback_gates_and_evidence_timing():
    """Never infer readiness from requests, missing data or a non-finite critical parameter."""
    receiver = telemetry.Telemetry.__new__(telemetry.Telemetry)
    receiver.link = Mock()
    receiver.rec = Mock()
    receiver.error = receiver.origin = None
    receiver.motors = receiver.heartbeat = False
    receiver.sim_messages = receiver.invalid_states = 0
    receiver.required = {"GUID_OPTIONS": 8, "EK3_SRC1_POSXY": 6}
    receiver.parameters = {}
    for _ in range(2):
        receiver._handle(1, "HEARTBEAT", (2, 3))
    receiver.link.subscribe.assert_called_once_with(False)
    receiver._handle(2, "PARAM_VALUE", ("GUID_OPTIONS", 8.0))
    receiver._poll()
    receiver.link.read_parameter.assert_called_once_with("EK3_SRC1_POSXY")
    assert receiver.link.set_origin.call_args.args[1:] == ORIGIN
    assert not receiver.ready()
    receiver._handle(3, "GPS_GLOBAL_ORIGIN", list(ORIGIN))
    with pytest.raises(RuntimeError, match="非有限值"):
        receiver._handle(4, "PARAM_VALUE", ("EK3_SRC1_POSXY", math.inf))
    receiver._handle(5, "PARAM_VALUE", ("EK3_SRC1_POSXY", 6.0))
    receiver._handle(6, "SIM_STATE", {"q1": math.nan})
    assert not receiver.ready() and receiver.invalid_states == 1
    receiver._handle(7, "SIM_STATE", {"q1": 1.0})
    receiver.rec.append.assert_called_once_with("sim_state", receiver.rec.seconds(7), arrival_ns=7,
                                                sample_ns=None, q1=1.0)
    assert receiver.ready()
    receiver._poll()
    assert receiver.link.read_parameter.call_count == receiver.link.set_origin.call_count == 1
    receiver._handle(8, "PARAM_VALUE", ("GUID_OPTIONS", 0.0))
    with pytest.raises(RuntimeError, match="GUID_OPTIONS"):
        receiver.ready()
    receiver._handle(9, "GPS_GLOBAL_ORIGIN", [0, 0, 0])
    with pytest.raises(RuntimeError, match="原点"):
        receiver.ready()
