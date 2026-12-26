"""V2 native image identity, recorded time and isolated receiver failure cases."""

import io
import json
import socket
import struct
import threading
from contextlib import contextmanager

import cv2
import numpy as np
import pytest

from visual_simulation.ue.bridge import MAX_HEADER
from visual_simulation.ue.multicam import samples
from visual_simulation.ue.optics_samples import write_pair
from visual_simulation.ue.transport import (
    MAX_JPEG,
    Multiplexer,
    check_delivery,
    check_ready,
    read_message,
)

SITE = "fuyang"
LAYOUT = "legacy-fuyang-v1"
RIG = "a" * 64
SPECS = {k: {"width": 32, "height": 24, "output_mode": "raw"} for k in ("down", "side")}
READY = {"protocol_version": 2, "scene": SITE, "layout_hash": LAYOUT, "rig_hash": RIG,
         "status": "ready", "cameras": [dict(c, camera_id=k) for k, c in SPECS.items()]}


def _wire(header, data=b""):
    body = json.dumps(dict(header, payload_bytes=len(data))).encode()
    return struct.pack("<I", len(body)) + body + data


def _jpeg(level=20, width=32):
    return cv2.imencode(".jpg", np.full((24, width), level, np.uint8))[1].tobytes()


def _row(index):
    return {"session_id": "current", "protocol_version": 2, "rig_hash": RIG, "layout_hash": LAYOUT,
            "count": 0, "frame": index, "captures": [
                {"camera_id": k, "seq": index, "exposure_ns": index * 100} for k in SPECS]}


def _reply(camera, index, data=None, **changes):
    header = {"session_id": "current", "protocol_version": 2, "rig_hash": RIG, "camera_id": camera,
              "frame": index, "seq": index, "exposure_ns": index * 100, "width": 32, "height": 24,
              "encoding": "jpeg", "status": "ok"}
    return _wire({**header, **changes}, _jpeg() if data is None else data)


@contextmanager
def _peer(capacity=4, *, optional=False):
    """A local stream with no flight stack and no listening port."""
    local, remote = socket.socketpair()
    with local, remote:
        remote.sendall(_wire(READY))
        cameras = {k: dict(c, required=not optional or k == "down") for k, c in SPECS.items()}
        mux = Multiplexer(local, SITE, LAYOUT, RIG, cameras, "current", capacity=capacity)
        try:
            yield mux, remote
        finally:
            mux.close()


def test_fragmented_disordered_and_stale():
    """A reply can only complete one pending exposure, in its own session and lens."""
    with _peer() as (mux, remote):
        first = mux.submit(_row(0), b"")
        second = mux.submit(_row(1), b"")
        tail = _reply("side", 1, _jpeg(50))
        remote.sendall(_reply("side", 0, session_id="expired") + _reply("foreign", 0))
        for boundary in (1, 2, 23, 127):
            remote.sendall(tail[:boundary])
            tail = tail[boundary:]
        remote.sendall(tail + _reply("side", 1) + _reply("side", 0, _jpeg(80)))
        assert second["side"].result(2)[0] == _jpeg(50)
        assert first["side"].result(2)[0] == _jpeg(80)
        assert not first["down"].done() and not second["down"].done()
        remote.sendall(_reply("down", 0) + _reply("down", 1))
        assert first["down"].result(2)[0] == second["down"].result(2)[0] == _jpeg()
        assert mux.errors == {"wrong_route": 1, "duplicate": 1, "stale_session": 1}
        assert mux.reordered["side"] == 1
        assert mux.statistics()["outstanding"] == 0
        with pytest.raises(ValueError, match="重复"):
            mux.submit(_row(1), b"")


def test_slow_optional_lens_and_reconnect():
    with _peer(1) as (mux, remote):
        group = mux.submit(_row(0), b"")
        remote.sendall(_reply("down", 0))
        group["down"].result(2)
        later = mux.submit(_row(1), b"")
        with pytest.raises(BufferError):
            later["side"].result(2)
        remote.sendall(_reply("down", 1))
        later["down"].result(2)
        assert mux.peak == {"side": 1, "down": 1}
        remote.shutdown(socket.SHUT_WR)
        with pytest.raises(ConnectionError):
            group["side"].result(2)
    with _peer() as (mux, remote):
        group = mux.submit(_row(0), b"")
        remote.sendall(_reply("down", 0, session_id="previous") + _reply("down", 0) + _reply("side", 0))
        assert all(result.result(2)[0] == _jpeg() for result in group.values())
        assert mux.errors == {"stale_session": 1}


def test_disconnect_preserves_unanswered_exposures_after_shutdown():
    with _peer() as (mux, remote):
        group = mux.submit(_row(0), b"")
        remote.sendall(_reply("down", 0))
        remote.shutdown(socket.SHUT_WR)
        assert group["down"].result(2)[0] == _jpeg()
        with pytest.raises(ConnectionError):
            group["side"].result(2)
    audit = mux.statistics()
    assert audit["pending"] == 0 and audit["outstanding"] == 1
    assert audit["submitted"] == {"down": 1, "side": 1}
    assert audit["received"] == {"down": 1} and audit["abandoned"] == {"side": 1}
    assert audit["required_errors"] == {"side": {"abandoned": 1}}
    with pytest.raises(RuntimeError, match="abandoned"):
        check_delivery(audit)


@pytest.mark.parametrize("cut", [0, 2, 15, -1])
def test_close_when_shutdown_does_not_wake_socket(monkeypatch, cut):
    """WinSock can leave the read pending even after a successful shutdown."""
    monkeypatch.setattr(socket.socket, "shutdown", lambda *args: None)
    with _peer() as (mux, remote):
        group = mux.submit(_row(0), b"")
        remote.sendall(_reply("down", 0) + _reply("side", 0)[:cut])
        group["down"].result(2)
        closer = threading.Thread(target=mux.close, daemon=True)
        closer.start()
        try:
            closer.join(2)
            assert not closer.is_alive() and not mux.reader.is_alive()
        finally:
            remote.close()
            closer.join(2)
        with pytest.raises(ConnectionError):
            group["side"].result(2)
    assert mux.statistics()["abandoned"] == {"side": 1}


def test_pause_during_payload_preserves_framing():
    with _peer() as (mux, remote):
        group = mux.submit(_row(0), b"")
        payload = _reply("side", 0)
        remote.sendall(payload[:-1])
        with pytest.raises(TimeoutError):
            group["side"].result(0.5)
        remote.sendall(payload[-1:] + _reply("down", 0))
        assert all(f.result(2)[0] == _jpeg() for f in group.values())
    assert not mux.statistics()["errors"]


def test_unannounced_reply_before_valid_group_is_not_a_clean_delivery():
    with _peer() as (mux, remote):
        group = mux.submit(_row(0), b"")
        remote.sendall(_reply("foreign", 0) + _reply("side", 0) + _reply("down", 0))
        assert all(f.result(2)[0] == _jpeg() for f in group.values())
    audit = mux.statistics()
    assert audit["submitted"] == audit["received"] and not audit["outstanding"]
    assert audit["session_errors"] == {"wrong_route": 1}
    with pytest.raises(RuntimeError, match="wrong_route"):
        check_delivery(audit)


@pytest.mark.parametrize("optional", [True, False])
def test_extra_duplicate_cannot_displace_another_lens(optional):
    with _peer(optional=optional) as (mux, remote):
        group = mux.submit(_row(0), b"")
        remote.sendall(_reply("side", 0) + _reply("side", 0, _jpeg(80)) + _reply("down", 0))
        assert all(f.result(2)[0] == _jpeg() for f in group.values())
    audit = mux.statistics()
    assert audit["received"] == audit["submitted"] and not audit["abandoned"]
    assert audit["errors"] == {"duplicate": 1} and not audit["session_errors"]
    if optional:
        with pytest.warns(RuntimeWarning, match="选配.*duplicate"):
            check_delivery(audit)
    else:
        with pytest.raises(RuntimeError, match="必需.*duplicate"):
            check_delivery(audit)


def test_clean_close_allows_idle_gaps_and_out_of_order_valid_replies():
    with _peer() as (mux, remote):
        groups = [mux.submit(_row(i), b"") for i in (0, 4)]
        remote.sendall(b"".join(_reply(name, i) for i in (4, 0) for name in SPECS))
        for group in groups:
            assert all(f.result(2)[0] == _jpeg() for f in group.values())
    audit = mux.statistics()
    assert audit["submitted"] == audit["received"] == {"down": 2, "side": 2}
    assert audit["reordered"] == {"down": 1, "side": 1}
    assert not audit["errors"] and not audit["outstanding"] and not audit["abandoned"]
    check_delivery(audit)


@pytest.mark.parametrize("bad", [
    {"frame": 9}, {"exposure_ns": 55}, {"width": 13}, {"encoding": "png"}, {"rig_hash": "a"},
    {"status": "error", "error": "readback", "data": b""}, {"data": _jpeg(width=31)}, {"data": b"short"},
])
def test_wrong_reply_fails_only_its_channel(bad):
    with _peer() as (mux, remote):
        group = mux.submit(_row(0), b"")
        remote.sendall(_reply("side", 0, **bad) + _reply("down", 0))
        with pytest.raises(ValueError):
            group["side"].result(2)
        assert group["down"].result(2)[0] == _jpeg()
        assert mux.errors == {"invalid": 1}


def test_protocol_schema_and_size_limits():
    for key in ("rig_hash", "layout_hash", "scene", "status", "cameras"):
        with pytest.raises(ValueError):
            check_ready({**READY, key: None}, b"", SITE, LAYOUT, RIG, SPECS)
    with pytest.raises(ValueError):
        read_message(io.BytesIO(struct.pack("<I", MAX_HEADER + 1)))
    with pytest.raises(ConnectionError):
        read_message(io.BytesIO(_reply("down", 0)[:-1]))
    for size in (-1, True, MAX_JPEG + 1):
        header = json.dumps({"protocol_version": 2, "payload_bytes": size}).encode()
        with pytest.raises(ValueError):
            read_message(io.BytesIO(struct.pack("<I", len(header)) + header))
    with pytest.raises(ValueError, match="协议"):
        read_message(io.BytesIO(_wire({"protocol_version": 1})))


def test_prepared_schedule_preserves_optical_pose_after_seek(tmp_path):
    """Subset replay must preserve recorded exposure times and post-actuation camera poses."""
    source = tmp_path / "source.jsonl"
    source.with_suffix(".bin").write_bytes(b"")
    source.write_text("".join(json.dumps({"frame": i, "pose": [0, 0, 1, 0, 0, 0],
                                          "t": i / 60, "count": 0, "offset_bytes": 0}) + "\n"
                              for i in range(8)))
    states = list(samples(source, SITE, "04"))
    assert [len(r["captures"]) for r, _ in states] == [3, 0] * 4
    captured = states[4][0]["captures"][0]
    captured["T_world_camera"][0][3] += .012
    path = tmp_path / "recorded.jsonl"
    write_pair(path, states)
    header, _ = next(samples(path, SITE, "04", captured["camera_id"], start=4, count=1))
    assert header["session_id"] != states[4][0]["session_id"]
    assert header["captures"] == [captured]
    assert captured["seq"] == 2 and captured["exposure_ns"] == 66666667
    with pytest.raises(ValueError, match="装配"):
        list(samples(path, SITE, "03"))
    with pytest.raises(ValueError, match="布局"):
        list(samples(path, SITE, "04", layout_hash="different"))
