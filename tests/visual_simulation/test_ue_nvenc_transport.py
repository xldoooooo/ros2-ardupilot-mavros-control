"""Exercise negotiated UE replies over a local socket with CPU-generated H.264 samples."""

import json
import socket
import struct
from contextlib import contextmanager
from fractions import Fraction

import av
import cv2
import numpy as np
import pytest

from visual_simulation.ue.transport import Multiplexer, parse_nvenc

CAMERAS = {name: dict(width=32, height=24, output_mode="raw", role=role)
           for name, role in (("down", "navigation"), ("side", "inspection"))}
READY = dict(status="ready", scene="fuyang", rig_hash="rig", layout_hash="layout",
             cameras=[dict(spec, camera_id=name) for name, spec in CAMERAS.items()])
FIRST = dict(record=True, first=True, gray=True, jpeg=True)
GRAY = dict(record=False, first=False, gray=True, jpeg=False)
PIXELS = np.arange(32 * 24, dtype=np.uint8).reshape(24, 32)
JPEG = cv2.imencode(".jpg", PIXELS)[1].tobytes()


@pytest.fixture(scope="module")
def packets():
    encoder = av.CodecContext.create("libx264", "w")
    encoder.width, encoder.height, encoder.pix_fmt = 32, 24, "yuv420p"
    encoder.time_base, encoder.thread_count = Fraction(1, 30), 1
    encoder.options = {"tune": "zerolatency", "x264-params": "repeat-headers=1:scenecut=0"}
    result = []
    for seq in range(2):
        frame = av.VideoFrame.from_ndarray(PIXELS + seq, format="gray")
        frame.pts = seq
        packet, = encoder.encode(frame)
        assert packet.is_keyframe == (seq == 0)
        result.append(bytes(packet))
    return result


def _wire(header, data=b""):
    body = json.dumps(dict(header, protocol_version=2, payload_bytes=len(data))).encode()
    return struct.pack("<I", len(body)) + body + data


@contextmanager
def _peer(*, direct=True, ready=None):
    local, remote = socket.socketpair()
    with local, remote:
        remote.sendall(_wire(dict(READY, gpu_video="nvenc-v1") if ready is None else ready))
        mux = Multiplexer(local, "fuyang", "layout", "rig", CAMERAS, "test", direct=direct)
        try:
            yield mux, remote
        finally:
            mux.close()


def _submit(mux, seq, **options):
    captures = [dict(camera_id=name, seq=seq, exposure_ns=seq * 10, **extra) for name, extra in options.items()]
    row = dict(protocol_version=2, rig_hash="rig", layout_hash="layout", session_id="test",
               frame=seq, count=0, captures=captures)
    return mux.submit(row, b"", {"drive_count": seq})


def _reply(name, seq, *, video=b"", gray=b"", jpeg=b"", **changes):
    header = dict(session_id="test", camera_id=name, rig_hash="rig", frame=seq, exposure_ns=seq * 10,
                  seq=seq, width=32, height=24, status="ok", encoding="nvenc-v1", keyframe=False,
                  h264_bytes=len(video), gray_bytes=len(gray), jpeg_bytes=len(jpeg))
    return _wire({**header, **changes}, video + gray + jpeg)


@pytest.mark.parametrize("ready", [READY, dict(READY, gpu_video="nvenc-v0"), dict(READY, gpu_video=True)])
def test_direct_handshake_requires_explicit_version(ready):
    with pytest.raises(ValueError, match="重编 UE"), _peer(ready=ready):
        pytest.fail("Handshake accepted an incompatible renderer")


def test_invalid_requests_reserve_no_sequence_or_slot():
    with _peer(direct=False) as (mux, _):
        with pytest.raises(ValueError, match="未协商"):
            _submit(mux, 0, down={"gpu_video": FIRST})
    with _peer() as (mux, _):
        for bad in (None, {}, dict(FIRST, first=1), dict(FIRST, extra=False), dict(FIRST, gray=False),
                    dict(GRAY, first=True), dict(GRAY, jpeg=True)):
            with pytest.raises(ValueError, match="gpu_video"):
                _submit(mux, 0, down={"gpu_video": bad})
        for bad in (FIRST, dict(GRAY, gray=False)):
            with pytest.raises(ValueError, match="gpu_video"):
                _submit(mux, 0, side={"gpu_video": bad})
        assert not mux.sent and not mux.pending


def test_disordered_mixed_modes_keep_the_original_request_and_pixels(packets):
    flags = FIRST.copy()
    with _peer() as (mux, remote):
        first = _submit(mux, 0, down={"gpu_video": flags}, side={"gpu_video": dict(FIRST, gray=False, jpeg=False)})
        flags["jpeg"] = False  # Later edits must not loosen the pending request.
        preview = _submit(mux, 1, down={"gpu_video": GRAY}, side={})
        last = _submit(mux, 2, side={"gpu_video": dict(FIRST, first=False, gray=False)})
        reply = _reply("down", 1, gray=PIXELS.tobytes())
        remote.sendall(reply[:-1])
        remote.sendall(reply[-1:] + _reply("side", 2, video=packets[1], jpeg=JPEG))
        remote.sendall(_reply("side", 1, jpeg=JPEG, encoding="jpeg"))
        remote.sendall(_reply("side", 0, video=packets[0], keyframe=True))
        remote.sendall(_reply("down", 0, video=packets[0], keyframe=True, gray=PIXELS.tobytes(), jpeg=JPEG))
        for seq, group in enumerate((first, preview)):
            image, info = group["down"].result(2)
            assert info["drive_count"] == seq and image == (JPEG if seq == 0 else b"")
            mono = info["_gray"]
            assert mono.dtype == np.uint8 and mono.flags.c_contiguous and not mono.flags.writeable
            assert np.array_equal(mono, PIXELS)
            if seq == 0:
                assert info["_h264"] == packets[0] and info["keyframe"] is True
            else:
                assert "_h264" not in info and "keyframe" not in info
        assert first["side"].result(2)[0] == b""
        image, info = preview["side"].result(2)
        assert image == JPEG and "_gray" not in info and "_h264" not in info
        image, info = last["side"].result(2)
        assert image == JPEG and info["_gray"] is None and info["_h264"] == packets[1] and not info["keyframe"]
        assert not mux.errors and not mux.pending


def test_direct_rejection_is_local_and_preserves_native_error(packets):
    with _peer() as (mux, remote):
        group = _submit(mux, 0, down={"gpu_video": FIRST}, side={})
        remote.sendall(_reply("down", 0, status="error", encoding="jpeg", error="readback failed")
                       + _reply("side", 0, jpeg=JPEG, encoding="jpeg"))
        with pytest.raises(ValueError, match="readback failed"):
            group["down"].result(2)
        assert group["side"].result(2)[0] == JPEG
        group = _submit(mux, 1, down={"gpu_video": GRAY}, side={})
        remote.sendall(_reply("down", 1, jpeg=JPEG, encoding="jpeg") + _reply("side", 1, video=packets[1]))
        for future in group.values():
            with pytest.raises(ValueError):
                future.result(2)
        assert mux.errors == {"invalid": 3} and not mux.pending


def test_direct_sections_are_bound_to_the_exposure(packets):
    def parse(video, gray, jpeg, **changes):
        data = video + gray + jpeg
        header = dict(status="ok", encoding="nvenc-v1", width=32, height=24, keyframe=True,
                      h264_bytes=len(video), gray_bytes=len(gray), jpeg_bytes=len(jpeg), payload_bytes=len(data))
        parse_nvenc({**header, **changes}, data, CAMERAS["down"], FIRST)

    mono = PIXELS.tobytes()
    for key in ("h264_bytes", "gray_bytes", "jpeg_bytes", "payload_bytes"):
        for length in (-1, False, 1.5, None, 0):
            with pytest.raises(ValueError):
                parse(packets[0], mono, JPEG, **{key: length})
    for key in (False, 1, None):
        with pytest.raises(ValueError):
            parse(packets[0], mono, JPEG, keyframe=key)
    other = cv2.imencode(".jpg", PIXELS[:, :-1])[1].tobytes()
    for bad in ((packets[1], mono, JPEG), (b"bad", mono, JPEG), (packets[0], mono[1:], JPEG),
                (packets[0], mono, other), (packets[0], mono, JPEG[:-2]), (packets[0], mono, b"")):
        with pytest.raises(ValueError):
            parse(*bad)
