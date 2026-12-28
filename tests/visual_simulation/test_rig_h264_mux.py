"""Verify direct MP4 recording with CPU-generated Annex B access units."""

import hashlib
import json
import re
from fractions import Fraction

import av
import cv2
import numpy as np
import pytest

from visual_simulation.camera_rig import cameras, editable_rig, load_rig
from visual_simulation.inspection_media import rig_video
from visual_simulation.inspection_media.rig import RigStorage
from visual_simulation.inspection_media.rig_review import tracks


@pytest.fixture(scope="module")
def pictures():
    """Repeat SPS/PPS on IDR and generate a distinct JPEG from the same pixels."""
    encoder = av.CodecContext.create("libx264", "w")
    encoder.width, encoder.height, encoder.pix_fmt = 160, 96, "yuv420p"
    encoder.time_base, encoder.framerate = Fraction(1, 30), Fraction(30)
    encoder.max_b_frames, encoder.gop_size, encoder.thread_count = 0, 3, 1
    encoder.options = {"tune": "zerolatency", "x264-params": "repeat-headers=1:scenecut=0"}
    encoder.open()
    result = []
    for seq in range(5):
        image = np.full((96, 160, 3), (23, 34 * seq, 207), np.uint8)
        frame = av.VideoFrame.from_ndarray(image, format="bgr24")
        frame.pts, frame.time_base = seq, encoder.time_base
        packet, = encoder.encode(frame)
        jpeg = cv2.imencode(".jpg", image)[1].tobytes()
        result.append((seq, bytes(packet), packet.is_keyframe, jpeg))
    assert not encoder.encode(None)
    return result


def _row(camera, picture, *, still=False, digest="rig"):
    seq, data, keyframe, jpeg = picture
    ns = round(seq * 1e9 / 30)
    row = dict(camera_id=camera["camera_id"], width=160, height=96, seq=seq, frame=seq, t=ns / 1e9,
               exposure_ns=ns, sample_ns=ns + 1, arrival_ns=ns + 2, session_id="test", rig_hash=digest,
               source_ns=ns, source_s=ns / 1e9, sample_delta_ns=0, T_world_camera=np.eye(4).tolist(),
               path=rig_video.frame_path(camera, seq), retention="checkpoints", encoding="h264",
               _h264=data, keyframe=keyframe, h264_bytes=len(data), h264_sha256=hashlib.sha256(data).hexdigest(),
               jpeg_bytes=0, sha256=None)
    if still:
        row.update(_jpeg=jpeg, jpeg_bytes=len(jpeg), sha256=hashlib.sha256(jpeg).hexdigest())
    return row


def _nals(packet):
    """The MP4 muxer replaces Annex B start codes with 32-bit lengths."""
    while packet:
        size = int.from_bytes(packet[:4], "big")
        assert 0 < size <= len(packet) - 4
        yield packet[4:4 + size]
        packet = packet[4 + size:]


def test_direct_mux_preserves_packets_pts_and_real_synchronized_stills(tmp_path, monkeypatch, pictures):
    def forbidden(*args):
        pytest.fail("Direct recording must not start a second encoder or decode JPEG frames")

    monkeypatch.setattr(rig_video, "_movie", forbidden)
    monkeypatch.setattr(rig_video.Track, "_read", forbidden)
    spec = editable_rig("04")
    for c in spec["instances"]:
        c["output_size"] = [160, 96]
    frozen = load_rig(spec)
    active = {name: dict(c, direct_video=True) for name, c in cameras(frozen).items()}
    root = tmp_path / "media"
    scene = {"waypoints": [{"index": 1}], "world": {"targets": []}}
    mission = dict(mission_sequence=1, command_id="test")
    request = dict(mission, sequence=1, waypoint_index=1, photo_no="CP1", arrival_ns=1)
    rig = RigStorage(root, tmp_path, scene, active, frozen["rig_hash"])
    exposures = []
    try:
        for picture in pictures:
            for name, camera in active.items():
                # The first possible exposure lacks the navigation JPEG. A later backup must not be selected.
                still = picture[0] in (2, 3) or (picture[0] == 1 and name != "down")
                row = _row(camera, picture, still=still, digest=frozen["rig_hash"])
                exposures.append(dict({k: v for k, v in row.items() if not k.startswith("_")}, status="ok"))
                (tmp_path / row["path"]).parent.mkdir(parents=True, exist_ok=True)
                group = rig.frame(row, request)
                if group:
                    assert picture[0] == 2 and group.keys() == active.keys()
                    rig.photo(request, group)
                    request = None
        assert request is None
        counts = dict(expected=5, received=5, posted=5, first_seq=0, last_seq=4, wrong_route=0, duplicates=0)
        rig.finalize(mission, dict.fromkeys(active, counts))
    finally:
        rig.close()
    (tmp_path / "exposures.jsonl").write_text("".join(json.dumps(row) + "\n" for row in exposures))
    (root / "inventory.json").write_text(json.dumps(rig.inventory))
    cfg = dict(camera_rig=frozen, inspection=True, shared_camera=True, rig_retention="checkpoints",
               rig_video="nvenc", video={"backend": "egl"})
    manifest = dict(experiment=cfg, scene=scene, rig_pipeline={"session_id": "test"})
    summary = dict(rig.summary(), terminal="08", ticket=1, command_id="test", frames=5,
                   rig_retention="checkpoints", rig_video="nvenc")
    samples, (_, _, events) = tracks(tmp_path, root, manifest, summary, {})
    assert len(samples) == 5 and len(events) == 1
    for name, stats in rig.per_camera.items():
        assert stats["direct_video"] and stats["decoded"] == len(pictures)
        assert stats["h264_bytes"] == sum(len(row[1]) for row in pictures)
        rows = list(map(json.loads, (root / stats["frames_path"]).read_text().splitlines()))
        assert [r["pts_ms"] for r in rows] == [0, 33, 67, 100, 133]
        assert rows[0]["jpeg_bytes"] == 0 and rows[0]["sha256"] is None
        image = events[0]["images"][name]
        assert image["seq"] == 2 and image["h264_sha256"] == rows[2]["h264_sha256"]
        assert (tmp_path / image["path"]).read_bytes() == pictures[2][3]
        assert not (tmp_path / rows[3]["path"]).exists()
        assert all("_jpeg" not in r and "_h264" not in r for r in [*rows, image])
        with av.open(str(root / stats["video_path"])) as movie:
            packets = (p for p in movie.demux(video=0) if p.size)
            for pkt, row, (_, data, key, _) in zip(packets, rows, pictures, strict=True):
                assert pkt.is_keyframe == key and pkt.pts == pkt.dts
                assert pkt.pts * pkt.time_base * 1000 == row["pts_ms"]
                assert list(_nals(bytes(pkt))) == re.split(rb"\x00\x00\x00?\x01", data)[1:]


def test_direct_gap_preserves_pts_and_rejects_incomplete_movie(tmp_path, pictures):
    camera = dict(cameras("04")["down"], direct_video=True, width=160, height=96)
    track = rig_video.Track(tmp_path / "media", tmp_path, "test", camera)
    try:
        for picture in pictures:
            if picture[0] != 2:
                track.submit(_row(camera, picture))
        with pytest.raises(ValueError, match="缺失 1"):
            track.finish({}, {"expected": 5, "wrong_route": 0, "duplicates": 0})
        assert track.pts == [0, 33, 100, 133] and track.stats["decoded"] == 4
        assert track.archive.inventory[-1]["state"] == "incomplete"
    finally:
        track.close()


@pytest.mark.parametrize("fault, reason", [
    ("digest", "摘要"), ("length", "载荷"), ("first", "首帧"), ("flag", "关键帧"),
    ("pps", "SPS/PPS"), ("pts", "曝光时间"), ("jpeg", "无原片"),
    ("multiple", "一帧"), ("b_frame", "I/P"), ("bad_still", "损坏的曝光原片"),
])
def test_direct_mux_rejects_bad_input(tmp_path, pictures, fault, reason):
    camera = dict(cameras("04")["down"], direct_video=True, width=160, height=96)
    first, second = [_row(camera, p) for p in pictures[:2]]
    if fault == "digest":
        first["h264_sha256"] = "0" * 64
    elif fault == "length":
        first["h264_bytes"] -= 1
    elif fault == "first":
        first, second = second, _row(camera, pictures[2])
    elif fault == "flag":
        first["keyframe"] = False
    elif fault == "pps":
        data = b"\x00\x00\x01" + re.split(rb"\x00\x00\x00?\x01", first["_h264"])[-1]
        first.update(_h264=data, h264_bytes=len(data), h264_sha256=hashlib.sha256(data).hexdigest())
    elif fault == "pts":
        second["exposure_ns"] = first["exposure_ns"]
    elif fault in ("multiple", "b_frame"):
        data = first["_h264"] + second["_h264"] if fault == "multiple" else b"\x00\x00\x01\x41\xa0"
        second.update(_h264=data, h264_bytes=len(data), h264_sha256=hashlib.sha256(data).hexdigest())
    elif fault == "bad_still":
        first = _row(camera, pictures[0], still=True)
        first["sha256"] = "0" * 64
    else:
        first.update(jpeg_bytes=1, sha256="1" * 64)
    track = rig_video.Track(tmp_path / "media", tmp_path, "test", camera)
    try:
        track.submit(first)
        track.submit(second)
        with pytest.raises(RuntimeError, match=reason):
            track.finish({}, {"expected": 2, "wrong_route": 0, "duplicates": 0})
        assert not track.archive.inventory
    finally:
        track.close()
