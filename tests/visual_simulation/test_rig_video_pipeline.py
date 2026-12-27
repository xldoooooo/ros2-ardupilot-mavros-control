"""CPU-only checks for ordered H.264 input from independent JPEG decoders."""

import hashlib
import json
import threading

import av
import cv2
import numpy as np
import pytest

from visual_simulation.camera_rig import cameras
from visual_simulation.inspection_media import rig_video


def _burst(camera):
    """Use colored, nonidentical originals and an intentional source gap."""
    rng = np.random.default_rng(42)
    for seq in (0, 1, 3, 4, 5):
        pixels = rng.integers(0, 256, (camera["height"], camera["width"], 3), dtype=np.uint8)
        payload = cv2.imencode(".jpg", pixels)[1].tobytes()
        yield dict(camera_id="down", seq=seq, path=rig_video.frame_path(camera, seq),
                   width=camera["width"], height=camera["height"], sample_ns=seq, arrival_ns=seq + 1,
                   exposure_ns=round(seq * 1e9 / 60), retention="checkpoints", _jpeg=payload,
                   jpeg_bytes=len(payload), sha256=hashlib.sha256(payload).hexdigest())


@pytest.fixture
def cpu_movie(monkeypatch):
    movie = rig_video._movie
    monkeypatch.setattr(rig_video, "_movie", lambda path, camera, codec: movie(path, camera, "libx264"))
    return dict(cameras("04")["down"], width=160, height=96, fps=60)


def test_parallel_decodes_match_serial_movie_and_flush_idle_tail(tmp_path, monkeypatch, cpu_movie):
    """Force the second decode to finish first, then leave the last frame without a successor."""
    run, read, append = rig_video.Track._run, rig_video.Track._read, rig_video.Track._append
    ready, second, tail = threading.Event(), threading.Event(), threading.Event()

    def start(track):
        ready.wait()
        run(track)

    def decode(track, row, *args):
        if track.camera["role"] == "navigation" and row["seq"] == 0:
            assert second.wait(5)
        result = read(track, row, *args)
        if row["seq"] == 1:
            second.set()
        return result

    def commit(track, *args):
        append(track, *args)
        if track.last_seq == 5:
            tail.set()

    monkeypatch.setattr(rig_video.Track, "_run", start)
    monkeypatch.setattr(rig_video.Track, "_read", decode)
    monkeypatch.setattr(rig_video.Track, "_append", commit)
    movies = []
    for role in ("navigation", "inspection"):
        ready.clear()
        tail.clear()
        camera = dict(cpu_movie, role=role)
        rows = list(_burst(camera))
        track = rig_video.Track(tmp_path / role, tmp_path, "test", camera)
        try:
            for row in rows:
                track.submit(row)
            ready.set()
            assert tail.wait(5), track.error
            track.stop()
            assert not track.error and track.pts == [0, 17, 50, 67, 83]
            index = list(map(json.loads, track.frames.read_text().splitlines()))
            assert [r["sha256"] for r in index] == [r["sha256"] for r in rows]
            assert all("_jpeg" in r for r in rows)
            with av.open(str(track.video)) as movie:
                movies.append([(f.pts * f.time_base, f.to_ndarray().tobytes()) for f in movie.decode(video=0)])
        finally:
            ready.set()
            track.close()
    assert len(movies[0]) == 5 and movies[0] == movies[1]


@pytest.mark.parametrize("fault, error", [("digest", "损坏的曝光原片"), ("size", "JPEG 分辨率不符")])
def test_parallel_decode_rejects_corrupt_original_in_order(tmp_path, cpu_movie, fault, error):
    rows = list(_burst(cpu_movie))
    if fault == "digest":
        rows[2]["sha256"] = "0" * 64
    else:
        payload = cv2.imencode(".jpg", np.zeros((48, 80, 3), np.uint8))[1].tobytes()
        rows[2].update(_jpeg=payload, jpeg_bytes=len(payload), sha256=hashlib.sha256(payload).hexdigest())
    track = rig_video.Track(tmp_path / "media", tmp_path, "test", cpu_movie)
    try:
        for row in rows:
            track.submit(row)
        with pytest.raises(RuntimeError, match=error):
            track.finish({}, {"expected": len(rows), "wrong_route": 0, "duplicates": 0})
        assert track.pts == [0, 17] and not track.archive.inventory
    finally:
        track.close()
