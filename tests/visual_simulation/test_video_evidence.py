"""Exercise actual MJPEG decode reuse in one offline batch, without a simulation."""

import hashlib
import json
import os
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
import pytest

from visual_simulation.camera_rig import ExposureClock, cameras, editable_rig, load_rig
from visual_simulation.inspection_media import storage
from visual_simulation.inspection_media.rig_review import tracks
from visual_simulation.inspection_media.rig_video import Track, frame_path
from visual_simulation.recording import sha256


@pytest.fixture
def clip(tmp_path):
    """Register a small real camera product before starting an independent review."""
    name = "gimbal_left"
    spec = editable_rig("04")
    for c in spec["instances"]:
        c["output_size"] = [160, 96]
        c["outputs"].update(ros=False, codec="mjpeg")
    rig = load_rig(spec)
    active = cameras(rig, name)
    camera = active[name]
    clock = ExposureClock(active)
    root = tmp_path / "media"
    track = Track(root, tmp_path, "video-test", camera)
    try:
        for seq in range(3):
            jpeg = cv2.imencode(".jpg", np.full((96, 160, 3), 20 + seq, np.uint8))[1].tobytes()
            path = frame_path(camera, seq)
            (tmp_path / path).parent.mkdir(parents=True, exist_ok=True)
            (tmp_path / path).write_bytes(jpeg)
            ns = clock.time_ns(name, seq)
            track.submit(
                {
                    "camera_id": name,
                    "path": path,
                    "width": 160,
                    "height": 96,
                    "seq": seq,
                    "frame": seq,
                    "rig_hash": rig["rig_hash"],
                    "session_id": clock.session_id,
                    "exposure_ns": ns,
                    "t": ns / 1e9,
                    "sample_ns": ns,
                    "source_s": ns / 1e9,
                    "arrival_ns": ns + 1,
                    "source_ns": ns,
                    "sample_delta_ns": 0,
                    "sha256": hashlib.sha256(jpeg).hexdigest(),
                }
            )
        metadata = {"command_id": "review", "rig_hash": rig["rig_hash"], "plan_hash": None}
        track.finish(
            dict(metadata, mission_sequence=1),
            {
                "expected": 3,
                "received": 3,
                "posted": 3,
                "duplicates": 0,
                "wrong_route": 0,
                "first_seq": 0,
                "last_seq": 2,
            },
        )
        for folder in (track.root, root):
            (folder / "inventory.json").write_text(json.dumps(track.archive.inventory))
        (root / "events.jsonl").write_text("")
    finally:
        track.close()
    manifest = {
        "experiment": {"camera_rig": rig, "sensors": name},
        "scene": {},
        "rig_pipeline": {"session_id": clock.session_id},
    }
    summary = dict(
        metadata,
        ticket=1,
        per_camera={name: track.stats},
        primary_camera=name,
        frames=3,
        dropped=0,
        terminal="08",
    )
    return root / track.stats["video_path"], (tmp_path, root, manifest, summary, {})


def test_same_batch_only_reuses_complete_decode_and_rechecks_each_receipt(clip, monkeypatch):
    path, args = clip
    proof = storage.VideoEvidence()
    decode = storage._decode_video
    calls = []

    def counted(*args):
        calls.append(1)
        return decode(*args)

    monkeypatch.setattr(storage, "_decode_video", counted)
    with pytest.raises(ValueError, match="VideoEvidence"):
        tracks(*args, video_evidence={"decoded": 3, "video_sha256": sha256(path)})
    with ThreadPoolExecutor(max_workers=2) as pool:
        jobs = [pool.submit(tracks, *args, video_evidence=proof) for _ in range(2)]
        assert [len(job.result()[0]) for job in jobs] == [3, 3]
    assert len(calls) == 1
    tracks(*args)  # Separate acceptance must actually decode again.
    assert len(calls) == 2
    summary = args[3]
    summary["scenario"] = "late_photo"
    tracks(*args, video_evidence=proof)
    assert len(calls) == 3
    summary["scenario"] = "normal"
    summary["per_camera"]["gimbal_left"]["decoded"] = 2
    with pytest.raises(ValueError, match="解码数量"):
        tracks(*args, video_evidence=proof)
    assert len(calls) == 3


def test_video_evidence_binds_every_pts_codec_size_digest_and_file(clip):
    path, _ = clip
    proof = storage.VideoEvidence()
    digest = sha256(path)
    pts, size = [0, 33, 67], (160, 96)
    with pytest.raises(RuntimeError, match="时间轴"):
        proof.decode(path, [0, 34, 67], size, "mjpeg", digest=digest)
    assert proof.decode(path, iter(pts), size, "mjpeg", digest=digest) == 3
    for row in [
        ([0, 34, 67], size, "mjpeg"),
        (pts[:2], size, "mjpeg"),
        (pts, size, "h264"),
        (pts, (160, 98), "mjpeg"),
    ]:
        with pytest.raises(ValueError, match="已变更"):
            proof.decode(path, *row, digest=digest)
    with pytest.raises(ValueError, match="摘要"):
        proof.decode(path, pts, size, "mjpeg", digest="0" * 64)
    original, before = path.read_bytes(), path.stat()
    path.write_bytes(original[:-1] + bytes([original[-1] ^ 1]))
    os.utime(path, ns=(before.st_atime_ns, before.st_mtime_ns))
    with pytest.raises(ValueError, match="摘要"):
        proof.decode(path, pts, size, "mjpeg", digest=digest)
    other = path.with_name("replacement.mkv")
    other.write_bytes(original)
    other.replace(path)
    with pytest.raises(ValueError, match="已变更"):
        proof.decode(path, pts, size, "mjpeg", digest=digest)


def test_video_evidence_rejects_aliases(clip):
    path, _ = clip
    proof = storage.VideoEvidence()
    digest = sha256(path)
    for link in ("symlink_to", "hardlink_to"):
        alias = path.with_name(link + ".mkv")
        getattr(alias, link)(path)
        with pytest.raises(ValueError, match="别名|硬链接"):
            proof.decode(alias, [0, 33, 67], (160, 96), "mjpeg", digest=digest)


def test_review_uses_decoded_pts_and_does_not_hash_the_same_movie_twice(clip, monkeypatch):
    from visual_simulation.inspection_review import checks
    from visual_simulation.inspection_review.evidence import Exposure
    from visual_simulation.review_inputs import rows, shared_record

    path, args = clip
    record, folder, manifest, summary, _ = args
    (record / "manifest.json").write_text(
        json.dumps({"mode": "sitl", "finished_ns": 9, "status": "complete"})
    )
    name = "gimbal_left"
    info = summary["per_camera"][name]
    spec = cameras(manifest["experiment"]["camera_rig"], name)[name]
    with shared_record(record) as source:
        source.videos = storage.VideoEvidence()
        tracks(*args, video_evidence=source.videos)
        stamps = {}
        for row in rows(folder / info["frames_path"]):
            cap = Exposure(
                row["t"],
                row["exposure_ns"],
                row["seq"],
                row["frame"],
                None,
                None,
                None,
                None,
                row["arrival_ns"],
                session=row["session_id"],
                digest=row["sha256"],
                source_s=row["source_s"],
                source_ns=row["source_ns"],
                sample_ns=row["sample_ns"],
            )
            stamps[cap.ns] = [(None, None, {name: cap})]
        monkeypatch.setattr(checks, "sha256", lambda _: pytest.fail("movie already checked"))
        product = checks.video_product(name, info, folder, record, stamps, summary["rig_hash"], spec)
        assert not product["issues"] and product["checked"] == product["decoded_frames"] == 3
        assert source.videos.confirmed(path).pts == (0, 33, 67)
        bad = dict(spec, width=162)
        assert checks.video_product(name, info, folder, record, stamps, summary["rig_hash"], bad)["issues"]
