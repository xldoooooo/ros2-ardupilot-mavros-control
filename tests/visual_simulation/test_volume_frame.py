"""Offline reads of a single indexed JPEG from a live-recorded USTAR layout."""

import hashlib
import io
import json
import tarfile
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from visual_simulation.__main__ import _missing_evidence
from visual_simulation.frames import inputs
from visual_simulation.inspection_media.volume_io import read_jpeg


@pytest.fixture
def frame(tmp_path):
    jpeg = cv2.imencode(".jpg", np.full((8, 16, 3), 80, np.uint8))[1].tobytes()
    row = dict(camera_id="down", seq=0, path="frames/0000001.jpeg", jpeg_bytes=len(jpeg),
               volume="b-images-01abcdef-001.tar", sha256=hashlib.sha256(jpeg).hexdigest())
    with tarfile.open(tmp_path / row["volume"], "w:", format=tarfile.USTAR_FORMAT) as archive:
        for path in ("rig_frames/left/0000001.jpeg", row["path"]):
            member = tarfile.TarInfo(path)
            member.size = len(jpeg)
            row["jpeg_offset"] = archive.offset + tarfile.BLOCKSIZE
            archive.addfile(member, io.BytesIO(jpeg))
    return row, jpeg


def test_volume_replay_ignores_loose_copy_and_never_falls_back(tmp_path, frame):
    row, jpeg = frame
    loose = tmp_path / row["path"]
    loose.parent.mkdir()
    loose.write_bytes(b"legacy")
    assert read_jpeg(tmp_path, {"path": row["path"]}) == b"legacy"
    assert read_jpeg(tmp_path, dict(row, camera_id="left", path="rig_frames/left/0000001.jpeg",
                                   jpeg_offset=512)) == jpeg
    nav = dict(row, frame=1, stamp_ns=1, arrival_ns=2, clock="system", encoding="jpeg",
               width=16, height=8, rectified=False)
    recording = SimpleNamespace(path=tmp_path, streams={"frames": [nav]},
                                manifest={"scene": {"tags": []}, "calibration": {}})
    assert np.all(next(inputs(recording)).image == 80)
    (tmp_path / row["volume"]).unlink()
    with pytest.raises(FileNotFoundError):
        read_jpeg(tmp_path, row)


def test_volume_requires_unlinked_matching_member_and_bounded_position(tmp_path, frame):
    row, _ = frame
    for change in (dict(volume="../bad.tar"), dict(path="../bad.jpeg"), dict(seq=True),
                   dict(jpeg_offset=512), dict(jpeg_offset=513), dict(jpeg_offset=0),
                   dict(jpeg_offset=1 << 90), dict(jpeg_bytes=True), dict(jpeg_bytes=1),
                   dict(jpeg_bytes=1 << 40), dict(sha256="0" * 64), dict(retention="checkpoints")):
        with pytest.raises(ValueError):
            read_jpeg(tmp_path, dict(row, **change))
    path = tmp_path / row["volume"]
    member = tarfile.TarInfo(row["path"])
    member.size, member.type = row["jpeg_bytes"], tarfile.SYMTYPE
    with path.open("r+b") as archive:
        archive.seek(row["jpeg_offset"] - tarfile.BLOCKSIZE)
        archive.write(member.tobuf(tarfile.USTAR_FORMAT))
    with pytest.raises(ValueError, match="成员"):
        read_jpeg(tmp_path, row)
    path.rename(tmp_path / "linked")
    path.symlink_to("linked")
    with pytest.raises((OSError, ValueError)):
        read_jpeg(tmp_path, dict(row, camera_id="left", path="rig_frames/left/0000001.jpeg", jpeg_offset=512))


def test_batch_binds_both_positions_and_rechecks_jpeg(tmp_path, frame):
    row, _ = frame
    row.update(status="ok", frame=9, t=1.0, exposure_ns=1, sample_ns=2, session_id="one", rig_hash="rig")
    nav = dict(stream="frames", **row)
    (tmp_path / "timeline.jsonl").write_text(json.dumps(nav, separators=(",", ":")) + "\n")
    index = tmp_path / "exposures.jsonl"

    def issues(recheck):
        return _missing_evidence(tmp_path, {"camera": {"frames": 1}}, {"rig_retention": "full"}, recheck)

    index.write_text(json.dumps(dict(row, jpeg_offset=512)) + "\n")
    assert issues(False)
    index.write_text(json.dumps(row) + "\n")
    assert not issues(True)
    with (tmp_path / row["volume"]).open("r+b") as archive:
        archive.seek(row["jpeg_offset"] + 2)
        archive.write(b"\0")
    assert not issues(False)
    assert issues(True)
