"""Short-lived sharing across offline readers, with live and changed files excluded."""

import hashlib
import json
import os
from pathlib import Path

import pytest

from visual_simulation.recording import sha256
from visual_simulation.review_inputs import (
    current,
    indexed,
    record_path,
    review_streams,
    shared_record,
)


def _marker(root, **changes):
    fields = {"mode": "sitl", "status": "complete", "schema": 1, "started_ns": 1, "finished_ns": 2}
    (root / "manifest.json").write_text(json.dumps(fields | changes))


def test_parent_in_a_cli_path_can_only_refer_to_the_actual_record_root(tmp_path):
    child = tmp_path / "outputs"
    child.mkdir()
    assert record_path(child / "..") == tmp_path
    if os.name == "posix":
        link = tmp_path / "alias"
        link.symlink_to(tmp_path)
        with pytest.raises(ValueError, match="链接"):
            record_path(link / "..")


def test_shared_timeline_keeps_record_order_for_joins_and_sorted_metrics(tmp_path, monkeypatch):
    _marker(tmp_path)
    path = tmp_path / "timeline.jsonl"
    payload = b'{"stream":"events","t":2}\n{"stream":"drive","t":3}\n{"stream":"events","t":1}\n'
    path.write_bytes(payload)
    actual = Path.open
    reads = []

    def tracked(source, *args, **kwargs):
        if source == path:
            reads.append(source)
        return actual(source, *args, **kwargs)

    monkeypatch.setattr(Path, "open", tracked)
    with shared_record(tmp_path) as data:
        assert [r["t"] for r in review_streams(tmp_path, ("events", "drive"))] == [2, 3, 1]
        assert sha256(path) == hashlib.sha256(payload).hexdigest()
        assert [r["t"] for r in data.recording().streams["events"]] == [1, 2]
        assert list(review_streams(tmp_path, "drive")) == [{"stream": "drive", "t": 3}]
        assert reads == [path] and current(tmp_path.parent) is None
    assert current(tmp_path) is None


@pytest.mark.parametrize(
    "source", ["manifest.json", "timeline.jsonl", "exposures.jsonl", "media/frames.jsonl"]
)
def test_mutations_invalidate_a_batch_even_with_an_unchanged_mtime(tmp_path, source):
    _marker(tmp_path)
    path = tmp_path / source
    if not path.exists():
        path.parent.mkdir(exist_ok=True)
        path.write_bytes(b'{"stream":"events","t":1}\n')
    before = path.stat()
    with pytest.raises(ValueError, match="已改变"), shared_record(tmp_path):
        if path.suffix == ".jsonl" and path.name != "timeline.jsonl":
            assert indexed(path)[0][0] == 0
        else:
            sha256(path)
        path.write_bytes(path.read_bytes().replace(b"1", b"3"))
        os.utime(path, ns=(before.st_atime_ns, before.st_mtime_ns))
    assert current(tmp_path) is None


def test_ongoing_or_truncated_record_cannot_seed_a_review(tmp_path):
    _marker(tmp_path, status="running", finished_ns=None)
    with pytest.raises(ValueError, match="已结束"), shared_record(tmp_path):
        pytest.fail()
    _marker(tmp_path)
    (tmp_path / "timeline.jsonl").write_bytes(b'{"stream":"events"')
    with shared_record(tmp_path) as data, pytest.raises(ValueError, match="尾行不完整"):
        data.recording()


def test_media_join_without_flight_metrics_skips_journals_and_unrelated_streams(tmp_path, monkeypatch):
    _marker(tmp_path)
    (tmp_path / "timeline.jsonl").write_bytes(
        b'{"stream":"raw","t":1}\n{"stream":"drive","t":3}\n{"stream":"events","t":4}\n'
    )
    monkeypatch.setattr("visual_simulation.journal.read_journals", lambda *_: pytest.fail("journal read"))
    with shared_record(tmp_path, metrics=False) as data:
        assert [r["t"] for r in review_streams(tmp_path, ("events", "drive"))] == [3, 4]
        assert not data.metrics.streams
        with pytest.raises(ValueError, match="飞行指标"):
            data.recording()


@pytest.mark.parametrize("rig", [None, "embedded", "sidecar"])
def test_combined_page_reuses_legacy_frames_only_without_a_rig(tmp_path, monkeypatch, rig):
    from visual_simulation.inspection_review.evidence import timeline

    _marker(tmp_path, experiment={"camera_rig": {"rig_hash": "A"}} if rig == "embedded" else {})
    if rig == "sidecar":
        (tmp_path / "camera_rig.json").write_text("{}")
    path = tmp_path / "timeline.jsonl"
    path.write_bytes(
        b'{"stream":"frames","t":2,"frame":7,"path":"a.jpeg","annotations":{"tags":[1]}}\n'
        b'{"stream":"events","t":2}\n{"stream":"drops","t":3,"frame":9,"reason":"late"}\n'
        b'{"stream":"frames","t":1,"frame":5,"path":"b.jpeg"}\n'
    )
    legacy = rig is None
    expected = timeline(tmp_path, legacy, {})
    with shared_record(tmp_path, metrics=False) as data:
        assert [r["t"] for r in review_streams(tmp_path, ("events", "status", "truth"))] == [2]
        monkeypatch.setattr("visual_simulation.recording.iter_streams", lambda *_: pytest.fail("timeline reopened"))
        actual = timeline(tmp_path, legacy, {})
        assert actual == expected and not data.metrics.streams
        assert all("annotations" not in row for row in data.ordered)
        if legacy:
            assert [r["frame"] for r in actual[2]] == [7, 5] and "annotations" not in actual[2][0]
            assert actual[3] == [{"t": 3, "camera_id": "down", "seq": 9, "reason": "late"}]
            actual[3].append({"reason": "page-only"})
            assert timeline(tmp_path, True, {}) == expected
        else:
            assert [r["stream"] for r in data.ordered] == ["events"]


def test_pinned_original_review_and_replay_share_one_digest_and_decode(tmp_path, monkeypatch):
    import cv2
    import numpy as np

    from visual_simulation.inspection_media.originals import verify_original
    from visual_simulation.inspection_review import evidence

    _marker(tmp_path)
    path = tmp_path / "sample.jpeg"
    assert cv2.imwrite(str(path), np.zeros((12, 18), np.uint8))
    digest = sha256(path)
    row = {"sha256": digest, "path": path.name, "jpeg_bytes": path.stat().st_size}
    spec = {"width": 18, "height": 12}
    cap = evidence.Exposure(0, 0, 1, 1, path.name, None, None, None, None, digest=digest)
    reads = []
    digests = []
    read = cv2.imread
    compute = hashlib.file_digest

    def track_decode(*args):
        reads.append(args[0])
        return read(*args)

    def track_digest(*args):
        digests.append(args[1])
        return compute(*args)

    monkeypatch.setattr(cv2, "imread", track_decode)
    monkeypatch.setattr(hashlib, "file_digest", track_digest)
    with shared_record(tmp_path):
        verify_original(tmp_path, row)
        assert list(evidence.checked_frames([("down", cap, path, spec)], True)) == [("down", cap)]
        assert not cap.error and not evidence._jpeg_error(path, digest, 18, 12)
        verify_original(tmp_path, row)
        assert len(reads) == 1 and len(digests) == (4 if os.name == "nt" else 1)
        with pytest.raises(ValueError, match="摘要"):
            verify_original(tmp_path, dict(row, sha256="0" * 64))
        assert evidence._jpeg_error(path, digest, 12, 18) == "原片解码或尺寸异常"
    # An independent check still reads the actual bytes.
    path.write_bytes(bytes(path.stat().st_size))
    with pytest.raises(ValueError, match="摘要"):
        verify_original(tmp_path, row)


def test_equal_content_in_an_unrelated_descriptor_is_not_an_identity(tmp_path):
    from visual_simulation.review_inputs import shared_digest

    _marker(tmp_path)
    path, other = tmp_path / "a.jpeg", tmp_path / "b.jpeg"
    path.write_bytes(b"same")
    other.write_bytes(path.read_bytes())
    with shared_record(tmp_path), other.open("rb") as stream:
        sha256(path)
        with pytest.raises(ValueError, match="身份"):
            shared_digest(path, stream)
