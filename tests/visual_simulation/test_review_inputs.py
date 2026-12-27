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
