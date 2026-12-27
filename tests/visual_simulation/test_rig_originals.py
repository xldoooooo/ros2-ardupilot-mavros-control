"""Small local USTAR fixtures. No flight evidence, exchange service or network."""

import hashlib
import io
import json
import os
import stat
import subprocess
import sys
import tarfile
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from visual_simulation.inspection_media import originals, volume_report
from visual_simulation.inspection_media.originals import (
    VerifiedOriginals,
    load_archive,
    process,
    verify_original,
    verify_volumes,
)

# Exercise malformed inputs even where restore is blocked before opening anything.
_ACTION = "restore" if originals._PINNED and os.mkdir in os.supports_dir_fd else "verify"


def _encode(value):
    return (json.dumps(value) + "\n").encode()


def _sha(data):
    return hashlib.sha256(data).hexdigest()


@pytest.fixture
def package(tmp_path):
    """Build a complete catalog with one unarchived exposure and three originals."""
    record = tmp_path / "record"
    record.mkdir()
    tar = tmp_path / "b-images-test-001.tar"
    part = {"name": tar.name, "index": tar.with_suffix(".json").name, "count": 3,
            "first": {"down": 0, "gimbal_left": 4}, "last": {"down": 4, "gimbal_left": 4}}
    manifest = {"mode": "sitl", "rig_hash": "a"*64, "rig_pipeline": {"session_id": "local-test"},
                "scene": {"layout_hash": "b"*64}}
    (record / "manifest.json").write_bytes(_encode(manifest))
    rows, originals = [], []
    for i, (camera, seq) in enumerate((("down", 0), ("gimbal_left", 4), ("down", 4), ("down", 8))):
        path = ("frames" if camera == "down" else "rig_frames/" + camera) + f"/{seq+1:07d}.jpeg"
        ok, payload = cv2.imencode(".jpg", np.full((8, 8, 3), 100 + i, np.uint8))
        assert ok
        data = payload.tobytes()
        originals.append((path, data))
        rows.append({"camera_id": camera, "seq": seq, "path": path, "sha256": _sha(data)})
    log = b"".join(_encode(dict(row, rig_hash=manifest["rig_hash"], session_id="local-test", status="ok",
                                width=8, height=8, frame=i, exposure_ns=i, jpeg_bytes=len(originals[i][1])))
                   for i, row in enumerate(rows))
    (record / "exposures.jsonl").write_bytes(log)
    index = _encode({"version": 1, "files": rows[:3]})
    (record / part["index"]).write_bytes(index)
    part["index_sha256"] = _sha(index)
    note = {"rig_hash": manifest["rig_hash"], "layout_hash": manifest["scene"]["layout_hash"],
            "index_sha256": _sha(index), "exposures_sha256": _sha(log)}
    catalog = {"version": 1, "scope": "synthetic-jpeg", "archives": [part],
               "rig_hash": manifest["rig_hash"], "exposures_sha256": _sha(log)}
    members = [("handoff.json", _encode(note)), (part["index"], index), *originals[:3]]

    def pack(*, suffix=b"", target=tar, descriptor=part, entries=members):
        # Also rebind the outer digest of intentionally malicious fixtures. The
        # parser must enforce the inner identities even with a matching digest.
        with tarfile.open(target, "w:", format=tarfile.USTAR_FORMAT) as writer:
            for key, data in entries:
                info = key if isinstance(key, tarfile.TarInfo) else tarfile.TarInfo(key)
                info.size = len(data)
                writer.addfile(info, io.BytesIO(data))
        if suffix:
            with target.open("ab") as stream:
                stream.write(suffix)
        descriptor.update(sha256=_sha(target.read_bytes()), bytes=target.stat().st_size)
        (record / "original-archive.json").write_bytes(_encode(catalog))

    pack()
    return record, tar, catalog, members, pack


def _seal(part, members, prefix):
    """Bind both the descriptor and its TAR note to the same complete lines."""
    note = json.loads(members[0][1])
    note.pop("exposures_sha256")
    fields = {"exposures_prefix_bytes": len(prefix), "exposures_prefix_sha256": _sha(prefix)}
    part.update(fields)
    members[0] = "handoff.json", _encode({**note, **fields})


def _second_volume(package, seal_second=False):
    record, tar, catalog, members, pack = package
    log = record / "exposures.jsonl"
    lines = log.read_bytes().splitlines(keepends=True)
    note = json.loads(members[0][1])
    _seal(catalog["archives"][0], members, b"".join(lines[:3]))
    pack()
    # The fourth exposure belongs to a later package, outside the first prefix.
    row = json.loads(lines[3])
    file = {k: row[k] for k in ("path", "sha256", "camera_id", "seq")}
    data = cv2.imencode(".jpg", np.full((8, 8, 3), 103, np.uint8))[1].tobytes()
    index = _encode({"version": 1, "files": [file]})
    other = tar.with_name("b-images-test-002.tar")
    part = {"name": other.name, "index": other.with_suffix(".json").name, "index_sha256": _sha(index),
            "count": 1, "first": {"down": 8}, "last": {"down": 8}}
    catalog["archives"].append(part)
    (record / part["index"]).write_bytes(index)
    note["index_sha256"] = _sha(index)
    entries = [("handoff.json", _encode(note)), (part["index"], index), (row["path"], data)]
    if seal_second:
        _seal(part, entries, b"".join(lines))
    pack(target=other, descriptor=part, entries=entries)
    return other, row, len(data)


@pytest.mark.parametrize("seal_second", [False, True])
def test_mixed_archive_binds_complete_log_and_sealed_parts(package, seal_second, monkeypatch):
    record, tar, *_ = package
    log = record / "exposures.jsonl"
    other, row, _ = _second_volume(package, seal_second)
    reads = []
    read = originals._read

    def counted(path):
        if path == log:
            reads.append(path)
        return read(path)

    monkeypatch.setattr(originals, "_read", counted)
    result = process(_ACTION, record, tar)
    assert result["restored" if _ACTION == "restore" else "verified"] == 3
    assert reads == [log]
    assert process("verify", record, other)["verified"] == 1
    assert reads == [log, log]
    # Changing only the suffix must still invalidate the catalog as a whole.
    log.write_bytes(log.read_bytes() + _encode(dict(row, seq=9, path="frames/0000010.jpeg")))
    with pytest.raises(ValueError, match="曝光日志摘要"):
        load_archive(record)


def test_verified_originals_release_each_volume_before_requesting_the_next(package, monkeypatch):
    record, first, _, members, _ = package
    second, row, size = _second_volume(package)
    read, opened = originals._read, {}

    def track(path):
        opened[path] = read(path)
        return opened[path]

    def volumes():
        assert opened[record / "exposures.jsonl"].closed
        for path in (first, second):
            yield path
            assert opened[path].closed
            path.rename(path.with_suffix(".detached"))

    monkeypatch.setattr(originals, "_read", track)
    verified = verify_volumes(record, volumes())
    assert isinstance(verified, VerifiedOriginals) and verified.record == record.resolve()
    name, data = members[2]
    assert verified.require(record, name, "down", 0, _sha(data), len(data)) == first.name
    assert verified.require(record, row["path"], "down", 8, row["sha256"], size) == second.name
    with pytest.raises(AttributeError):
        verified.record = record.parent
    with pytest.raises(TypeError):
        verified.catalog.files[name] = None
    with pytest.raises(TypeError):
        verified.catalog.archives[0]["first"]["down"] = 12
    assert not (record / "frames").exists()


@pytest.mark.parametrize("order", [(), (0,), (1, 0), (0, 0), (0, 1, 0)])
def test_verify_volumes_requires_exact_catalog_order(package, order):
    record, first, *_ = package
    volumes = first, _second_volume(package)[0]
    with pytest.raises(ValueError):
        verify_volumes(record, (volumes[i] for i in order))


@pytest.mark.parametrize("name", ["D:photo.jpeg", r"\photo.jpeg", "photo.jpeg:alt", "frames/../photo.jpeg"])
def test_original_rejects_windows_aliases(tmp_path, name):
    with pytest.raises(ValueError, match="原片路径"):
        verify_original(tmp_path, {"path": name, "sha256": "0" * 64, "jpeg_bytes": 1})


@pytest.mark.parametrize("fault", ["none", "removed", "different_handle", "parent_changed", "junction", "reparse"])
def test_portable_read_requires_stable_local_files(package, monkeypatch, fault):
    """Exercise the non-dir_fd reader even on Linux without needing junction privileges."""
    monkeypatch.setattr(originals, "_PINNED", False)
    record, volume, _, members, _ = package
    proof = verify_volumes(record, [volume])
    name, data = members[2]
    row = {"path": name, "camera_id": "down", "seq": 0, "sha256": _sha(data), "jpeg_bytes": len(data)}
    with pytest.raises(ValueError, match="Linux"):
        process("restore", record, volume)
    image = record / name
    assert not image.parent.exists()
    assert verify_original(record, row, proof) == volume.name
    image.parent.mkdir()
    image.write_bytes(data)
    other = record / "copy.jpeg"
    other.write_bytes(data)
    lstat, read = Path.lstat, Path.open
    opened = []

    def inspect(path):
        info = lstat(path)
        if (fault == "junction" and path == image.parent) or (fault == "reparse" and path == image):
            return SimpleNamespace(st_mode=info.st_mode, st_ino=info.st_ino, st_dev=info.st_dev,
                                   st_file_attributes=stat.FILE_ATTRIBUTE_REPARSE_POINT)
        if fault == "parent_changed" and opened and path == image.parent:
            return lstat(record)
        return info

    def intercept(path, *args, **kwargs):
        assert path == image
        if fault == "removed":
            image.unlink()
        stream = read(other if fault == "different_handle" else image, *args, **kwargs)
        opened.append(stream)
        return stream

    monkeypatch.setattr(Path, "lstat", inspect)
    monkeypatch.setattr(Path, "open", intercept)
    if fault == "none":
        assert verify_original(record, row, proof) is None
    else:
        with pytest.raises(ValueError, match="重解析点|路径发生变化"):
            verify_original(record, row, proof)
    assert all(stream.closed for stream in opened)


def test_movie_source_uses_verified_directory_only_for_non_event_frames(package):
    from visual_simulation.camera_rig import ExposureClock, cameras
    from visual_simulation.inspection_media.rig_review import _frames

    record, first, _, members, _ = package
    _second_volume(package, seal_second=True)
    proof = verify_volumes(record, first.parent)
    path, data = members[2]
    clock = ExposureClock(cameras("04"))
    camera = {**cameras("04")["down"], "width": 8, "height": 8}
    row = dict(path=path, camera_id="down", seq=0, width=8, height=8, sha256=_sha(data),
               jpeg_bytes=len(data), rig_hash=proof.catalog.rig_hash, session_id="local-test",
               pts_ms=0, exposure_ns=0, frame=4, sample_ns=9, t=0, source_s=0., source_ns=0, sample_delta_ns=0)
    index = record / "movie.jsonl"
    index.write_bytes(_encode(row))
    summary = dict(rig_hash=row["rig_hash"], per_camera={"down": dict(missing=0, first_seq=0, last_seq=0)})
    args = record, "down", camera, index, summary, clock
    assert _frames(*args, {}, {}, None, None, proof) == ([0], "local-test")
    with pytest.raises(FileNotFoundError):
        _frames(*args, {("down", 0): row}, {}, None, None, proof)
    (record / path).parent.mkdir()
    (record / path).write_bytes(bytes(len(data)))
    with pytest.raises(ValueError, match="摘要"):
        _frames(*args, {}, {}, None, None, proof)


def test_verified_originals_bind_every_argument_and_never_read_cached_results(package):
    record, first, _, members, _ = package
    verified = verify_volumes(record, [first])
    name, data = members[2]
    args = [record, name, "down", 0, _sha(data), len(data)]
    for index, wrong in ((0, record.parent), (1, Path(name)), (1, "./" + name), (2, "gimbal_left"),
                         (3, 1), (3, False), (4, "f"*64), (5, len(data)-1), (5, float(len(data)))):
        with pytest.raises(ValueError):
            verified.require(*args[:index], wrong, *args[index+1:])
    # A genuine but unarchived log row has no proof of its JPEG bytes.
    other = json.loads((record / "exposures.jsonl").read_bytes().splitlines()[-1])
    with pytest.raises(ValueError):
        verified.require(record, other["path"], "down", 8, other["sha256"], len(data))
    first.write_bytes(first.read_bytes().replace(data, bytes(len(data)), 1))
    with pytest.raises(ValueError, match="原片摘要"):
        verify_volumes(record, [first])


@pytest.mark.parametrize("fault", ["missing_length", "missing_sha", "zero", "boolean", "float", "bad_sha",
                                   "mid_line", "past_eof", "missing_newline", "later_image", "wrong_camera", "wrong_seq"])
def test_prefix_requires_exact_line_digest_and_all_its_images(package, fault):
    record, _, catalog, members, pack = package
    log = record / "exposures.jsonl"
    lines = log.read_bytes().splitlines(keepends=True)
    if fault == "missing_newline":
        lines[-1] = lines[-1].rstrip(b"\n")
    if fault in ("wrong_camera", "wrong_seq"):
        row = json.loads(lines[0])
        if fault == "wrong_camera":
            row["camera_id"] = "other"
        else:
            row["seq"] = 3
        lines[0] = _encode(row)
    content = b"".join(lines)
    log.write_bytes(content)
    catalog["exposures_sha256"] = _sha(content)
    part = catalog["archives"][0]
    prefix = {"mid_line": content[:-2], "later_image": b"".join(lines[:2])}.get(fault, content)
    _seal(part, members, prefix)
    if fault == "missing_length":
        del part["exposures_prefix_bytes"]
    elif fault == "missing_sha":
        del part["exposures_prefix_sha256"]
    elif fault == "bad_sha":
        part["exposures_prefix_sha256"] = "0"*64
    elif fault in ("zero", "boolean", "float", "past_eof"):
        part["exposures_prefix_bytes"] = {"zero": 0, "boolean": True, "float": float(len(content)),
                                          "past_eof": len(content) + 1}[fault]
    pack()
    with pytest.raises(ValueError):
        load_archive(record)


@pytest.mark.parametrize("fault", ["both", "full_only", "bad_length", "bad_digest", "missing_sha",
                                   "full_plus_prefix", "full_plus_null"])
def test_handoff_uses_only_its_declared_exposure_binding(package, fault):
    record, tar, catalog, members, pack = package
    log = (record / "exposures.jsonl").read_bytes()
    if not fault.startswith("full_plus"):
        _seal(catalog["archives"][0], members, log)
    note = json.loads(members[0][1])
    if fault in ("both", "full_only"):
        note["exposures_sha256"] = _sha(log)
        if fault == "full_only":
            del note["exposures_prefix_bytes"], note["exposures_prefix_sha256"]
    elif fault == "bad_length":
        note["exposures_prefix_bytes"] += 1
    elif fault == "bad_digest":
        note["exposures_prefix_sha256"] = "0"*64
    elif fault == "missing_sha":
        del note["exposures_prefix_sha256"]
    elif fault == "full_plus_prefix":
        note.update(exposures_prefix_bytes=len(log), exposures_prefix_sha256=_sha(log))
    else:
        note["exposures_prefix_bytes"] = None
    members[0] = "handoff.json", _encode(note)
    pack()
    with pytest.raises(ValueError):
        process(_ACTION, record, tar)
    assert not (record / "frames").exists()


def test_cli_verify_restore_and_idempotence(package):
    record, tar, _, members, _ = package
    doc = load_archive(record)
    assert set(doc.files) == {name for name, _ in members[2:]}
    assert doc.files["rig_frames/gimbal_left/0000005.jpeg"].archive == tar.name
    command = [sys.executable, "-m", "visual_simulation.inspection_media.originals"]
    for action in ("verify", "restore"):
        result = subprocess.run([*command, action, str(record), str(tar), "--camera", "gimbal_left", "--seq", "4"],
                                check=False, capture_output=True, text=True)
        if action == "restore" and _ACTION == "verify":
            assert result.returncode and "Linux" in result.stderr
            assert not (record / "rig_frames").exists()
            return
        result.check_returncode()
        row = json.loads(result.stdout)
        assert row["verified"] == 3 and row["selected"] == 1
        assert row["restored"] == int(action == "restore")
        if action == "verify":
            assert not (record / "rig_frames").exists()
    assert not (record / "frames").exists()
    image = record / members[3][0]
    assert image.read_bytes() == members[3][1]
    initial = image.stat().st_mtime_ns
    assert process("restore", record, tar, seq=4)["skipped"] == 1
    assert process("restore", record, tar)["restored"] == 1
    assert process("restore", record, tar)["skipped"] == 3
    assert image.stat().st_mtime_ns == initial
    assert all((record / name).read_bytes() == data for name, data in members[2:])
    with pytest.raises(ValueError, match="没有匹配"):
        process("restore", record, tar, seq=8)


@pytest.mark.skipif(_ACTION == "verify", reason="恢复写入需要 POSIX 目录文件描述符")
def test_conflict_and_symlinks_never_overwrite_or_redirect(package, tmp_path):
    record, tar, _, members, _ = package
    conflict = record / members[-1][0]
    conflict.parent.mkdir()
    conflict.write_bytes(b"unrelated")
    with pytest.raises(ValueError, match="同名"):
        process("restore", record, tar)
    assert conflict.read_bytes() == b"unrelated"
    assert not (record / members[2][0]).exists()
    (record / "rig_frames").symlink_to(tmp_path, target_is_directory=True)
    with pytest.raises(OSError):
        process("restore", record, tar, camera="gimbal_left")
    assert not (tmp_path / "gimbal_left").exists()
    (record / members[2][0]).symlink_to(conflict)
    with pytest.raises(OSError):
        process("restore", record, tar, seq=0)
    link = record / tar.name
    link.symlink_to(tar)
    with pytest.raises(OSError):
        process("verify", record, link)


@pytest.mark.parametrize("attack", ["relative", "absolute", "duplicate", "symbolic", "hardlink",
                                    "fifo", "pax", "trailing", "missing", "jpeg", "index", "handoff"])
def test_unsafe_or_tampered_member_rejected_before_any_restore(package, attack):
    record, tar, _, members, pack = package
    name, data = members[-1]
    types = {"symbolic": tarfile.SYMTYPE, "hardlink": tarfile.LNKTYPE, "fifo": tarfile.FIFOTYPE,
             "pax": tarfile.XHDTYPE}
    if attack in types:
        info = tarfile.TarInfo(name)
        info.type, info.linkname = types[attack], members[2][0]
        members[-1] = info, data
    elif attack in ("relative", "absolute"):
        members[-1] = ("../" if attack == "relative" else "/") + name, data
    elif attack == "duplicate":
        members.append(members[-1])
    elif attack == "missing":
        members.pop()
    elif attack == "jpeg":
        members[-1] = name, members[2][1]
    elif attack == "index":
        members[1] = members[1][0], b"{}"
    elif attack == "handoff":
        members[0] = "handoff.json", _encode(dict(json.loads(members[0][1]), rig_hash="f"*64))
    pack(suffix=b"x"*512 if attack == "trailing" else b"")
    with pytest.raises(ValueError):
        process(_ACTION, record, tar, camera="down", seq=0)
    assert not (record / "frames").exists()


@pytest.mark.parametrize("attack", ["outer_hash", "index_hash", "duplicate", "path", "session", "seq", "scope"])
def test_local_identity_and_catalog_validation(package, attack):
    record, tar, catalog, _, _ = package
    part = catalog["archives"][0]
    index = record / part["index"]
    if attack == "outer_hash":
        part["sha256"] = "f"*64
    elif attack == "index_hash":
        part["index_sha256"] = "f"*64
    elif attack == "duplicate":
        other = dict(part, name="b-images-another.tar", index="b-images-another.json")
        (record / other["index"]).write_bytes(index.read_bytes())
        catalog["archives"].append(other)
    elif attack == "path":
        index.write_bytes(index.read_bytes().replace(b"frames/0000001", b"frames/../frames/0000001"))
        part["index_sha256"] = _sha(index.read_bytes())
    elif attack == "session":
        log = record / "exposures.jsonl"
        log.write_bytes(log.read_bytes().replace(b"local-test", b"stale"))
        catalog["exposures_sha256"] = _sha(log.read_bytes())
    elif attack == "seq":
        part["first"]["down"] = 1
    else:
        catalog["scope"] = "unknown"
    (record / "original-archive.json").write_bytes(_encode(catalog))
    with pytest.raises(ValueError):
        process(_ACTION, record, tar)
    assert not (record / "frames").exists()


@pytest.fixture
def delivery(package):
    """Two volumes, one local-only JPEG, one retained checkpoint and a failed exposure."""
    record, first, catalog, members, _ = package
    manifest = json.loads((record / "manifest.json").read_bytes())
    cameras = [
        {"camera_id": "down", "role": "navigation", "width": 8, "height": 8},
        {"camera_id": "gimbal_left", "role": "inspection", "width": 8, "height": 8},
    ]
    stats = {
        "down": {"expected": 5, "delivered": 4, "decoded": 4, "missing": 1},
        "gimbal_left": {"expected": 1, "delivered": 1, "decoded": 1, "missing": 0},
    }
    identity = {"run_id": "test-run", "session_id": "local-test", "plan_hash": "c" * 64}
    manifest["scene"]["inspection_plan"] = {"plan_hash": identity["plan_hash"]}
    manifest.update(
        run_id=identity["run_id"],
        status="failed",
        finished_ns=9,
        inspection={},
        experiment={"camera_rig": {"rig_hash": manifest["rig_hash"], "resolved": cameras}},
        rig_capture={"session_id": identity["session_id"], "cameras": stats},
    )
    (record / "manifest.json").write_bytes(_encode(manifest))
    log = record / "exposures.jsonl"
    photo = json.loads(log.read_bytes().splitlines()[0])
    data = cv2.imencode(".jpg", np.zeros((8, 8), np.uint8))[1].tobytes()
    local = dict(
        photo,
        seq=9,
        frame=4,
        exposure_ns=4,
        path="frames/0000010.jpeg",
        sha256=_sha(data),
        jpeg_bytes=len(data),
    )
    drop = dict(local, seq=10, frame=5, exposure_ns=5, status="drop", path=None, sha256=None, jpeg_bytes=0)
    with log.open("ab") as stream:
        stream.write(_encode(local) + _encode(drop))
    catalog["exposures_sha256"] = _sha(log.read_bytes())
    note = dict(json.loads(members[0][1]), **identity, exposures_sha256=catalog["exposures_sha256"])
    members[0] = "handoff.json", _encode(note)
    second, _, _ = _second_volume(package)
    (record / "frames").mkdir()
    (record / photo["path"]).write_bytes(members[2][1])
    (record / local["path"]).write_bytes(data)
    (record / "media").mkdir()
    (record / "media/events.jsonl").write_bytes(_encode({"images": {"down": photo}}))
    return record, first, second, record / local["path"]


def _pin(path, document):
    payload = _encode(document)
    path.write_bytes(payload)
    return path, _sha(payload)


def test_receiver_matches_local_proof_and_preserves_drops(delivery, monkeypatch):
    record, first, second, _ = delivery
    expected = verify_volumes(record, first.parent)
    read, decode = originals._read, cv2.imdecode
    opened, decoded = [], []

    def track(path):
        opened.append(path)
        return read(path)

    def decode_once(data, flags):
        decoded.append(_sha(data))
        return decode(data, flags)

    monkeypatch.setattr(originals, "_read", track)
    monkeypatch.setattr(cv2, "imdecode", decode_once)
    report = volume_report.inspect(volume_report.request(record), first.parent)
    assert sorted(decoded) == sorted(item.sha256 for item in expected.catalog.files.values())
    assert [part["decoded"] for part in report["archives"]] == [{"down": 2, "gimbal_left": 1}, {"down": 1}]
    assert record / "exposures.jsonl" not in opened
    verified, counts = volume_report.verify(record, *_pin(first.parent / "report.json", report))
    assert opened.count(first) == opened.count(second) == opened.count(record / "exposures.jsonl") == 1
    assert isinstance(verified, VerifiedOriginals) and verified == expected
    assert counts["verified_ok"] == 5 and counts["archived"] == {"down": 3, "gimbal_left": 1}
    assert counts["local"] == {"down": 2} and counts["both"] == counts["local_photos"] == {"down": 1}
    assert counts["drops"] == {"down": 1} and counts["other_status"] == {"drop": 1}


@pytest.mark.parametrize(
    "fault", ["schema", "verifier", "swap", "missing", "fake", "images", "digest", "local", "photo"]
)
def test_report_cannot_replace_evidence(delivery, fault):
    record, first, _, local = delivery
    report = volume_report.inspect(volume_report.request(record), first.parent)
    path = first.parent / "report.json"
    if fault == "schema":
        report["schema"] += 1
    elif fault == "verifier":
        report["verifier"] = "f" * 64
    elif fault == "swap":
        report["archives"].reverse()
    elif fault == "missing":
        report["archives"].pop()
    elif fault == "fake":
        report["archives"] = [{"name": part["name"], "success": True} for part in report["archives"]]
    elif fault == "images":
        report["archives"][0]["images_sha256"] = "0" * 64
    elif fault == "local":
        jpeg = bytearray(local.read_bytes())
        jpeg[8] ^= 1
        local.write_bytes(jpeg)
    elif fault == "photo":
        (record / "frames/0000001.jpeg").unlink()
    _, digest = _pin(path, report)
    if fault == "digest":
        path.write_bytes(path.read_bytes() + b" ")
    with pytest.raises(FileNotFoundError if fault == "photo" else ValueError):
        volume_report.verify(record, path, digest)


@pytest.mark.parametrize("key", ["run_id", "session_id"])
def test_receiver_checks_handoff_and_report_identity(delivery, key):
    record, first, *_ = delivery
    job = volume_report.request(record)
    report = volume_report.inspect(job, first.parent)
    report["identity"][key] = "other"
    with pytest.raises(ValueError, match="请求"):
        volume_report.verify(record, *_pin(first.parent / "report.json", report))
    job["identity"][key] = "other"
    with pytest.raises(ValueError, match="交接"):
        volume_report.inspect(job, first.parent)


@pytest.mark.parametrize("fault", ["sha", "decode", "shape"])
def test_receiver_checks_jpeg_even_with_rebound_digests(delivery, package, fault):
    record, first, *_ = delivery
    _, _, catalog, members, pack = package
    name, _ = members[-1]
    jpeg = cv2.imencode(".jpg", np.zeros((9, 8), np.uint8))[1].tobytes()
    if fault == "decode":
        jpeg = b"\xff\xd8invalid\xff\xd9"
    members[-1] = name, jpeg
    if fault != "sha":
        index = json.loads(members[1][1])
        index["files"][-1]["sha256"] = _sha(jpeg)
        members[1] = members[1][0], _encode(index)
        digest = catalog["archives"][0]["index_sha256"] = _sha(members[1][1])
        members[0] = "handoff.json", _encode(dict(json.loads(members[0][1]), index_sha256=digest))
    pack()
    with pytest.raises(ValueError, match="原片摘要" if fault == "sha" else "解码或尺寸"):
        volume_report.inspect(volume_report.request(record), first.parent)


def test_receiver_resumes_only_unchanged_volumes(delivery, package, monkeypatch):
    record, first, _, local = delivery
    _, _, catalog, members, pack = package
    # Seal the remaining local JPEG so the same transfer can stop twice before completion.
    log = (record / "exposures.jsonl").read_bytes()
    row = json.loads(log.splitlines()[-2])
    index = _encode({"version": 1, "files": [row]})
    binding = {
        "index_sha256": _sha(index),
        "exposures_prefix_bytes": len(log),
        "exposures_prefix_sha256": _sha(log),
    }
    third = first.with_name("b-images-test-003.tar")
    bounds = {row["camera_id"]: row["seq"]}
    part = dict(name=third.name, index=third.with_suffix(".json").name,
                count=1, first=bounds, last=bounds, **binding)
    catalog["archives"].append(part)
    (record / part["index"]).write_bytes(index)
    note = _encode(json.loads(members[0][1]) | binding)
    entries = [("handoff.json", note), (part["index"], index), (row["path"], local.read_bytes())]
    pack(target=third, descriptor=part, entries=entries)
    job = volume_report.request(record)
    saved = []

    def interrupt(state):
        saved.append(state)
        raise InterruptedError

    with pytest.raises(InterruptedError):
        volume_report.inspect(job, first.parent, progress=interrupt)
    (original,) = saved[-1]["archives"]
    previous = _pin(first.parent / "partial.json", saved[-1])
    with pytest.raises(InterruptedError):
        volume_report.inspect(job, first.parent, previous=previous, progress=interrupt)
    assert len(saved[-1]["archives"]) == 2 and original in saved[-1]["archives"]
    previous = _pin(first.parent / "next.json", saved[-1])
    read, opened = originals._read, []

    def track(path):
        if path.suffix == ".tar":
            opened.append(path.name)
        return read(path)

    monkeypatch.setattr(originals, "_read", track)
    resumed = volume_report.inspect(job, first.parent, previous=previous)
    assert len(opened) == len(set(opened)) == 3
    assert opened[0] not in {row["name"] for row in saved[-1]["archives"]}
    assert resumed["measurements"]["reused"] == 2
    volume_report.verify(record, *_pin(first.parent / "report.json", resumed))
    checked = first.parent / original["name"]
    checked.write_bytes(checked.read_bytes()[:-1] + b"X")
    progress = []
    with pytest.raises(ValueError, match="续验"):
        volume_report.inspect(job, first.parent, previous=previous, progress=progress.append)
    assert not progress  # All rows are known, but an old volume failed its boundary hash.


def test_receiver_binds_local_checkpoint_list_and_shares_only_immutable_inputs(delivery):
    from visual_simulation.review_inputs import indexed, shared_record

    record, first, _, local = delivery
    event = record / "media/events.jsonl"
    row = json.loads((record / "exposures.jsonl").read_bytes().splitlines()[-2])
    event.write_bytes(_encode({"images": {"down": row}}))
    job = volume_report.request(record)
    peer = volume_report.inspect(job, first.parent)
    pin = _pin(first.parent / "report.json", peer)
    with shared_record(record) as inputs:
        events = indexed(event)
        proof, counts = volume_report.verify(record, *pin)
        assert events is indexed(event) and inputs.digests[event] == job["events_sha256"][0]
        assert inputs.jpeg_shapes[row["sha256"]] == (row["width"], row["height"])
        assert inputs.digests[record / row["path"]] == row["sha256"]
        assert counts["local_photos"] == {"down": 1} and proof.has_local(record, row)
        log = record / "exposures.jsonl"
        assert indexed(log) is indexed(log) and indexed(log)[-2][1] == row
        current = load_archive(record)
        name = next(iter(current.files))
        del current.files[name]
        assert name in proof.catalog.files
        with pytest.raises(ValueError, match="归档索引"):
            proof.check_catalog(current)
    with pytest.raises(ValueError, match=r"已改变.*events\.jsonl"), shared_record(record):
        volume_report.verify(record, *pin)
        event.write_bytes(b"")
    event.write_bytes(b'{"images":{},"images":{}}\n')
    with pytest.raises(ValueError, match="重复字段"), shared_record(record):
        indexed(event)
    event.write_bytes(b"")
    local.unlink()
    with pytest.raises(ValueError, match="请求"):
        volume_report.verify(record, *pin)


def test_receiver_keeps_unreported_abort_photo_and_rejects_a_cleared_log(delivery, package):
    record, first, *_ = delivery
    _, _, _, members, _ = package
    image = json.loads((record / "exposures.jsonl").read_bytes().splitlines()[1])
    photo = record / image["path"]
    photo.parent.mkdir(parents=True)
    photo.write_bytes(members[3][1])
    events = record / "media/events.jsonl"
    events.write_bytes(_encode({"point_no": 7, "images": {"gimbal_left": image}}))
    marker = record / "manifest.json"
    manifest = json.loads(marker.read_bytes())
    manifest["inspection"] = {
        "terminal": "0D",
        "scenario": "normal",
        "rejected_transfer_only": False,
        "photos": 0,
        "point_nos": [],
        "primary_camera": "gimbal_left",
        "photos_by_camera": {"gimbal_left": 1},
    }
    marker.write_bytes(_encode(manifest))
    report = volume_report.inspect(volume_report.request(record), first.parent)
    pin = _pin(first.parent / "report.json", report)
    _, counts = volume_report.verify(record, *pin)
    assert counts["local_photos"] == {"gimbal_left": 1}
    photo.unlink()
    with pytest.raises(FileNotFoundError):
        volume_report.verify(record, *pin)
    photo.write_bytes(members[3][1])
    events.write_bytes(b" " + events.read_bytes())
    with pytest.raises(ValueError, match="请求"):
        volume_report.verify(record, *pin)
    events.write_bytes(b"")
    with pytest.raises(ValueError, match="抓拍数量"):
        volume_report.request(record)
    manifest["inspection"]["photos_by_camera"]["gimbal_left"] = 0
    marker.write_bytes(_encode(manifest))
    assert volume_report.request(record)["events_sha256"] == [_sha(b"")]


@pytest.mark.parametrize(
    "terminal, scenario, rejected, sent, right, valid",
    [
        ("08", "normal", False, ["3", "7"], 2, True),
        ("08", "normal", False, ["3"], 2, False),
        ("0D", "normal", False, ["7"], 2, True),
        ("0D", "normal", False, ["7", "3"], 2, False),
        ("0D", "normal", False, ["8"], 2, False),
        ("0D", "failed_video", True, ["3"], 2, False),
        ("0D", "failed_video", True, ["3", "7"], 3, False),
        ("0D", "failed_photo", True, ["3", "7"], 3, True),
        ("0D", "failed_photo", True, ["3"], 3, False),
        ("0D", "failed_photo", True, ["3", "7"], 4, False),
        ("0D", "failed_photo", False, ["3", "7"], 3, False),
    ],
)
def test_receiver_photo_receipts_by_terminal(terminal, scenario, rejected, sent, right, valid):
    summary = {
        "terminal": terminal,
        "scenario": scenario,
        "rejected_transfer_only": rejected,
        "photos": len(sent),
        "point_nos": sent,
        "primary_camera": "gimbal_left",
        "photos_by_camera": {"gimbal_left": 2, "gimbal_right": right},
    }
    observed = {"down": 2, "gimbal_left": 2, "gimbal_right": 2}
    if valid:
        volume_report._check_photo_counts(summary, ["3", "7"], observed, 1)
    else:
        with pytest.raises(ValueError, match="抓拍数量"):
            volume_report._check_photo_counts(summary, ["3", "7"], observed, 1)


def test_receiver_keeps_last_announced_checkpoint_on_broken_pipe(tmp_path, monkeypatch):
    args = SimpleNamespace(folder=tmp_path, jobs=1, resume=None, output=tmp_path / "result.json")
    job = {"archives": ["a", "b", "c"]}
    sent = []

    def inspect(job, folder, *, progress, **kwargs):
        progress({"archives": job["archives"][:1]})
        progress({"archives": job["archives"][:2]})

    def announce(*parts, flush):
        if len(parts) == 3:
            if sent:
                raise BrokenPipeError
            sent.append(parts)

    monkeypatch.setattr(volume_report, "inspect", inspect)
    monkeypatch.setattr(volume_report, "print", announce, raising=False)
    with pytest.raises(BrokenPipeError):
        volume_report._inspect_to_file(job, args)
    ((digest, name, count),) = sent
    (checkpoint,) = tmp_path.glob(f"result-*/{name}")
    assert count == 1 and _sha(checkpoint.read_bytes()) == digest
    assert not args.output.exists()


def test_receiver_cli_issues_an_independently_pinned_report(delivery, monkeypatch):
    record, first, *_ = delivery
    job = volume_report.request(record)
    request, digest = _pin(first.parent / "job.json", job)
    path = first.parent / "proof.json"
    argv = ["volume_report", "inspect", str(request), str(first.parent), str(path), "--sha256", digest]
    monkeypatch.setattr(sys, "argv", argv)
    volume_report.main()
    assert volume_report.verify(record, path, _sha(path.read_bytes()))[1]["verified_ok"] == 5
    assert not list(first.parent.glob("proof-*"))
    with pytest.raises(SystemExit):
        volume_report.main()
