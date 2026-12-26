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

from visual_simulation.inspection_media import originals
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
    log = b"".join(_encode(dict(row, rig_hash=manifest["rig_hash"], session_id="local-test", status="ok"))
                   for row in rows)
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
