"""Small local USTAR fixtures. No flight evidence, exchange service or network."""

import hashlib
import io
import json
import subprocess
import sys
import tarfile

import cv2
import numpy as np
import pytest

from visual_simulation.inspection_media.originals import load_archive, process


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

    def pack(*, suffix=b""):
        # Also rebind the outer digest of intentionally malicious fixtures. The
        # parser must enforce the inner identities even with a matching digest.
        with tarfile.open(tar, "w:", format=tarfile.USTAR_FORMAT) as writer:
            for key, data in members:
                info = key if isinstance(key, tarfile.TarInfo) else tarfile.TarInfo(key)
                info.size = len(data)
                writer.addfile(info, io.BytesIO(data))
        if suffix:
            with tar.open("ab") as stream:
                stream.write(suffix)
        part.update(sha256=_sha(tar.read_bytes()), bytes=tar.stat().st_size)
        (record / "original-archive.json").write_bytes(_encode(catalog))

    pack()
    return record, tar, catalog, members, pack


def test_cli_verify_restore_and_idempotence(package):
    record, tar, _, members, _ = package
    doc = load_archive(record)
    assert set(doc.files) == {name for name, _ in members[2:]}
    assert doc.files["rig_frames/gimbal_left/0000005.jpeg"].archive == tar.name
    command = [sys.executable, "-m", "visual_simulation.inspection_media.originals"]
    for action in ("verify", "restore"):
        result = subprocess.run([*command, action, str(record), str(tar), "--camera", "gimbal_left", "--seq", "4"],
                                check=True, capture_output=True, text=True)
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
        process("restore", record, tar, camera="down", seq=0)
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
        process("restore", record, tar)
    assert not (record / "frames").exists()
