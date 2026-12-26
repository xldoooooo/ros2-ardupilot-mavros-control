"""Exercise the portable Windows site archive without starting an Unreal process."""

import hashlib
import json
import os

import pytest

from visual_simulation.ue.StrawberrySim.Source import site_data


def _write(path, obj):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(obj) + "\n", encoding="utf-8")


def _read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def _sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _record(folder, volumes=1, *, summary=True):
    scene = _read(folder / "scene.json")
    identity = dict(scene=scene["farm"], layout_id=scene["layout_id"], layout_revision=scene["revision"],
                    layout_hash=scene["layout_hash"], session_id="recorded", rig_hash="c" * 64, source="replay")
    report = dict(identity, schema_version=1, state_count=4 * volumes, volumes=[], sha256={},
                  layout_digests={k: scene[k] for k in ("layout_hash", "binding_hash")})
    for i in range(volumes):
        stem = "replay" if not i else f"replay-{i+1:03d}"
        lines = []
        # Two exposures consume the same sparse snapshot. Empty spans are valid too.
        for local, (offset, count) in enumerate(((0, 1), (0, 1), (20, 1), (40, 0))):
            index = 4 * i + local
            row = dict(identity, frame=local, t=10 + index / 4, offset_bytes=offset, count=count)
            if summary:
                row["global_frame"] = index
            lines.append(row)
        header = folder / f"{stem}.jsonl"
        payload = folder / f"{stem}.bin"
        header.write_bytes(b"".join((json.dumps(r) + "\n").encode() for r in lines))
        payload.write_bytes(bytes([i]) * 40)
        report["volumes"].append(dict(stem=stem, frames=4, global_start=4*i, start_t=lines[0]["t"],
                                      end_t=lines[-1]["t"], bin_bytes=40))
        report["sha256"].update({header.name: _sha(header), payload.name: _sha(payload)})
    if summary:
        report["sha256"]["frames.jsonl"] = "f" * 64
        _write(folder / "summary.json", report)
    return report


@pytest.fixture
def data(tmp_path):
    root = tmp_path / "input"
    _write(root / "site/scene.json", {"library": "site-art-v1"})
    for name in ("geometry.bin", "marks.bin", "slab-fine.png", "slab-relief.png"):
        (root / "site" / name).write_bytes(b"mesh")
    for key in site_data.RIGS:
        _write(root / "rigs" / key / "camera_rig.json", {"aircraft_id": key[:2]})
    for key in site_data.LAYOUTS:
        layout = dict(farm="jiande" if key == "jiande" else "fuyang", layout_id=key, revision=1,
                      generator_version="farm-layout-v1", presentation={"density": .5})
        _write(root / "layouts" / f"{key}.json", layout)
    for key in ("fuyang", "jiande", "two", "three-clean", "three-occluded", "three-04"):
        template = "three-clean" if key == "three-04" else key
        layout = _read(root / "layouts" / f"{template}.json")
        layout["presentation"]["density"] = .8
        folder = root / "fields" / key
        _write(folder / "layout.json", layout)
        organs = folder / "organs.bin"
        organs.write_bytes(bytes(88))
        _write(folder / "scene.json", dict(layout, layout_hash="a" * 64, binding_hash="b" * 64,
                                            organ_count=2, organ_hash=_sha(organs), organ_stride=44))
        if key not in ("fuyang", "jiande"):
            _record(folder, summary=False)
    return root


def test_archive_legacy_replays_and_unbound_factories(tmp_path, data):
    out = tmp_path / "package"
    _write(out / "data/fuyang/sample/scene.json", {"untouched": True})
    site_data.stage(data, out)
    manifest = _read(out / "data/site-manifest.json")
    for key in ("fuyang", "jiande"):
        assert manifest["fields"][key]["states"] == 0
        assert not (out / "data/fields" / key / "replay.jsonl").exists()
    for key in ("two", "three-clean", "three-occluded", "three-04"):
        assert manifest["fields"][key]["states"] == 4
        assert not (out / "data/fields" / key / "summary.json").exists()
    assert _read(out / "data/fuyang/sample/scene.json") == {"untouched": True}
    with pytest.raises(FileExistsError):
        site_data.stage(data, out)


@pytest.mark.parametrize("key,n", [("three-04", 3), ("three-clean", 1), ("three-occluded", 2),
                                    ("fuyang", 2), ("jiande", 3)])
def test_archive_ordered_volumes_and_only_replay_files(tmp_path, data, key, n):
    folder = data / "fields" / key
    report = _record(folder, n)
    for name in ("frames.jsonl", "timeline.jsonl", "photo.jpeg", "handoff.json"):
        (folder / name).write_bytes(b"not a replay")
    _write(data / "fields/other/scene.json", {})
    out = tmp_path / "package"
    site_data.stage(data, out)
    package = out / "data"
    manifest = _read(package / "site-manifest.json")
    field = manifest["fields"][key]
    assert field["states"] == report["state_count"]
    assert field["start"] == 10 and field["end"] == 10 + n - .25
    assert field["volumes"] == report["volumes"]
    included = {"layout.json", "scene.json", "organs.bin", "summary.json"}
    included.update(set(report["sha256"]) - {"frames.jsonl"})
    assert {p.name for p in (package / "fields" / key).iterdir()} == included
    assert not (package / "fields/other").exists()
    for name in included:
        relative = f"fields/{key}/{name}"
        src, dst = folder / name, package / relative
        assert dst.read_bytes() == src.read_bytes()
        assert manifest["files"][relative] == dict(bytes=src.stat().st_size, sha256=_sha(src))


def _reject(data, tmp_path):
    out = tmp_path / "package"
    with pytest.raises((ValueError, FileNotFoundError)):
        site_data.stage(data, out)
    assert not (out / "data/site-manifest.json").exists()
    assert not (out / "data/fields").exists()
    assert not (out / "data/site").exists()


@pytest.mark.parametrize("changes", [
    {"mesh_version": 2}, {"hall_hash": "e" * 64}, {"mesh_version": True},
    {"mesh_version": 3.0}, {"hall_hash": None},
])
def test_same_layout_does_not_permit_another_hall(data, tmp_path, changes):
    folder = data / "fields/fuyang"
    scene = dict(_read(folder / "scene.json"), mesh_version=3, hall_hash="d" * 64)
    _write(folder / "scene.json", scene)
    report = dict(_record(folder, 2), mesh_version=3, hall_hash=scene["hall_hash"])
    report.update(changes)
    _write(folder / "summary.json", report)
    _reject(data, tmp_path)


def test_matching_hall_and_older_recording_without_hall_fields(data, tmp_path):
    for key in ("fuyang", "jiande"):
        folder = data / "fields" / key
        scene = dict(_read(folder / "scene.json"), mesh_version=3, hall_hash="d" * 64)
        _write(folder / "scene.json", scene)
        report = _record(folder, 2)
        if key == "fuyang":
            report.update(mesh_version=3, hall_hash=scene["hall_hash"])
        _write(folder / "summary.json", report)
    package = tmp_path / "portable"
    site_data.stage(data, package)
    fields = _read(package / "data/site-manifest.json")["fields"]
    assert fields["fuyang"]["mesh_version"] == 3 and fields["fuyang"]["hall_hash"] == "d" * 64
    assert fields["jiande"]["states"] == 8


@pytest.mark.parametrize("stem", ["../private", r"..\private", r"C:\files\secret", r"\\srv\file",
                                  "replay:alternate", "replay-001", "replay-2", "replay-003", "replay"])
def test_volume_stems_are_not_user_paths(data, tmp_path, stem):
    folder = data / "fields/three-04"
    report = _record(folder, 2)
    report["volumes"][1]["stem"] = stem
    _write(folder / "summary.json", report)
    _reject(data, tmp_path)


@pytest.mark.parametrize("field,value", [
    ("schema_version", True), ("schema_version", 2), ("state_count", 7), ("state_count", 8.0),
    ("volumes", []), ("volumes", None), ("scene", "jiande"), ("session_id", "different"),
    ("layout_hash", "c"*64), ("layout_revision", 2), ("layout_id", "wrong"),
    ("layout_digests", {"binding_hash": "d"*64}), ("rig_hash", "d"*64),
    ("source", "other"), ("generator_version", "another"), ("sha256", {}),
])
def test_invalid_summary_cannot_fall_back_to_first_volume(data, tmp_path, field, value):
    folder = data / "fields/three-04"
    report = _record(folder, 2)
    report[field] = value
    _write(folder / "summary.json", report)
    _reject(data, tmp_path)


@pytest.mark.parametrize("field,value", [
    ("frames", 3), ("frames", 4.0), ("global_start", 5), ("global_start", 4.0),
    ("start_t", 10.999), ("end_t", 11.749), ("start_t", float("-inf")), ("end_t", None),
    ("bin_bytes", 60), ("bin_bytes", 40.0),
])
def test_metadata_is_checked_against_the_files(data, tmp_path, field, value):
    folder = data / "fields/fuyang"
    report = _record(folder, 2)
    report["volumes"][1][field] = value
    if field == "frames":
        report["state_count"] = 4 + value
    _write(folder / "summary.json", report)
    _reject(data, tmp_path)


@pytest.mark.parametrize("damage", ["missing-hash", "extra-hash", "payload", "header", "missing-volume",
                                     "missing-summary", "extra-volume", "partial", "changed-organs", "duplicate-key"])
def test_integrity_and_no_partial_publication(data, tmp_path, damage):
    folder = data / "fields/jiande"
    report = _record(folder, 2)
    summary = folder / "summary.json"
    if damage == "missing-hash":
        del report["sha256"]["replay-002.bin"]
        _write(summary, report)
    elif damage == "extra-hash":
        report["sha256"]["../private"] = "f"*64
        _write(summary, report)
    elif damage == "payload":
        (folder / "replay-002.bin").write_bytes(b"x"*40)
    elif damage == "header":
        with (folder / "replay.jsonl").open("ab") as f:
            f.write(b" ")
    elif damage == "missing-volume":
        (folder / "replay-002.jsonl").unlink()
    elif damage == "missing-summary":
        summary.unlink()
    elif damage == "extra-volume":
        (folder / "replay-003.bin").touch()
    elif damage == "partial":
        (data / "fields/fuyang/replay.bin").touch()
    elif damage == "changed-organs":
        (folder / "organs.bin").write_bytes(b"x"*88)
    elif damage == "duplicate-key":
        summary.write_text('{"volumes":[],' + json.dumps(report)[1:], encoding="utf-8")
    _reject(data, tmp_path)


@pytest.mark.parametrize("field,value", [
    ("frame", 4), ("frame", False), ("global_frame", 0), ("global_frame", 4.0),
    ("count", 3), ("count", -1), ("count", True), ("offset_bytes", 1), ("offset_bytes", -20),
    ("offset_bytes", 20), ("offset_bytes", 40), ("offset_bytes", 0.0),
    ("t", 10.5), ("t", float("nan")), ("t", True), ("session_id", "different"),
    ("rig_hash", "e"*64), ("layout_hash", "f"*64), ("layout_revision", True),
    ("layout_id", "other"), ("scene", "jiande"), ("captures", []), ("camera_ids", ["other"]),
])
def test_rehashed_bad_rows_are_still_rejected(data, tmp_path, field, value):
    folder = data / "fields/three-04"
    report = _record(folder, 2)
    path = folder / "replay-002.jsonl"
    lines = path.read_text(encoding="utf-8").splitlines()
    lines[0] = json.dumps({**json.loads(lines[0]), field: value})
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    report["sha256"][path.name] = _sha(path)
    if field == "t":
        report["volumes"][1]["start_t"] = value
    _write(folder / "summary.json", report)
    _reject(data, tmp_path)


def test_exact_reuse_can_revisit_a_nonadjacent_span_without_global_frame(data, tmp_path):
    folder = data / "fields/three-04"
    report = _record(folder, 2)
    path = folder / "replay-002.jsonl"
    rows = [json.loads(s) for s in path.read_text(encoding="utf-8").splitlines()]
    for r in rows:
        r.pop("global_frame")
    rows[-1].update(offset_bytes=0, count=1)
    path.write_text("".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")
    report["sha256"][path.name] = _sha(path)
    _write(folder / "summary.json", report)
    site_data.stage(data, tmp_path / "out")
    assert _read(tmp_path / "out/data/site-manifest.json")["fields"]["three-04"]["states"] == 8


def test_conflicting_reuse_and_unclaimed_bytes_are_rejected(data, tmp_path):
    folder = data / "fields/two"
    path = folder / "replay.jsonl"
    lines = path.read_text(encoding="utf-8").splitlines()
    lines[1] = json.dumps({**json.loads(lines[1]), "count": 2})
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    _reject(data, tmp_path)
    _record(folder, summary=False)
    with (folder / "replay.bin").open("ab") as f:
        f.write(bytes(20))
    _reject(data, tmp_path)


def test_reject_redirected_field_even_inside_data(data, tmp_path):
    folder = data / "fields/two"
    hidden = data / "other"
    folder.rename(hidden)
    if os.name == "nt":
        # Directory junctions need no elevated symbolic-link privilege.
        import _winapi
        _winapi.CreateJunction(str(hidden), str(folder))
    else:
        folder.symlink_to(hidden, target_is_directory=True)
    _reject(data, tmp_path)


def test_original_archive_can_omit_duplicate_short_clean_recording(data, tmp_path):
    (data / "fields/three-clean").rename(data / "fields/not-for-distribution")
    site_data.stage(data, tmp_path / "out")
    result = _read(tmp_path / "out/data/site-manifest.json")
    assert "three-clean" not in result["fields"]
    assert "fields/three-04/replay.jsonl" in result["files"]
    assert "layouts/three-clean.json" in result["files"]
    assert not (tmp_path / "out/data/fields/not-for-distribution").exists()


@pytest.mark.parametrize("field,value", [
    ("revision", False), ("generator_version", "other"), ("farm", "jiande"),
    ("organ_stride", 20), ("organ_count", 3), ("layout_hash", ""),
])
def test_field_and_template_binding_is_required(data, tmp_path, field, value):
    path = data / "fields/three-04/scene.json"
    _write(path, {**_read(path), field: value})
    _reject(data, tmp_path)
