"""Exercise the portable Windows site archive without starting an Unreal process."""

import hashlib
import json
import os
import shutil

import pytest

from visual_simulation import layout as l1
from visual_simulation.camera_rig import editable_rig, load_rig
from visual_simulation.factory.multihall import world_from_layout
from visual_simulation.ue.bridge import world_geometry
from visual_simulation.ue.StrawberrySim.Source import site_data


def _write(path, obj):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(obj) + "\n", encoding="utf-8")


def _read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def _sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _geometry(folder):
    geometry = world_geometry(world_from_layout(_read(folder / "layout.json"), mesh_version=3))
    _write(folder / "scene.json", {**_read(folder / "scene.json"), **geometry})
    return geometry


def _record(folder, volumes=1, *, summary=True, run_id=None):
    scene = _read(folder / "scene.json")
    identity = dict(scene=scene["farm"], layout_id=scene["layout_id"], layout_revision=scene["revision"],
                    layout_hash=scene["layout_hash"], session_id="recorded", rig_hash="c" * 64, source="replay")
    if run_id:
        identity.update(_geometry(folder), run_id=run_id, plan_hash="4"*64, binding_hash=scene["binding_hash"],
                        camera_ids=["down", "gimbal_left", "gimbal_right"])
    report = dict(identity, schema_version=1, state_count=4 * volumes, volumes=[], sha256={},
                  layout_digests={k: scene[k] for k in ("layout_hash", "binding_hash")})
    if run_id:
        report["organ_hash"] = scene["organ_hash"]
        report["origin_source_ns"] = 10_000_000_000
    for i in range(volumes):
        stem = "replay" if not i else f"replay-{i+1:03d}"
        lines = []
        # Two exposures consume the same sparse snapshot. Empty spans are valid too.
        for local, (offset, count) in enumerate(((0, 1), (0, 1), (20, 1), (40, 0))):
            index = 4 * i + local
            row = dict(identity, frame=local, t=10 + index / 4, offset_bytes=offset, count=count)
            if run_id:
                row.update(source_frame=index, source_s=row["t"], source_ns=index * 250_000_000)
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
        # Older Win64 packages used editable, complete assemblies without derived fields.
        _write(root / "rigs" / key / "camera_rig.json", editable_rig(key))
    for entry in l1.layout_catalog():
        key = entry.publish
        if not key:
            continue
        if entry.path:
            layout = l1.load_layout(entry.path)
        elif key == "tomato":
            layout = l1.default_layout(aisles=2, bays=3, species="tomato")
        else:
            layout = l1.default_layout(aisles=3, bays=3)
            layout.update(layout_id="external-three", revision=3 if key == "three-occluded" else 2)
        _write(root / "layouts" / f"{key}.json", dict(layout, presentation={"density": .5}))
    for key in ("fuyang", "jiande", "two", "three-clean", "three-occluded", "three-04"):
        template = "three-clean" if key == "three-04" else key
        layout = _read(root / "layouts" / f"{template}.json")
        layout["presentation"]["density"] = .8
        folder = root / "fields" / key
        _write(folder / "layout.json", layout)
        organs = folder / "organs.bin"
        organs.write_bytes(bytes(88))
        _write(folder / "scene.json", dict(layout, **l1.layout_digests(layout),
                                            organ_count=2, organ_hash=_sha(organs), organ_stride=44))
        if key not in ("fuyang", "jiande"):
            _record(folder, summary=False)
    return root


@pytest.mark.parametrize("field,value", [
    ("camera_ids", [1]), ("camera_ids", []), ("camera_ids", None),
    ("camera_ids", ["down", "down"]), ("source", "live"),
])
def test_legacy_optional_identity_must_be_valid_if_present(tmp_path, data, field, value):
    header = data / "fields/three-04/replay.jsonl"
    rows = [json.loads(line) for line in header.read_text().splitlines()]
    for row in rows:
        row[field] = value
    header.write_text("".join(json.dumps(row) + "\n" for row in rows))
    _reject(data, tmp_path)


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
    assert not list((out / "data").glob(".site-*"))


def test_new_catalog_entry_needs_no_copy_in_build_data(data, tmp_path, monkeypatch):
    """One ordinary L1 source supplies both menus and a separately named packaged template."""
    root = shutil.copytree(l1.LAYOUTS, tmp_path / "layouts")
    monkeypatch.setattr(l1, "LAYOUTS", root)
    plan = l1.default_layout("jiande", aisles=3, bays=4, species="basil")
    path = root / "basil.json"
    l1.save_layout(plan, path)
    with (root / "catalog.yaml").open("a", encoding="utf-8") as out:
        out.write("\n- {source: basil, title: 罗勒, publish: new-basil}\n")
    assert ("罗勒 · r1", path) in l1.layout_choices()
    _write(data / "layouts/unlisted.json", plan)
    _write(data / "fields/new-basil/scene.json", {"ignore": True})
    out = tmp_path / "new"
    site_data.stage(data, out)
    assert _read(out / "data/layouts/new-basil.json") == plan
    assert not (out / "data/layouts/unlisted.json").exists()
    assert not (out / "data/fields/new-basil").exists()


def test_coherent_jiande_r1_can_never_occupy_the_04_slot(data, tmp_path):
    old = l1.load_layout(l1.LAYOUTS / "jiande.json")
    folder = data / "fields/jiande"
    _write(data / "layouts/jiande.json", old)
    _write(folder / "layout.json", old)
    _write(folder / "scene.json", {**_read(folder / "scene.json"), **old, **l1.layout_digests(old)})
    _record(folder)
    _reject(data, tmp_path)


def test_stale_assembly_cannot_ship_under_the_same_aircraft_id(data, tmp_path):
    other = editable_rig("04")
    other["mounts"][0]["T_parent_mount"][0][3] += .01
    _write(data / "rigs/04/camera_rig.json", load_rig(other))
    _reject(data, tmp_path)


def test_unexpanded_assembly_delta_is_not_a_portable_template(data, tmp_path):
    _write(data / "rigs/04-fixed/camera_rig.json", {"base": "04", "down_exposure_us": 2564.884})
    _reject(data, tmp_path)


def test_duplicate_revisions_and_drafts_are_rejected_even_on_unbound_templates(data, tmp_path):
    candidate = data / "layouts/tomato.json"
    _write(candidate, _read(data / "layouts/lettuce.json"))
    _reject(data, tmp_path)
    _write(candidate, dict(l1.default_layout(aisles=2, bays=3, species="tomato"), draft=True))
    _reject(data, tmp_path)


def test_exported_run_and_plan_are_preserved_across_volumes(data, tmp_path):
    report = _record(data / "fields/jiande", 2, run_id="round-04")
    out = tmp_path / "portable"
    site_data.stage(data, out)
    assert not list((out / "data").glob(".site-*"))
    manifest = _read(out / "data/site-manifest.json")
    field = manifest["fields"]["jiande"]
    assert field["revision"] == 2 and manifest["rigs"]["04"] == load_rig("04")["rig_hash"]
    for key in ("run_id", "plan_hash", "binding_hash", "organ_hash", "mesh_version", "hall_hash"):
        assert field[key] == report[key]


@pytest.mark.parametrize("change", [
    {"run_id": "other"}, {"plan_hash": "0"*64}, {"binding_hash": "0"*64}, {"mesh_version": 1}, {"hall_hash": "0"*64},
    {"source_ns": 1_000_000_001}, {"source_frame": 3}, {"source_s": 10.75, "source_ns": 750_000_000},
    {"t": 10.75}, {"source_ns": 1_000_000_000.0},
])
def test_rehashed_second_volume_cannot_mix_source_flights(data, tmp_path, change):
    folder = data / "fields/jiande"
    report = _record(folder, 2, run_id="round-04")
    header = folder / "replay-002.jsonl"
    rows = header.read_text().splitlines()
    first = {**json.loads(rows[0]), **change}
    rows[0] = json.dumps(first)
    header.write_text("\n".join(rows) + "\n")
    report["volumes"][1]["start_t"] = first["t"]
    report["sha256"][header.name] = _sha(header)
    _write(folder / "summary.json", report)
    _reject(data, tmp_path)


@pytest.mark.parametrize("key,value", [
    ("camera_ids", None), ("camera_ids", []), ("camera_ids", ["down", "down"]),
    ("camera_ids", [""]), ("camera_ids", [1]), ("source", None), ("source", "live"),
    ("global_frame", None), ("source_ns", None), ("source_frame", None), ("summary", None),
])
def test_run_bound_source_is_mandatory_even_if_all_rows_agree(data, tmp_path, key, value):
    folder = data / "fields/jiande"
    report = _record(folder, run_id="round-04")
    if key == "summary":
        (folder / "summary.json").unlink()
    else:
        path = folder / "replay.jsonl"
        rows = [json.loads(s) for s in path.read_text(encoding="utf-8").splitlines()]
        for row in [report, *rows]:
            if value is None:
                row.pop(key, None)
            else:
                row[key] = value
        path.write_text("".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")
        report["sha256"][path.name] = _sha(path)
        _write(folder / "summary.json", report)
    _reject(data, tmp_path)


@pytest.mark.parametrize("changes", [
    {"mesh_version": 2}, {"hall_hash": "e" * 64}, {"mesh_version": True},
    {"mesh_version": 3.0}, {"hall_hash": None},
])
def test_same_layout_does_not_permit_another_hall(data, tmp_path, changes):
    folder = data / "fields/fuyang"
    report = dict(_record(folder, 2), **_geometry(folder))
    report.update(changes)
    _write(folder / "summary.json", report)
    _reject(data, tmp_path)


def test_matching_hall_and_older_recording_without_hall_fields(data, tmp_path):
    for key in ("fuyang", "jiande"):
        folder = data / "fields" / key
        geometry = _geometry(folder)
        report = _record(folder, 2)
        if key == "fuyang":
            report.update(geometry)
        _write(folder / "summary.json", report)
    package = tmp_path / "portable"
    site_data.stage(data, package)
    fields = _read(package / "data/site-manifest.json")["fields"]
    assert fields["fuyang"]["mesh_version"] == 3
    assert fields["fuyang"]["hall_hash"] == _read(data / "fields/fuyang/summary.json")["hall_hash"]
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
    ("layout_hash", "c"*64), ("layout_revision", 3), ("layout_id", "wrong"),
    ("layout_digests", {"binding_hash": "d"*64}), ("rig_hash", "d"*64),
    ("source", "other"), ("generator_version", "another"), ("sha256", {}), ("origin_source_ns", 10.0),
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


def test_legacy_clock_survives_missing_optional_fields(data, tmp_path):
    folder = data / "fields/two"
    path = folder / "replay.jsonl"
    rows = [json.loads(s) for s in path.read_text(encoding="utf-8").splitlines()]
    rows[0]["source_frame"] = 5
    rows[2]["source_frame"] = 8
    path.write_text("".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")
    site_data.stage(data, tmp_path / "out")
    rows[2]["source_frame"] = 5
    path.write_text("".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")
    _reject(data, tmp_path)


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
