"""Portable multi-aisle layout exchange, dependency boundaries and editor round trips."""

import json
from copy import deepcopy
from pathlib import Path

import pytest

from visual_simulation import layout as l1
from visual_simulation.camera import Renderer, image_camera, load_camera
from visual_simulation.field.survey import markers
from visual_simulation.inspection_plan import pose
from visual_simulation.layout import (
    aisle_specs,
    anchors,
    default_layout,
    layout_changes,
    layout_digests,
    layout_hash,
    layout_scene,
    load_layout,
    resolve_markers,
    save_layout,
)
from visual_simulation.scene import editable_scene, load_scene, save_scene

EXAMPLES = Path(__file__).resolve().parents[2] / "visual_simulation" / "layouts"


def test_layout_menus_default_to_04_and_keep_old_revisions_explicit():
    choices = l1.layout_choices()
    jiande = [(title, path.name) for title, path in choices if "建德" in title]
    assert jiande == [("建德 04 · 五廊 · r2", "jiande-04.json"), ("建德 · 五廊对照 · r1", "jiande.json")]
    names = {path.stem for _, path in choices}
    assert {"fuyang", "two", "three", "lettuce", "pair-closed", "pair-reverse-lettuce"} <= names
    assert "wrong-version" not in names
    assert len(load_scene("strawberry_jiande")["waypoints"]) == 10


@pytest.mark.parametrize("row", [
    {"source": "../other", "title": "invalid"}, {"publish": "C:/folder"}, {"publish": "con"},
    {"publish": "new", "fields": ["..\\other"]}, {"publish": "new", "fields": ["same", "same"]},
    {"publish": "new", "fields": ["two:alternate"]},
])
def test_catalog_names_are_literal_stems_only(tmp_path, monkeypatch, row):
    monkeypatch.setattr(l1, "LAYOUTS", tmp_path)
    (tmp_path / "catalog.yaml").write_text(json.dumps([row]))
    with pytest.raises(ValueError, match="文件名"):
        l1.layout_catalog()


@pytest.mark.parametrize(("name", "farm", "n", "bays", "species"), [
    ("fuyang", "fuyang", 5, 15, "strawberry"), ("jiande", "jiande", 5, 20, "strawberry"),
    ("two", "fuyang", 2, 3, "strawberry"), ("three", "fuyang", 3, 3, "strawberry"),
    ("lettuce", "fuyang", 2, 3, "lettuce"),
])
def test_exchange_templates_and_landmarks(name, farm, n, bays, species):
    """Use the actual files shipped to the other editor and check both end faces."""
    layout = load_layout(EXAMPLES / f"{name}.json")
    assert layout == default_layout(farm, n, bays=bays, species=species)
    report = anchors(layout)
    assert len(report["racks"]) == n + 1
    assert len(report["aisles"]) == n
    assert report["pad"]["x"] == report["pad"]["y"] == 0
    assert report["tags"][0]["corners"][0] == [1.075, 0.075, 0]
    assert sum(a["end_x_m"] - a["start_x_m"] for a in report["aisles"]) == n * bays * 2
    for i, aisle in enumerate(report["aisles"]):
        assert report["racks"][i + 1]["id"] == aisle["north_rack"]
        assert aisle["center_y_m"] == pytest.approx(i * (aisle["width_m"] + 0.7))


def test_archived_expanded_scene_preserves_mesh_revision():
    layout = default_layout("fuyang", 2, bays=2)
    archived = layout_scene(layout, mesh_version=1)
    assert load_scene(archived)["world"]["crop"]["mesh_version"] == 1
    assert editable_scene(archived) == layout
    crop = archived["world"]["crop"]
    del crop["mesh_version"]
    assert load_scene(archived)["world"]["crop"]["mesh_version"] == 1
    assert "mesh_version" not in crop
    for invalid in (None, 999):
        crop["mesh_version"] = invalid
        with pytest.raises(ValueError):
            load_scene(archived)
    with pytest.raises(ValueError, match="几何版本"):
        layout_scene(layout, mesh_version=-1)


def test_editor_round_trip_keeps_local_anchors_and_independent_calibration(tmp_path):
    layout = load_layout(EXAMPLES / "three.json")
    layout["racks"][1].update(pitch_m=0.51, crop={"species": "tomato", "height_m": 0.22})
    layout["tags"][0].update(anchor="R01", x=-1, y=0.85)
    layout["lines"][1].update(anchor="A01", start=[-0.85, 0], end=[6.6, 0])
    layout["presentation"] = {"density": 0.5, "bees": True}
    scene = load_scene(layout)
    assert scene["tags"][0]["x"] == 1 and scene["tags"][0]["y"] == 0
    assert scene["lines"][1]["start"] == [1.15, 0]
    scene["tags"][0]["x"] += 0.01
    scene["lines"][1]["end"][1] = 0.02
    scene["world"]["targets"][0]["center"][0] += 0.02
    revised = load_scene(scene)
    source = editable_scene(revised)
    assert source["revision"] == layout["revision"] + 1
    assert source["tags"][0]["x"] == -0.99
    assert source["configured_tags"] == layout["configured_tags"]
    assert source["lines"][1]["end"] == [6.6, 0.02]
    assert source["targets"] == [{"id": 1, "center": revised["world"]["targets"][0]["center"]}]
    assert revised["layout_hash"] == layout_hash(source)
    for ext in ("json", "yaml"):
        path = tmp_path / f"copy.{ext}"
        save_scene(revised, path)
        assert "asset" not in path.read_text()
        assert load_scene(path) == revised
        assert load_layout(path) == source


def test_physical_edits_invalidate_only_their_consumers():
    layout = default_layout(aisles=2, bays=3)
    del layout["configured_tags"]
    base = layout_digests(layout)
    layout["presentation"] = {"bees": True, "petals": False}
    assert layout_digests(layout) == base
    layout["tags"][0]["defects"] = [{"kind": "wear", "strength": 0.5, "seed": 5}]
    affected = {key for key, value in layout_digests(layout).items() if base[key] != value}
    assert affected == {"appearance_hash", "sensor_hash", "layout_hash"}
    assert "defects" not in resolve_markers(layout)["configured_tags"][0]
    scene = load_scene(layout)
    assert "configured_tags" not in scene
    scene["tags"][0]["x"] += 0.03
    edited = load_scene(scene)
    assert edited["waypoints"][1]["x"] == pytest.approx(scene["waypoints"][1]["x"] + 0.03)
    changed = deepcopy(layout)
    changed["racks"][1]["pitch_m"] = 0.51
    messages = " ".join(layout_changes(layout, changed))
    assert all(key in messages for key in ("R02", "A01", "A02", "净空"))
    assert layout_digests(changed)["binding_hash"] != base["binding_hash"]


def test_numeric_export_and_world_vs_moving_anchors(tmp_path):
    layout = default_layout(aisles=2, bays=3)
    layout["tags"][1].update(anchor="A02", x=-1.0, y=0)
    exported = deepcopy(layout)
    exported["tags"][0]["id"] = 0.0
    exported["racks"][1]["levels"] = 6.0
    path = tmp_path / "ue.json"
    path.write_text(json.dumps(exported, sort_keys=True), encoding="utf-8-sig")
    assert load_layout(path) == layout
    assert layout_hash(exported) == layout_hash(layout)
    layout["racks"][1]["y"] += 0.04
    moved = resolve_markers(layout)
    assert moved["tags"][1]["y"] == aisle_specs(layout)[1]["center_y_m"] == 1.72
    assert moved["configured_tags"][1]["y"] == 1.7


@pytest.mark.parametrize("farm", ["fuyang", "jiande"])
def test_each_planned_entrance_decodes_its_own_print(farm):
    """Check real full-resolution pixels independently of the projected tag labels."""
    scene = load_scene(EXAMPLES / f"{farm}.json")
    renderer = Renderer(scene, image_camera(load_camera("refresh"), {"rectify": True, "residual_px": 0}))
    rows = [row for row in scene["waypoints"] if row.get("tag_id") is not None]
    assert len(rows) == len(scene["tags"])
    for row in rows:
        image = renderer.render(pose(row))
        assert image.shape == (1200, 1920, 3)
        assert set(markers(image)) == {row["tag_id"]}


@pytest.mark.parametrize(("change", "message"), [
    (lambda d: d["racks"][1].update(id="R01"), "重复 ID"),
    (lambda d: d["tags"][1].update(id=0), "重复 ID"),
    (lambda d: d["lines"][1].update(anchor="old-row"), "锚点"),
    (lambda d: d["lines"][0].update(aisle_id="gone"), "aisle_id"),
    (lambda d: d["racks"][1].update(y=0.6), "过窄"),
    (lambda d: d["racks"][1].update(y=-0.68), "相交"),
    (lambda d: d["racks"][1].update(pitch_m=0.6), "屋顶"),
    (lambda d: d["pad"].update(y=5), "pad"),
    (lambda d: d["aisles"][1].update(west_open=False, east_open=False), "联络道"),
    (lambda d: d["route"].update(aisle_ids=["A02", "A02"]), "aisle_ids"),
    (lambda d: d.update(targets=[{"id": 1, "size": [-1, 2, 3]}]), "尺寸"),
    (lambda d: d["tags"][1].update(defects=[{"kind": "wear", "strength": 1.1}]), "strength"),
])
def test_invalid_edits_identify_the_object(change, message):
    layout = default_layout(aisles=2, bays=3)
    change(layout)
    with pytest.raises(ValueError, match=message):
        load_layout(layout)


def test_drafts_and_future_versions_never_load_as_legacy_scenes(tmp_path):
    with pytest.raises(ValueError, match="schema_version"):
        load_scene(EXAMPLES / "wrong-version.json")
    draft = default_layout(aisles=2, bays=3)
    draft["racks"][0]["y"] += 0.4
    target = tmp_path / "draft.json"
    save_layout(draft, target, draft=True)
    assert "draft" not in draft and load_layout(target, draft=True)["draft"]
    with pytest.raises(ValueError, match="草稿"):
        load_scene(target)
    assert len(load_scene("strawberry_fuyang")["waypoints"]) == 10


def test_stale_world_or_snapshot_rejected_before_dispatch():
    scene = load_scene(EXAMPLES / "two.json")
    scene["world"]["boxes"][0]["center"][0] += 1
    with pytest.raises(ValueError, match="world.boxes"):
        load_scene(scene)
    scene["world"]["layout"]["revision"] += 1
    with pytest.raises(ValueError, match="摘要不符"):
        load_scene(scene)
