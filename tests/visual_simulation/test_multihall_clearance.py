"""Cross-check the static sweep, 04 bounds and preserved single-aisle alerts."""

import numpy as np
import pytest

from visual_simulation.factory import checked_asset, multihall
from visual_simulation.factory.contact import Survey, collision_boxes, swept_clearance
from visual_simulation.factory.dynamics import _binary
from visual_simulation.factory.envelopes import _closest, full_travel_boxes
from visual_simulation.factory.rail_audit import inspect_rails
from visual_simulation.factory.rig import Rig
from visual_simulation.layout import default_layout, layout_scene
from visual_simulation.scanner import clearance
from visual_simulation.scene import load_scene


def test_legacy_alert_is_preserved_and_mesh_is_checked():
    """Historical landing at y=15.604 mm. One independent check per aircraft group."""
    world = load_scene("strawberry_fuyang")["world"]
    rows = [{"t": t, "pose": [-.116572, .015604, z, 0., 0., .0018936321471794]}
            for t, z in [(0, .28), (.2, .099976)]]
    evidence = inspect_rails(world, rows)
    assert evidence["primary"]["collision"] is True
    assert evidence["primary"]["box"] == "rail-north"
    assert evidence["primary"]["clearance_m"] == pytest.approx(-.075024, abs=1e-9)
    assert evidence["separated"] is True
    assert set(evidence["sections"]) == {"airframe", "rotors", "tip", "gimbal"}
    rows[-1]["pose"][2] = .032
    assert not inspect_rails(world, rows)["separated"]


@pytest.mark.skipif(not _binary().is_file(), reason="请先构建静态扫掠库")
def test_static_hierarchy_matches_numpy_on_intervals_and_tilt():
    rng = np.random.default_rng(142)
    x = np.linspace(-2.0, 2.0, 97)
    poses = rng.uniform([0, -.20, .20, -.09, -.10, -3.14], [1, .2, .6, .1, .1, 3.14], (len(x), 6))
    poses[:, 0] = x
    rows = [{"pose": p, "t": i / 97} for i, p in enumerate(poses)]
    boxes = [{"id": str(i), "center": p, "size": [.1, .08, .05], "kind": str(i)}
             for i, p in enumerate(rng.uniform([-1.9, -.55, .1], [1.9, .55, .7], (16, 3)))]
    expected = clearance(rows, boxes)
    actual = clearance(rows, [dict(b, generated="layout") for b in boxes])
    assert actual["box"] == expected["box"]
    assert actual["by_kind_m"] == pytest.approx(expected["by_kind_m"], abs=1e-9)
    assert actual["clearance_m"] == pytest.approx(expected["clearance_m"], abs=1e-9)
    pairs = lambda d: {(c["box"], c["part"]) for c in d["contacts"]}
    assert pairs(actual) == pairs(expected)


def test_grouped_separation_matches_complete_chord_matrix():
    rng = np.random.default_rng(123)
    lo, bottom = rng.normal(size=(553, 3)), rng.normal(size=(57, 3))
    hi, top = lo + rng.uniform(.01, .8, lo.shape), bottom + rng.uniform(.02, .7, bottom.shape)
    distance = np.maximum(lo[:, None] - top, bottom - hi[:, None]).max(axis=2)
    i, j = np.unravel_index(distance.argmin(), distance.shape)
    assert _closest(lo, hi, bottom, top, np.inf) == (distance[i, j], i, j)
    assert _closest(lo, hi, bottom, top, distance[i, j]) is None


def test_editor_without_native_library_preserves_all_contacts(monkeypatch):
    """Keep tangencies and collisions that occur only between two clear endpoints."""
    monkeypatch.setattr("visual_simulation.scanner._static_clearance", lambda *args: None)
    points = [(-2., 0.), (2., 0.), (2., 1.6), (-2., 1.6)]
    rows = [{"t": i, "pose": [x, y, 1., 0., 0., 0.]} for i, (x, y) in enumerate(points)]
    boxes = [{"id": str(i), "kind": "test", "center": [x, y, 1.], "size": [.2, .2, 1.]}
             for i, (x, y) in enumerate([(0., .7), (0., .1), (0., .4), (0., 1.57), (-1., 2.8)])]
    expected = clearance(rows, boxes)
    actual = clearance(rows, [dict(box, generated="layout") for box in boxes])
    assert expected["collision"]
    assert expected == actual


@pytest.mark.skipif(not _binary().is_file(), reason="请先构建静态扫掠库")
def test_foliage_travel_independent_guard_and_second_aisle(tmp_path, monkeypatch):
    monkeypatch.setattr(multihall, "CACHE", tmp_path)
    layout = default_layout("jiande", aisles=2, bays=2, species="basil")
    layout["route"]["levels"] = [1]
    scene = layout_scene(layout)
    world = scene["world"]
    rig = Rig(checked_asset(world, "hall"))
    boxes = collision_boxes(world)
    assert len(boxes) == len(world["boxes"]) + 3 * len(world["targets"])
    expanded = {b["id"]: b for b in full_travel_boxes(world, boxes)}
    rest = np.zeros((len(rig.organs), 4), "f4")
    scan = Survey(world, rig).clearance([2, 1.6, .45, 0, 0, 0], rest)
    assert scan["fruit_m"] is None
    assert scan["intrusion_m"] == pytest.approx(.055, abs=1e-6)
    moving = rest.copy()
    for i, (_, root, tip, _, _) in enumerate(rig.organs):
        moving[i] = [0, min(.073, .42 * np.linalg.norm(tip - root)), 0, .65]
    for part in rig.parts:
        if part.count:
            b = expanded[part.name]
            xyz, _ = rig.deformed(part, moving)
            assert np.all(abs(xyz - b["center"]) <= np.array(b["size"]) / 2)
    path = [{"t": i, "pose": [x, 1.6, .40, 0, 0, 0]} for i, x in enumerate([1., 3., 5., 7.])]
    result = swept_clearance(scene, path)
    assert not result["collision"] and result["airframe_04"]["separated"]
    assert 0 < result["plant_travel"]["clearance_m"] < result["by_kind_m"]["foliage"]
    path[1]["pose"][1] += .25
    result = swept_clearance(scene, path)
    assert result["collision"] and not result["airframe_04"]["separated"]
