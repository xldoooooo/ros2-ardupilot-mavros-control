"""Native geometry, global IDs, damaged prints and deterministic multi-aisle dynamics."""

import ctypes
import hashlib
import json
from copy import deepcopy
from pathlib import Path

import cv2
import numpy as np
import pytest

from visual_simulation.factory import checked_asset, multihall
from visual_simulation.factory.build import verify
from visual_simulation.factory.dynamics import _binary
from visual_simulation.factory.evaluate import demonstration
from visual_simulation.factory.native_check import verify_native
from visual_simulation.factory.prototypes import _repeat_bays
from visual_simulation.factory.rig import Motion, Rig
from visual_simulation.ground import Ground
from visual_simulation.layout import default_layout, layout_digests, layout_scene
from visual_simulation.scene import load_scene
from visual_simulation.ue.export import export


def mixed():
    """A shared rack, a partial strawberry patch and a closed return end."""
    layout = default_layout(aisles=2, bays=2)
    layout["route"]["levels"] = [1]
    for i, rack in enumerate(layout["racks"]):
        rack.update(levels=2, pitch_m=.47 + .02 * i)
    layout["racks"][1]["crop"] = {"species": "lettuce", "height_m": .22, "plants_per_m": 4}
    layout["racks"][2]["crop"] = {"species": "tomato", "height_m": .22, "plants_per_m": 3}
    layout["lines"][0]["defects"] = [{"kind": "occlusion", "rect": [.1, .1, .5, .8]}]
    layout["tags"][0]["occlusion"] = .03
    layout["aisles"][1]["east_open"] = False
    return layout


@pytest.fixture()
def scene(tmp_path, monkeypatch):
    monkeypatch.setattr(multihall, "CACHE", tmp_path / "native")
    return layout_scene(mixed())


def test_shared_rack_geometry_and_binding(scene):
    world = scene["world"]
    assert multihall.world_from_layout(mixed())["asset"] == world["asset"]
    assert not Path(world["asset"]).exists()
    verify(world)
    rig = Rig(checked_asset(world, "hall"))
    objects = {box["id"]: box for box in world["boxes"]}
    assert set(objects) == {p.name for p in rig.parts}
    assert sum(b["kind"] == "trough" for b in objects.values()) == 3 * 2
    assert objects["closed-A02-east"]["center"][0] == 7.5
    assert sum(b.get("plants", 0) for b in objects.values()) == (20 + 2 * 16 + 12) * 2
    first = 0
    for part in rig.parts:
        assert part.begin == first
        if part.count:
            b = objects[part.name]
            v, indices = rig.meshes[part.mesh]
            assert sorted(set(v[indices, 8])) == list(range(part.count))
            assert v[:, 9].min() == 0 and v[:, 9].max() == 1
            if b["species"] != "strawberry":
                assert part.count == b["plants"] * 12
            else:
                assert {o[0] for o in rig.organs[first:first + part.count]} >= {"leaf", "fruit"}
        first += part.count
    assert first == len(rig.organs)
    other = deepcopy(world["layout"])
    other["route"]["levels"] = [2]
    assert multihall.world_from_layout(other)["asset"] == world["asset"]
    other["racks"][1]["crop"]["plants_per_m"] = 3
    assert multihall.world_from_layout(other)["asset"] != world["asset"]
    world["boxes"][0]["center"][0] += .1
    with pytest.raises(ValueError, match="几何|布局"):
        checked_asset(world, "hall")


@pytest.mark.parametrize("farm", ["fuyang", "jiande"])
def test_longitudinal_members_remain_continuous(farm):
    """The source UV cuts do not coincide with bay boundaries, including the final joint."""
    rig = Rig(load_scene("strawberry_" + farm)["world"]["asset"])
    for part in rig.parts:
        if part.name not in ("lights-north", "bed-north-0"):
            continue
        source, indices = rig.meshes[part.mesh]
        for bays in (1, 2, 3, 15, 20):
            v, f = _repeat_bays(source, indices.reshape(-1, 3), bays, mesh_version=2)
            x = v[f, 0]
            # Three complete lamp pairs per bay. Continuous strips use 30,
            # 32 and 104 UV subdivisions across the length of the original rack.
            assert np.count_nonzero((v[:, 13] == 2) & (v[:, 5] < -.98)) == bays * 3 * 8
            for segments in ([30] if part.name.startswith("lights") else [30, 32, 104]):
                faces = x[np.isclose(np.ptp(x, axis=1), 2 * bays / segments, atol=1e-5)]
                spans = np.column_stack((faces.min(axis=1), faces.max(axis=1)))
                spans = spans[spans[:, 0].argsort()]
                np.testing.assert_allclose([spans[0, 0], spans[-1, 1]], [-bays, bays], atol=1e-5)
                assert np.max(spans[1:, 0] - spans[:-1, 1]) < 1e-5


def test_native_export_matches_rig_and_ground(scene, tmp_path, monkeypatch):
    # Atlas refinement has its own exhaustive test with the same input textures.
    monkeypatch.setattr("visual_simulation.ue.export.refine", lambda *args, **kwargs: None)
    layout = scene["world"]["layout"]
    path = export(None, tmp_path, layout=layout)
    with pytest.raises(FileExistsError):
        export(None, tmp_path, layout=layout)
    manifest = json.loads(path.read_text())
    assert manifest["mesh_version"] == 3
    assert len([light for light in manifest["fixtures"] if light["group"] == 12]) == 2 * 4
    for key, digest in layout_digests(layout).items():
        assert manifest[key] == digest
    for name, key in (("geometry.bin", "geometry_sha256"), ("organs.bin", "organ_hash")):
        assert manifest[key] == hashlib.sha256((path.parent / name).read_bytes()).hexdigest()
    rig = Rig(checked_asset(scene["world"], "hall"))
    assert manifest["organ_count"] == len(rig.organs)
    assert manifest["organ_stride"] == 44
    table = np.fromfile(path.parent / "organs.bin", dtype=[("kind", "<u4"), ("body", "<f4", 10)])
    assert len(table) == len(rig.organs)
    for row, (kind, root, tip, normal, area) in zip(table, rig.organs, strict=True):
        assert manifest["organ_kinds"][row["kind"]] == kind
        np.testing.assert_array_equal(row["body"], np.float32([*root, *tip, *normal, area]))
    parts = {p["name"]: p for p in manifest["parts"]}
    assert parts["bed-R03-1"]["pitch_m"] == pytest.approx(.51)
    assert parts["fans-R02"]["levels"] == 2
    for part in rig.parts:
        exported = parts[part.name]
        assert (part.begin, part.count, part.mesh) == (exported["begin"], exported["count"], exported["mesh"])
    ground = Ground(layout)
    assert "cover-0" in parts
    binary = (path.parent / "geometry.bin").read_bytes()
    for i, (texture, corners) in enumerate(ground.tape_patches):
        part = parts[f"tape-patch-{i}"]
        np.testing.assert_array_equal(cv2.imread(str(path.parent / part["texture"])), texture)
        mesh = manifest["meshes"][part["mesh"]]
        v = np.frombuffer(binary, "<f4", mesh["vertices"] * 14, mesh["offset"]).reshape(-1, 14)
        np.testing.assert_allclose(v[:, :2] + part["center"][:2], corners, atol=1e-7)
    assert ground.tape_patches
    for plate in scene["world"]["targets"]:
        part = parts[f"plate-{plate['id']}"]
        mesh = manifest["meshes"][part["mesh"]]
        v = np.frombuffer(binary, "<f4", mesh["vertices"] * 14, mesh["offset"]).reshape(-1, 14)
        assert np.all(v[:, 4] == plate["normal_y"])
        assert np.sign(v[0, 0] - v[1, 0]) == plate["normal_y"]
    first = verify_native(layout, tmp_path)
    assert first["static_sha256"] is None and first["max_delta_m"]["tag"] < 1e-6
    assert first["targets"] == len(scene["world"]["targets"])
    with pytest.raises(ValueError, match="mesh-version"):
        verify_native(layout, tmp_path, mesh_version=1)
    patch = path.parent / "tape-patch-0.png"
    damaged = cv2.imread(str(patch))
    damaged[0, 0, 0] ^= 1
    assert cv2.imwrite(str(patch), damaged)
    with pytest.raises(ValueError, match="tape-patch-0"):
        verify_native(layout, tmp_path)
    assert cv2.imread(str(patch))[0, 0, 0] == damaged[0, 0, 0]


@pytest.mark.skipif(not _binary().is_file(), reason="请先构建植株动力学库")
def test_global_motion_pack_restart_and_seek(scene, monkeypatch):
    """Compare skipped spans with forcing every span through the original kernel."""
    from visual_simulation.ue.bridge import ORGAN, state_parts

    lib = ctypes.CDLL(str(_binary()))
    assert hasattr(lib, "plant_step_v2") and not hasattr(lib, "plant_step")
    world = scene["world"]
    rig = Rig(checked_asset(world, "hall"))
    m, all_spans = Motion(world, rig), Motion(world, rig)
    all_spans.plants._blocks[:, 2] = 1
    rows = [demonstration(world, i / 60) for i in range(661)]
    assert 2 < rows[0]["pose"][0] < rows[-1]["pose"][0] < 6
    assert set(m.plants._organs[:, 18]) == {-1, 1}
    assert len(np.unique(m.plants._organs[:, 17])) == 4
    for row in rows:
        m.advance(row)
        all_spans.advance(row)
        output = m.pack()
        np.testing.assert_array_equal(output, all_spans.pack())
        np.testing.assert_array_equal(m.active_indices, np.flatnonzero(output.any(axis=1)))
        assert m.diagnostics()["max_bend_m"] == pytest.approx(np.linalg.norm(output[:, :3], axis=1).max())
    assert len(m.active_indices) > 0
    expected = m.pack().copy()
    active = np.flatnonzero(expected.any(axis=1))
    legacy = np.empty(len(active), dtype=ORGAN)
    legacy["id"], legacy["delta"] = active, expected[active]
    peak = m.diagnostics()["max_bend_m"]
    with pytest.raises(ValueError):
        m.plants.pack(m.buffer[:1], m._ids, m._peak)
    with pytest.raises(ValueError):
        m.plants.pack(m.buffer, m._ids, m._peak, sparse=True)
    monkeypatch.setattr("visual_simulation.factory.rig.CACHE_BYTES", 1)
    m.seek(rows, rows[-1]["t"])
    assert list(m.cache) == [0]
    m.seek(rows, 0)
    assert state_parts(0, rows[0], m)[1] == b""
    assert not m.pack().any()
    m.seek(rows, rows[-1]["t"])
    header, data = state_parts(len(rows) - 1, rows[-1], m)
    assert data == legacy.tobytes() and header["count"] == len(active)
    assert header["max_bend_m"] == peak
    np.testing.assert_array_equal(m.active_indices, active)
    np.testing.assert_array_equal(m.pack(), expected)


@pytest.mark.skipif(not _binary().is_file(), reason="请先构建植株动力学库")
def test_independent_joint_state_restored_with_motion(scene):
    from visual_simulation.camera_rig import CameraRig

    world = scene["world"]
    rig = Rig(checked_asset(world, "hall"))
    m = Motion(world, rig, camera_rig=CameraRig("04"))
    rows = [demonstration(world, i / 60) for i in range(310)]
    for row in rows:
        row["commands"] = {"gimbal": [.08, 0], "gimbal2": [-.04, .01]}
    m.seek(rows, rows[-1]["t"])
    table = m.pack().copy()
    expected = deepcopy(m.camera_rig.gimbals)
    assert expected["gimbal"] != expected["gimbal2"]
    m.seek(rows, rows[0]["t"])
    m.seek(rows, rows[-1]["t"])
    assert m.camera_rig.gimbals == expected
    np.testing.assert_array_equal(m.pack(), table)
