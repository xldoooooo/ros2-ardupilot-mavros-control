"""Check native roof fixture geometry and frozen legacy layouts without rendering."""

from unittest.mock import patch

import numpy as np
import pytest

from visual_simulation.factory import multihall, prototypes
from visual_simulation.factory.rig import Rig
from visual_simulation.layout import aisle_specs, default_layout
from visual_simulation.ue.export import _native_lamps


@pytest.mark.parametrize(
    ("site", "lanes", "bays", "columns"),
    [("fuyang", 5, None, 13), ("jiande", 5, None, 16), ("fuyang", 2, 1, 3), ("jiande", 3, 2, 5)],
)
def test_roof_follows_farm_site_plan(site, lanes, bays, columns):
    layout = default_layout(site, aisles=lanes, bays=bays)
    hall = layout["hall"]
    if lanes == 3:
        # A shifted plan at the half-pitch rounding boundary, with uneven lane widths.
        hall.update(west_x_m=-3.5, north_y_m=hall["north_y_m"] + .3, height_m=4.1)
        layout["racks"][-1]["y"] += .3
    box = next(b for b in multihall._room(hall) if b["id"] == "roof")
    rig = Rig(multihall.HERE / site / "hall.glb")
    roof = next(p for p in rig.parts if p.name == "roof")
    old, ix = rig.meshes[roof.mesh]
    vertices, faces = prototypes._roof(old, ix.reshape(-1, 3), box, layout)
    part = {"name": "roof", "mesh": 0, "center": box["center"]}
    lamps = _native_lamps([part], [(vertices, faces)], layout)
    count = lanes * columns
    assert len(lamps) == count
    assert all(item["group"] == 12 for item in lamps)
    pitch = (hall["east_x_m"] - hall["west_x_m"]) / columns
    z = old[old[:, 13] == 2, 2].min() + box["center"][2]
    expected = [
        [hall["west_x_m"] + (col + .75) * pitch, aisle["center_y_m"] + .15, z]
        for aisle in aisle_specs(layout)
        for col in range(columns)
    ]
    np.testing.assert_allclose([lamp["center"] for lamp in lamps], expected, atol=3e-6, rtol=0)
    np.testing.assert_allclose([lamp["width"] for lamp in lamps], 1.22 * pitch / 3, atol=3e-6)
    np.testing.assert_allclose([lamp["height"] for lamp in lamps], .060, atol=3e-6)
    bounds = np.array([vertices[:, :3].min(0), vertices[:, :3].max(0)])
    np.testing.assert_allclose(bounds, np.outer([-.5, .5], box["size"]), atol=2e-6)

    # Each archived fixture has two emitters plus the backing, three fins and two clips.
    assert len(vertices) == len(old) + (count - 12) * 256
    assert len(faces) == ix.size // 3 + (count - 12) * 128
    fixture = vertices[-count * 256 :].reshape(count, 256, -1)
    np.testing.assert_array_equal(np.sum(fixture[:, :, 13] == 2, axis=1), [48] * count)
    np.testing.assert_allclose(np.ptp(fixture[:, :, 0], axis=1), 1.24 * 1.22 * pitch / (3 * 1.214), atol=4e-6)
    np.testing.assert_allclose(np.ptp(fixture[:, :, 1], axis=1), .068 * .060 / .054, atol=1e-6)


def test_versions_keep_crop_bindings_and_disabled_hardware():
    layout = default_layout(aisles=2, bays=1)
    layout["route"]["levels"] = [1]
    for r in layout["racks"]:
        r["levels"] = 1

    def build(version):
        world = multihall.world_from_layout(layout, mesh_version=version)
        with patch.object(prototypes._Writer, "write", autospec=True) as write:
            prototypes.build_hall(world, multihall.HERE / "fuyang" / "hall.glb", None)
        doc = write.call_args.args[0].doc
        roof = next(m for m in doc["meshes"] if m["name"] == "roof")
        joints = [m["extras"]["organs"] for m in doc["meshes"] if "organs" in m.get("extras", {})]
        sizes = {
            doc["materials"][p["material"]]["name"].split(".")[0]: doc["accessors"][p["indices"]]["count"]
            for p in roof["primitives"]
        }
        return (world["boxes"], doc["nodes"], joints), sizes

    legacy, before = build(2)
    current, after = build(3)
    assert legacy == current and legacy[2]
    assert before["Lamp"] == 12 * 24 * 3
    assert after["Lamp"] == 6 * 24 * 3
    layout["lights"] = False
    _, dark = build(3)
    assert "Lamp" not in dark
    assert dark["Paint"] == after["Paint"] + after["Lamp"]
    assert dark["Alloy"] == after["Alloy"]
