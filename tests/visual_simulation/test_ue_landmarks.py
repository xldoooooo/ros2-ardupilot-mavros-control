"""Static pixel audit. All test images are synthetic, without a rendering device."""

import csv
import json

import cv2 as cv
import numpy as np
import pytest

from visual_simulation.camera_rig import CameraRig
from visual_simulation.inspection_media.gimbal import PlateReader, _plate
from visual_simulation.inspection_plan import pixels
from visual_simulation.layout import default_layout, layout_hash, load_layout
from visual_simulation.recording import sha256, write_json
from visual_simulation.ue.landmarks import _boards, _match, _post, _tape, prepare, score


def test_moving_board_is_read_from_ink_before_association():
    reader = PlateReader([{"id": 12}, {"id": 70}])
    image = np.full((512, 768), 160, np.uint8)
    image[124:304, 46:226] = cv.resize(cv.cvtColor(_plate(70), cv.COLOR_BGR2GRAY), (180, 180))
    row = {"kind": "target", "object_id": "70", "landmark": "BL"}
    for shift in (0, 351):
        seen = _boards(np.roll(image, shift, axis=1), reader)
        assert _match(row, seen) == pytest.approx([45.5 + shift, 303.5], abs=1)
        assert _match(dict(row, object_id="12"), seen) is None


@pytest.mark.parametrize("number", [70, 118])
def test_half_jpeg_and_full_edges_when_banner_merges_with_paper(number):
    """A dark background and a bright board defeat both the old masks."""
    reader = PlateReader([{"id": i} for i in range(1, 121)])
    image = np.full((540, 960), 25, np.uint8)
    image[:, :420] = 130
    ink = cv.resize(cv.cvtColor(_plate(number), cv.COLOR_BGR2GRAY), (162, 162))
    image[91:253, 470:632] = cv.convertScaleAbs(ink, alpha=.7, beta=43)
    jpeg = cv.imencode(".jpg", image, [cv.IMWRITE_JPEG_QUALITY, 92])[1]
    half = cv.imdecode(jpeg, cv.IMREAD_REDUCED_GRAYSCALE_2)
    assert not reader._plates(half, cv.threshold(half, 0, 255, cv.THRESH_OTSU)[1])
    assert not reader._plates(half, cv.inRange(half, 235, 255))
    assert set(reader.detect(jpeg)) == {number}
    seen = _boards(cv.imdecode(jpeg, cv.IMREAD_GRAYSCALE), reader)
    assert set(seen["half"]) == set(seen["read"]) == set(seen["target"]) == {number}
    corners = [[469.5, 90.5], [631.5, 90.5], [631.5, 252.5], [469.5, 252.5]]
    np.testing.assert_allclose(seen["target"][number], corners, atol=1)


def test_blank_panel_and_dark_scene_have_no_readable_number():
    reader = PlateReader([{"id": i} for i in range(1, 121)])
    image = np.full((480, 640), 2, np.uint8)
    for value in (2, 210, 254):
        image[200:300, 137:274] = value
        jpeg = cv.imencode(".jpg", image)[1]
        assert not reader.detect(jpeg)
        assert not _boards(cv.imdecode(jpeg, cv.IMREAD_GRAYSCALE), reader)["target"]


def test_tape_orientation_ambiguity_and_missing_contrast():
    image = np.full((850, 640), 62, np.uint8)
    image[:288, 150:177] = 6
    image[475:, 150:177] = 6
    edges = _tape(image, {})["line_end"]
    assert edges["start"] == pytest.approx([163., 287.5])
    assert edges["end"] == pytest.approx([163., 474.5])
    image[:214, 350:377] = 10
    assert "start" not in _tape(image, {})["line_end"]
    assert not _tape(np.full_like(image, 2), {})["line_end"]


def test_post_requires_one_measured_pair_and_corrects_recess():
    image = np.full((640, 540), 150, np.uint8)
    intrinsic = [[1000, 0, 270], [0, 1000, 320], [0, 0, 1]]
    image[48:76, 170:184] = 16
    assert "rack_end" not in _post(image, intrinsic)
    image[520:548, 170:184] = 16
    result = _post(image, intrinsic)
    assert result["slot_depth_m"] == pytest.approx(.5)
    uv = np.array([270, 320]) + (np.array([176.5, 383.5]) - [270, 320]) * .5 / .498
    assert result["rack_end"] == pytest.approx(uv)
    image[:, 300:314] = image[:, 170:184]
    assert _post(image, intrinsic) == {"ambiguous_slot_pairs": 2}


def _qt_probe(folder):
    """A small frozen audit with one deliberately off-centre reference."""
    rig = CameraRig("04")
    layout = load_layout(default_layout())
    pose = [-.443, .055, 1.25, 0., 0., 0.]
    matrix = rig.poses(pose)["down"]
    uv = pixels(rig.cameras["down"], matrix, [[-.25, 0., 0.]])[0]
    key = {"kind": "line_end", "object_id": "A01-L1", "aisle_id": "A01", "camera_id": "down"}
    row = dict(key, landmark="start", x_m=-.25, y_m=0, z_m=0)
    for ref in ("qt", "ue_model", "research"):
        row[ref + "_u"], row[ref + "_v"] = uv
    with (folder / "audit.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(row))
        writer.writeheader()
        writer.writerow(row)
    item = dict(key, pose_enu_flu=pose, T_world_camera=matrix.tolist(), point_labels=["start"])
    identity = {k: layout[k] for k in ("layout_id", "farm", "revision")}
    identity.update(mesh_version=2, layout_hash=layout_hash(layout))
    write_json(folder / "summary.json", dict(identity, audit_sha256=sha256(folder / "audit.csv"), samples=1,
                                             poses=[item], rig_hash=rig.rig_hash, native_glb_sha256="fixture"))
    return layout, identity


def test_frozen_reference_is_separate_and_missing_exposure_remains_in_denominator(tmp_path):
    layout, identity = _qt_probe(tmp_path)
    plan, ue, egl = (tmp_path / name for name in ("plan", "ue", "egl"))
    meta = prepare(tmp_path, layout, plan)
    source = json.loads((plan / "fixed.jsonl").read_text())
    assert meta["exposures"] == {"down": 1} and len(source["captures"]) == 1
    assert "A01-L1" not in json.dumps(source) and "research_u" not in json.dumps(source)
    native = tmp_path / "scene.json"
    write_json(native, dict(identity, pitch=.5, first_lip=.235, geometry_sha256="xyz", hall_hash="a", organ_hash="b"))
    ue.mkdir()
    egl.mkdir()
    (ue / "ue.rc").write_text("0")
    (ue / "delivery.jsonl").write_text("")
    write_json(egl / "bench.json", {"hall_sha256": "fixture", "payload_sha256": meta["payload_sha256"]})
    frame = np.full((1200, 1920), 140, np.uint8)
    frame[:441, 350:377] = 25
    name = "down_0000000.png"
    assert cv.imwrite(str(egl / name), frame)
    event = dict(source["captures"][0], frame=0, path=name, sha256=sha256(egl / name))
    (egl / "delivery.jsonl").write_text(json.dumps(event) + "\n")
    data = score(plan, ue, egl, native, tmp_path / "score")["method"]["direct"]
    assert data["expected"] == 1 and data["paired"] == 0
    assert data["ue"]["missing"] == 1 and data["ue"]["vs_research_px"] is None
    assert data["egl"]["measured"] == 1 and data["egl"]["vs_research_px"]["median"] > 600
    write_json(ue / "native.json", {"mesh_version": 3})
    with pytest.raises(ValueError, match="mesh_version"):
        score(plan, ue, egl, native, tmp_path / "wrong-mesh")
    write_json(ue / "native.json", {"geometry_sha256": "other"})
    with pytest.raises(ValueError, match="其他原生场景"):
        score(plan, ue, egl, native, tmp_path / "wrong-geometry")
    (plan / "fixed.bin").write_bytes(b"x")
    with pytest.raises(ValueError, match="fixed.bin"):
        score(plan, ue, egl, native, tmp_path / "invalid")
