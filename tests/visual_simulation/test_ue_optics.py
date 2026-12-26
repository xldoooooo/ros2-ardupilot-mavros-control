"""Offline camera checks with project prints, known PnP inputs and synthetic frame lag."""

import hashlib
import json
from pathlib import Path

import cv2 as cv
import numpy as np
import pytest

from visual_simulation.camera import (
    Projection,
    Renderer,
    camera_transform,
    image_camera,
    load_camera,
)
from visual_simulation.camera_rig import CameraRig
from visual_simulation.cameras.schema import editable_rig
from visual_simulation.inspection_media.gimbal import _plate
from visual_simulation.inspection_plan import pixels, plate_corners, pose
from visual_simulation.scene import load_scene, tag_corners
from visual_simulation.ue.optics import _detail, _fcu, evaluate


def _states(folder, poses):
    path = folder / "flight.jsonl"
    rows = [{"frame": i, "t": i / 60, "pose": p} for i, p in poses.items()]
    path.write_text("".join(json.dumps(row) + "\n" for row in rows))
    return path


def test_pnp_inverts_rotated_camera_and_lever_arm():
    lens = image_camera(load_camera(), {"rectify": True, "residual_px": 0})
    tag = load_scene("strawberry_fuyang")["configured_tags"][2]
    pose = [20.41, 0.03, 1.5, 0.07, -0.15, 1.1]
    measured = Projection(pose, lens, 0).project(tag_corners(tag))
    axes, position = _fcu(measured, tag, lens)
    expected, _ = camera_transform(pose, np.eye(4))
    np.testing.assert_allclose(axes, expected, atol=1e-7)
    np.testing.assert_allclose(position, pose[:3], atol=1e-7)


def test_pose_mismatch_and_missed_tag_zero_are_visible(tmp_path):
    lens = image_camera(load_camera(), {"rectify": True, "residual_px": 0})
    renderer = Renderer("strawberry_fuyang", lens)
    pose = [-0.1, 0, 1.25, 0, 0, np.pi / 2]
    image = renderer.render(pose)
    # Keep the observed image unchanged but move the scorer's reference by 5 cm.
    shifted = [-0.05, *pose[1:]]
    path = _states(tmp_path, {0: pose, 1: shifted, 2: pose, 3: [6, 0, 1, 0, 0, 0]})
    for i in range(4):
        assert cv.imwrite(str(tmp_path / f"down_{i:06d}.png"), image if i < 2 else np.zeros_like(image))
    result = evaluate(path, tmp_path)["down"]["native"]
    assert (result["full"], result["detected"]) == (3, 2)
    assert result["detection_rate"] == pytest.approx(2 / 3)
    assert result["position_error_mm"]["samples"] == 2
    first, moved, missed, absent = result["rows"]
    assert first["ids"] == [0]
    assert max(first["tags"][0]["corner_error_px"]) < 1
    assert first["tags"][0]["measured_px"] == moved["tags"][0]["measured_px"]
    assert moved["tags"][0]["position_error_mm"] == pytest.approx(50, abs=first["tags"][0]["position_error_mm"])
    assert "measured_px" not in missed["tags"][0] and not absent["tags"]


def test_history_uses_paired_source_interval_and_skips_static_images(tmp_path):
    rebuilt = tmp_path / "tsr"
    rebuilt.mkdir()
    states = _states(tmp_path, {i: [0] * 6 for i in (8, 10, 16, 18, 20)})
    first = np.full((1080, 1920), 40, "u1")
    first[:, :250] = 160
    second = np.roll(first, 160, axis=1)
    # Add a constant exposure bias as well as a known quarter-frame mixture.
    mixture = cv.addWeighted(second, 0.75, first, 0.25, 7)
    for i in (8, 10, 16, 18, 20):
        name = f"gimbal_{i:06d}.png"
        assert cv.imwrite(str(tmp_path / name), first if i == 8 else second)
        if i != 20:
            assert cv.imwrite(str(rebuilt / name), first if i == 8 else mixture)
    result = evaluate(states, tmp_path, rebuilt, step=2)
    paired = result["gimbal"]["paired"]
    assert paired["native_only"] == [20] and paired["frames"] == 4
    assert paired["history_fraction"]["samples"] == 1
    assert paired["history_fraction"]["median"] == pytest.approx(0.25)
    assert result["down"]["native"]["detection_rate"] is None
    assert result["down"]["paired"]["history_fraction"] is None


def test_missing_pose_and_resized_camera_cannot_be_scored(tmp_path):
    path = _states(tmp_path, {1: [0] * 6})
    image = tmp_path / "down_000002.png"
    assert cv.imwrite(str(image), np.zeros((120, 192), "u1"))
    with pytest.raises(ValueError, match="缺少同号"):
        evaluate(path, tmp_path)
    image.rename(tmp_path / "down_000001.png")
    with pytest.raises(ValueError, match="1920×1200"):
        evaluate(path, tmp_path)


def test_raw_jpeg_ledger_and_egl_seq_share_source_frame_without_reencoding(tmp_path):
    """One source slot has no picture on either side. Do not drop it from tag rates."""
    native, egl = tmp_path / "ue", tmp_path / "egl"
    native.mkdir()
    egl.mkdir()
    config = editable_rig("04")
    config["instances"][0]["output_mode"] = "raw"
    rig = CameraRig(config)
    (native / "camera_rig.json").write_text(json.dumps(rig.snapshot))
    position = [-.08, .12, 1.25, 0., 0., 0.]
    renderer = Renderer("strawberry_fuyang", rig.cameras["down"]["physical"])
    _, data = cv.imencode(".jpg", renderer.render(position))
    source = tmp_path / "source.jsonl"
    states = [{"frame": 120 + 2 * i, "t": i / 30, "pose": position} for i in range(3)]
    source.write_text("".join(json.dumps(row) + "\n" for row in states))
    for folder, filename in ((native, "down_000120.jpg"), (egl, "down_0000000.jpg")):
        (folder / filename).write_bytes(data)
        event = {**states[0], "seq": 0, "camera_id": "down", "path": filename, "rectified": False,
                 "rig_hash": rig.rig_hash, "layout_hash": "legacy-fuyang-v1", "exposure_ns": 0,
                 "jpeg_bytes": len(data), "sha256": hashlib.sha256(data).hexdigest()}
        rows = [event]
        if folder == native:
            extra = dict(event, **states[1], seq=1, path="down_000122.jpg", exposure_ns=33333333)
            (folder / extra["path"]).write_bytes(data)
            rows.insert(0, extra)  # Delivery order differs from source order.
        (folder / "delivery.jsonl").write_text("".join(json.dumps(row) + "\n" for row in rows))
    output = tmp_path / "png"
    result = evaluate(source, native, sensors="down", count=3, egl=egl, decoded=output)
    lens = result["calibration"]["down"]
    assert lens["output_mode"] == "raw" and any(lens["D"]) and lens["D"] == lens["algorithm"]["D"]
    first = result["down"]["native"]
    assert first["detected"] == first["frames"] == 2 and first["full"] == first["expected"] == 3
    assert first["corner_error_px"]["max"] < 1
    assert first["missing"] == [124] and result["down"]["egl"]["missing"] == [122, 124]
    paired = result["down"]["paired_egl"]
    assert paired["native_only"] == [122] and paired["both_missing"] == [124]
    assert paired["rows"][0]["frame"] == 120 and paired["mae_gray"]["max"] == 0
    assert paired["matched_delta_px"]["samples"] == 4 and paired["matched_delta_px"]["max"] == 0
    decoded = cv.imread(str(output / "egl/down_000120.png"))
    np.testing.assert_array_equal(decoded, cv.imdecode(data, cv.IMREAD_COLOR))
    assert (output / "manifest.jsonl").read_text().count('"encoding": "jpeg"') == 3
    assert (egl / "down_0000000.jpg").read_bytes() == data.tobytes()


@pytest.mark.parametrize(("change", "error"), [
    ({"layout_hash": "other"}, "layout_hash"), ({"rig_hash": "other"}, "rig_hash"),
    ({"rectified": False}, "rectified"), ({"sha256": "incorrect"}, "SHA-256"),
    ({"jpeg_bytes": 1}, "字节数"), ({"t": 0.5}, "时刻"), ({"path": "../other.jpg"}, "越过"),
    ({"T_world_camera": np.eye(4).tolist()}, "光轴"),
])
def test_archive_identity_and_integrity(tmp_path, change, error):
    path = _states(tmp_path, {0: [-.1, 0, 1.25, 0., 0., 0.]})
    # Legacy ledgers use sensor and omit path. Identity checks apply when supplied.
    event = {"sensor": "down", "frame": 0, "t": 0., **change}
    (tmp_path / "delivery.jsonl").write_text(json.dumps(event) + "\n")
    (tmp_path / "down_000000.jpg").write_bytes(b"test")
    with pytest.raises(ValueError, match=error):
        evaluate(path, tmp_path)


@pytest.mark.parametrize("ledger", ["native.json", "delivery.json", "bench.json", "delivery.jsonl", "flight.jsonl"])
def test_score_rejects_mixed_mesh_revisions_before_reading_images(tmp_path, ledger, monkeypatch):
    world = {"crop": {"mesh_version": 3, "site": "fuyang"}, "layout": {}}
    scene = {"layout_hash": "same-layout", "world": world}
    monkeypatch.setattr("visual_simulation.ue.optics.load_scene", lambda _: scene)
    source = _states(tmp_path, {0: [0]*6})
    (tmp_path / "native.json").write_text(json.dumps({"mesh_version": 3}))
    data = {"mesh_version": 2}
    if ledger in ("delivery.json", "bench.json"):
        data = {"recorded_source": data}
    elif ledger.endswith(".jsonl"):
        data.update(camera_id="down", frame=0, pose=[0]*6, t=0)
    (tmp_path / ledger).write_text(json.dumps(data) + "\n")
    with pytest.raises(ValueError, match="mesh_version"):
        evaluate(source, tmp_path, camera_rig="04", sensors="down")


def test_reversed_aisle_matches_the_actual_print_on_each_side(tmp_path):
    layout = Path(__file__).resolve().parents[2] / "visual_simulation/layouts/pair-reverse-lettuce.json"
    scene = load_scene(layout)
    waypoint = next(w for w in scene["waypoints"] if w["inspection"])
    position = pose(waypoint)
    rig = CameraRig("04")
    transforms = rig.poses(position)
    source = _states(tmp_path, {0: position})
    for target in scene["world"]["targets"][:2]:
        name = target["camera_id"]
        corners = pixels(rig.cameras[name], transforms[name], plate_corners(target))
        origin = np.float32([[0, 0], [350, 0], [350, 300], [0, 300]])
        warp = cv.getPerspectiveTransform(origin, corners.astype("f"))
        image = cv.warpPerspective(_plate(target["id"]), warp, (1920, 1080), borderValue=(72, 72, 72))
        assert cv.imwrite(str(tmp_path / f"{name}_000000.png"), image)
    result = evaluate(source, tmp_path, camera_rig="04", layout=layout)
    for name, face in (("gimbal_left", "south"), ("gimbal_right", "north")):
        side = result[name]["native"]
        assert side["detected"] == side["full"] == 1
        assert side["detected_ids"] == [waypoint["target_ids"][name]]
        assert side["rows"][0]["plates"][0]["face"] == face
        assert side["panel_error_px"]["max"] < 2


def test_physical_installation_error_does_not_calibrate_the_detector(tmp_path):
    """A real 50 mm shift belongs to projection truth, never to the PnP lever arm."""
    config = editable_rig("04")
    shifted = np.eye(4)
    shifted[0, 3] = .05
    config["mounts"][0]["T_install_error"] = shifted.tolist()
    config["instances"][0]["camera_id"] = "nav_front"
    rig = CameraRig(config)
    camera = rig.cameras["nav_front"]
    position = [-.15, 0, 1.25, 0., 0., 0.]
    source = _states(tmp_path, {101: position})
    physical = dict(camera["physical"], D=camera["D"])
    rendered = Renderer("strawberry_fuyang", physical).render(position)
    assert cv.imwrite(str(tmp_path / "nav_front_000101.png"), rendered)
    result = evaluate(source, tmp_path, camera_rig=config, sensors="nav_front")["nav_front"]["native"]
    assert result["corner_error_px"]["max"] < 1
    assert result["position_error_mm"]["median"] == pytest.approx(50, abs=3)


def test_detail_rejects_linear_illumination_and_tracks_a_known_checkerboard():
    slope = np.arange(25, dtype=np.uint8).reshape(5, 5) + 100
    before, after = {}, {}
    previous = _detail(slope, before, None)
    checker = (1 - (np.indices(slope.shape).sum(axis=0) % 2) * 2) * 10
    _detail((slope + checker).astype("u1"), after, previous)
    assert before["detail_rms_gray"] == 0
    assert after["detail_rms_gray"] == after["detail_change_rms_gray"] == 20
    assert after["frame_change_rms_gray"] == 10
