"""Camera rig identity, installation, exposure timing and pixel-grid regressions.

These tests deliberately use no UE process, ROS graph or GPU.
"""

import json
import math
from copy import deepcopy

import numpy as np
import pytest

from visual_simulation.camera import camera_transform, load_camera
from visual_simulation.camera_rig import (
    CameraRig,
    ExposureClock,
    cameras,
    delivery,
    editable_rig,
    load_rig,
    readout,
    save_rig,
)
from visual_simulation.cameras import schema
from visual_simulation.cameras.examples import generate_examples, project
from visual_simulation.factory.rig import suspension

# A level vehicle facing east. All output coordinates and times use SI units.
LEVEL = [0., 0., 1.25, 0., 0., 0.]


@pytest.mark.parametrize("model", ["01", "03"])
def test_legacy_lenses_match_original_mount_and_leveller(model):
    """03 display geometry points right, while its legacy research gimbal still looks left."""
    rig = CameraRig(model)
    assert list(rig.cameras) == ["down", "gimbal"]
    refresh = load_camera()
    for key in ("width", "height", "K", "D", "T_fcu_camera"):
        assert rig.cameras["down"]["physical"][key] == refresh[key]
    gimbal = rig.cameras["gimbal"]
    assert gimbal["K"][0][0] == pytest.approx(960 / math.tan(math.radians(35)))
    assert gimbal["height"] == 1080 and gimbal["width"] == 1920
    for i, pose in enumerate((LEVEL, [1, -2, .75, .6, -.31, 1.57])):
        lenses = rig.poses(pose, i)
        rot, xyz = camera_transform(pose, np.eye(4))
        expected = rot @ suspension(pose, {}) @ np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]])
        np.testing.assert_allclose(lenses["gimbal"][:3, :3], expected, atol=1e-12)
        np.testing.assert_allclose(lenses["gimbal"][:3, 3], xyz + rot @ [0, .081, .016])
        np.testing.assert_allclose(lenses["down"][:3, 2], -rot[:, 2])


def test_fourth_camera_fixed_in_world_and_side_ids_match_model():
    rig = CameraRig("04-fixed")
    forward = rig.poses(LEVEL)
    backward = rig.poses([10, 1.2, 2.8, 0, 0, math.pi], 1.)
    np.testing.assert_array_equal(forward["gate"], backward["gate"])
    np.testing.assert_array_equal(forward["down"][:3, 2], [0, 0, -1])
    for name, sign, part in (("gimbal_left", 1, "gimbal2"), ("gimbal_right", -1, "gimbal")):
        assert rig.cameras[name]["mount_id"] == part
        np.testing.assert_allclose(forward[name][:3, 3], [.008, sign * .048, 1.352])
        np.testing.assert_allclose(forward[name][:3, 2], [0, sign, 0])
        np.testing.assert_allclose(backward[name][:3, 2], [0, -sign, 0], atol=1e-12)


def test_body_poses_use_recorded_rotations_without_advancing_joint_history():
    draft = editable_rig("04-fixed")
    # Chain a moving child mount and an installation error, both in the parent frame.
    child = np.eye(4)
    child[:3, 3] = [.02, .001, -.003]
    draft["mounts"].append({"mount_id": "child", "parent_id": "gimbal", "T_parent_mount": child.tolist()})
    draft["mounts"][1]["T_install_error"] = child.tolist()
    draft["instances"][2]["mount_id"] = "child"
    rig = CameraRig(draft)
    pose = [.12, -.9, 1.28, .24, -.12, .7]
    world = rig.poses(pose, 4., {"gimbal": [.06, .12]})
    body = rig.body_poses()
    assert set(body) == {"down", "gimbal_left", "gimbal_right"}
    assert abs(rig.gimbals["gimbal2"][2]) > 1e-3  # The cross term produces non-zero ZYX yaw.
    for name, optical in body.items():
        rotation, center = camera_transform(pose, optical)
        np.testing.assert_allclose(rotation, world[name][:3, :3], atol=1e-14)
        np.testing.assert_allclose(center, world[name][:3, 3], atol=1e-14)
    recorded = deepcopy(rig.gimbals)
    rig.poses(LEVEL, 5.)
    current = deepcopy(rig.gimbals)
    restored = rig.body_poses(recorded)
    assert rig.gimbals == current != recorded
    np.testing.assert_array_equal(restored["gimbal_right"], body["gimbal_right"])
    restored["gimbal_right"][:] = 0
    np.testing.assert_array_equal(rig.body_poses(recorded)["gimbal_right"], body["gimbal_right"])
    with pytest.raises(ValueError, match="云台"):
        rig.body_poses({"gimbal": [1., 2.]})


def test_parent_chain_and_motion_remain_separate_from_body():
    draft = editable_rig("04-fixed")
    draft["scene_parents"] = ["cart"]
    draft["mounts"][-1]["parent_id"] = "rail"
    rail = np.eye(4)
    rail[1, 3] = .4
    draft["mounts"].append({"mount_id": "rail", "parent_id": "cart", "T_parent_mount": rail.tolist()})
    rig = CameraRig(draft)
    with pytest.raises(ValueError, match="cart"):
        rig.poses(LEVEL)
    available = rig.poses(LEVEL, allow_missing=True)
    assert set(available) == {"down", "gimbal_left", "gimbal_right"}
    assert "cart" in rig.unavailable["gate"]
    cart = np.eye(4)
    cart[:3, 3] = [2., .1, .7]
    first = rig.poses(LEVEL, parents={"cart": cart})
    assert not rig.unavailable
    np.testing.assert_allclose(first["gate"][:3, 3], [.5, .5, 2.1])
    cart[0, 3] = 3.
    second = rig.poses(LEVEL, t=1., parents={"cart": cart})
    np.testing.assert_allclose(second["gate"][:3, 3], [1.5, .5, 2.1])
    np.testing.assert_array_equal(first["down"], second["down"])
    assert list(CameraRig(draft, "down").poses(LEVEL)) == ["down"]


def test_symmetric_gimbals_keep_independent_telemetry_and_optical_centers():
    rig = CameraRig("04-ue")
    views = rig.poses([0, 0, 1, .04, -.065, .02], 1.)
    left, right = rig.gimbals["gimbal"], rig.gimbals["gimbal2"]
    assert left == right and left is not right
    assert not np.array_equal(views["gimbal_left"], views["gimbal_right"])
    rig.poses(LEVEL, 1.1, {"gimbal2": [.1, -.1]})
    assert rig.gimbals["gimbal"] != rig.gimbals["gimbal2"]


def test_independent_gimbal_response_pause_and_checkpoint():
    draft = editable_rig()
    draft["mounts"][-1]["joint"].update(mode="manual", max_rate_rad_s=1., response_s=.05)
    rig = CameraRig(draft)
    initial = rig.poses(LEVEL)
    command = {"gimbal": [.9, 0]}
    changed = rig.poses(LEVEL, .1, command)
    np.testing.assert_array_equal(initial["down"], changed["down"])
    np.testing.assert_array_equal(initial["gimbal_left"], changed["gimbal_left"])
    assert rig.gimbals["gimbal"] == pytest.approx([.1, 0, 0])
    assert changed["gimbal_right"][2, 2] == pytest.approx(-math.sin(.1))
    assert changed["gimbal_right"][2, 3] == pytest.approx(1.352 - .017 * math.sin(.1))
    saved = rig.checkpoint()
    np.testing.assert_array_equal(rig.poses(LEVEL, .1)["gimbal_right"], changed["gimbal_right"])
    settled = rig.poses(LEVEL, 2., command)["gimbal_right"]
    assert rig.gimbals["gimbal"][0] == pytest.approx(math.pi / 6)
    with pytest.raises(ValueError, match="倒退"):
        rig.poses(LEVEL, .1)
    rig.restore(saved)
    np.testing.assert_array_equal(rig.poses(LEVEL, 2., command)["gimbal_right"], settled)
    with pytest.raises(ValueError, match="检查点"):
        CameraRig().restore(saved)


def test_camera_demand_and_dropped_views_do_not_set_the_gimbal_clock():
    """A brief tilt between two photos must affect the second one in every acquisition plan."""
    drive = [{"source_s": i/60, "pose": [0, 0, 1., tilt, 0, 0]}
             for i, tilt in enumerate((0., .2, 0., -.12, 0.))]
    each = CameraRig()
    for row in drive:
        expected = each.poses(row["pose"], row["source_s"])
    sparse = CameraRig()
    sparse.exposed_poses(drive[0]["pose"], 0., drive[:1])
    # Extra off-drive captures are allowed, even if none of their pixels are ever delivered.
    sparse.exposed_poses([0, 0, 1., -.5, 0, 0], .005, [])
    sparse.exposed_poses([0, 0, 1., .1, 0, 0], .025, drive[1:2])
    final = sparse.exposed_poses(drive[-1]["pose"], drive[-1]["source_s"], drive[2:])
    assert sparse.gimbals == each.gimbals
    assert sparse.gimbals["gimbal"][0] != 0
    for name in expected:
        np.testing.assert_array_equal(expected[name], final[name])
    with pytest.raises(ValueError, match="物理源"):
        sparse.exposed_poses(LEVEL, .1, [{"source_s": .2, "pose": LEVEL}])
    commanded = CameraRig()
    control = [{"source_s": 0., "pose": LEVEL, "commands": {"gimbal": [.12, 0]}}]
    anchored = commanded.exposed_poses(LEVEL, 0., control)
    held = commanded.exposed_poses(LEVEL, .005, [])
    np.testing.assert_array_equal(held["gimbal_right"], anchored["gimbal_right"])


def test_rolling_rates_follow_drive_history_across_long_gaps_and_replay():
    draft = editable_rig("04-fixed")
    for instance in draft["instances"]:
        if instance["camera_id"] in ("down", "gate", "gimbal_right"):
            instance["effects"] = {"rolling_shutter_s": .01}
    rig = CameraRig(draft)
    rig.poses(LEVEL)
    assert set(rig.rates) == {"down", "gate", "gimbal_right"}
    np.testing.assert_array_equal(rig.rates["down"], np.zeros(3))
    # Long idle interval followed by a short turn. Down optical +Z is world -Z.
    drive = [{"source_s": 3., "pose": LEVEL},
             {"source_s": 3.01, "pose": [*LEVEL[:5], .02]}]
    rig.exposed_poses(drive[1]["pose"], 3.01, drive)
    turn = rig.rates
    np.testing.assert_allclose(turn["down"], [0, 0, -2.], atol=1e-11)
    np.testing.assert_allclose(turn["gimbal_right"], [0, -2., 0], atol=1e-11)
    np.testing.assert_array_equal(turn["gate"], np.zeros(3))
    rig.exposed_poses([*LEVEL[:5], .015], 3.015, [])
    np.testing.assert_allclose(rig.rates["down"], [0, 0, 1.], atol=1e-10)
    saved = rig.checkpoint()
    rig.exposed_poses([*LEVEL[:5], .02], 3.01, [])
    np.testing.assert_array_equal(rig.rates["down"], turn["down"])
    rig.exposed_poses([*LEVEL[:5], .020001], 3.011, [])
    np.testing.assert_allclose(rig.rates["down"], [0, 0, -.001], atol=1e-10)
    rig.poses([*LEVEL[:5], .04], 3.02)
    np.testing.assert_allclose(rig.rates["down"], [0, 0, -2.], atol=1e-11)
    rig.restore(saved)
    np.testing.assert_allclose(rig.rates["down"], [0, 0, 1.], atol=1e-10)
    rig.poses([*LEVEL[:5], .04], 3.02)
    np.testing.assert_allclose(rig.rates["down"], [0, 0, -2.], atol=1e-11)
    np.testing.assert_allclose(turn["down"], [0, 0, -2.], atol=1e-11)
    rig.reset()
    assert not rig.rates


def test_initial_angle_and_static_install_bias_do_not_enter_estimator():
    draft = editable_rig()
    draft["mounts"][1]["joint"]["home_rad"] = [.2, 0.]
    bias = np.eye(4)
    bias[0, 3] = .003
    draft["mounts"][0]["T_install_error"] = bias.tolist()
    rig = CameraRig(draft)
    poses = rig.poses(LEVEL)
    assert rig.gimbals["gimbal2"] == pytest.approx([.2, 0, 0])
    assert poses["down"][0, 3] == pytest.approx(.110)
    assert rig.cameras["down"]["algorithm"]["T_fcu_camera"][0][3] == pytest.approx(.107)


def test_crop_resize_and_independent_calibration():
    draft = editable_rig()
    k = np.array(draft["profiles"][0]["K"])
    bias = k.copy()
    bias[0, 0] *= 1.1
    draft["instances"][0].update(crop=[80, 100, 1600, 1000], output_size=[800, 500],
                                 algorithm={"K": bias.tolist()})
    down = cameras(draft)["down"]
    assert down["width"] == 800 and down["height"] == 500
    assert down["K"][0][0] == pytest.approx(k[0, 0] / 2)
    assert down["algorithm"]["K"][0][0] == pytest.approx(bias[0, 0] / 2)
    assert down["K"][0][2] == pytest.approx((k[0, 2] - 80 + .5) / 2 - .5)
    assert down["K"][1][2] == pytest.approx((k[1, 2] - 100 + .5) / 2 - .5)
    assert down["D"] == down["algorithm"]["D"] == [0] * 5
    assert down["physical"]["D"] == load_camera()["D"]
    draft["instances"][0].update(output_mode="raw")
    raw = cameras(draft)["down"]
    assert raw["D"] == raw["algorithm"]["D"] == load_camera()["D"]
    raw["algorithm"]["D"][0] = 0
    assert raw["D"] == raw["physical"]["D"] == load_camera()["D"]


def test_declared_focal_length_and_measured_intrinsic_priority():
    draft = editable_rig()
    lens = draft["profiles"][1]
    lens["hfov_deg"] = 75
    with pytest.warns(UserWarning, match="采用 K"):
        assert cameras(draft)["gimbal_left"]["K"] == lens["K"]
    del lens["K"]
    assert cameras(draft)["gimbal_left"]["K"][0][0] == pytest.approx(960 / math.tan(math.radians(37.5)))
    del lens["hfov_deg"]
    lens.update(sensor_width_mm=6, focal_length_mm=4)
    assert cameras(draft)["gimbal_left"]["K"][0][0] == pytest.approx(1280)


def test_effective_film_width_and_ev_are_per_instance():
    draft = editable_rig()
    draft["profiles"][1]["sensor_width_mm"] = 6.4
    draft["instances"][1].update(crop=[480, 0, 960, 1080], output_size=[480, 540], reference_ev=-7.65)
    selected = cameras(draft)
    assert selected["down"]["reference_ev"] == -7.9
    assert selected["gimbal_right"]["reference_ev"] == -8.65
    assert selected["gimbal_left"]["reference_ev"] == -7.65
    assert selected["gimbal_left"]["sensor_width_mm"] == 3.2
    assert selected["gimbal_right"]["sensor_width_mm"] == 6.4


def test_round_trip_reorder_and_reject_stale_snapshots(tmp_path):
    draft = editable_rig("04-fixed")
    snapshot = save_rig(draft, tmp_path / "camera_rig.json")
    assert snapshot == load_rig(tmp_path / "camera_rig.json")
    original = cameras(snapshot)
    for key in ("profiles", "mounts", "instances"):
        draft[key].reverse()
    assert cameras(draft) == original
    assert load_rig(draft)["rig_hash"] == snapshot["rig_hash"]
    # UE stores JSON numbers as doubles, including integer source fields.
    as_doubles = json.loads(json.dumps(snapshot), parse_int=float)
    assert load_rig(as_doubles)["rig_hash"] == snapshot["rig_hash"]
    reduced = json.loads(json.dumps(snapshot), parse_float=lambda x: float(format(float(x), ".15g")))
    reduced["resolved"].reverse()
    assert load_rig(reduced)["rig_hash"] == snapshot["rig_hash"]
    altered = deepcopy(snapshot)
    altered["resolved"][0]["D"][2] = 1
    with pytest.raises(ValueError, match="resolved"):
        load_rig(altered)
    altered = deepcopy(snapshot)
    altered["mounts"][0]["T_parent_mount"][0][3] += .001
    with pytest.raises(ValueError, match="resolved|rig_hash"):
        load_rig(altered)
    snapshot["rig_hash"] = "e" * 64
    with pytest.raises(ValueError, match="rig_hash"):
        load_rig(snapshot)


def test_add_remove_and_disable_preserve_ids_and_paths():
    draft = editable_rig("04-fixed")
    old = cameras(draft)
    for key in ("gate", "gimbal_left", "gimbal_right"):
        draft["instances"] = [row for row in draft["instances"] if row["camera_id"] != key]
        del old[key]
        assert cameras(draft) == old
    draft = editable_rig("04-fixed")
    gate = draft["instances"][-1]
    gate["enabled"] = False
    assert "gate" not in cameras(draft)
    with pytest.raises(ValueError, match="gate"):
        cameras(draft, "gate")
    with pytest.raises(ValueError, match="both"):
        cameras(draft, "both")
    gate["required"] = True
    with pytest.raises(ValueError, match="必需相机"):
        cameras(draft)
    assert list(cameras(draft, "down,gimbal_right")) == ["down", "gimbal_right"]


def test_frozen_run_ignores_later_edits_and_known_unselected_joint():
    draft = editable_rig()
    rig = CameraRig(draft, "down")
    digest = rig.rig_hash
    draft["instances"][0]["enabled"] = False
    rig.cameras["down"]["K"][0][0] = 1.
    rig.snapshot["mounts"][0]["T_parent_mount"][0][3] = -.5
    assert rig.cameras["down"]["K"] == load_camera()["K"]
    assert load_rig(rig.snapshot)["rig_hash"] == digest
    assert rig.poses(LEVEL, commands={"gimbal": [.1, 0]})["down"][0, 3] == .107


def test_one_mount_edit_propagates_to_04_variants_but_not_exchange_snapshots(tmp_path, monkeypatch):
    """Move one pivot by 3 mm in the standard file, then regenerate the portable presets."""
    keys = ("04", "04-ue", "04-fixed")
    old = save_rig("04-ue", tmp_path / "previous.json")
    before = cameras(old)
    for key in keys:
        (tmp_path / key).mkdir()
        relative = f"{key}/camera_rig.json"
        (tmp_path / relative).write_bytes((schema.CAMERAS / relative).read_bytes())
    monkeypatch.setattr(schema, "CAMERAS", tmp_path)
    path = tmp_path / "04/camera_rig.json"
    draft = json.loads(path.read_bytes())
    mount = next(row for row in draft["mounts"] if row["mount_id"] == "gimbal2")
    mount["T_parent_mount"][0][3] += .003
    path.write_text(json.dumps(draft))
    for key in keys:
        published = save_rig(key, tmp_path / f"{key}.json")
        assert "base" not in published and mount in published["mounts"]
        assert published["profiles"] == draft["profiles"]
        current = cameras(published)
        original_x = before["gimbal_left"]["physical"]["T_fcu_camera"][0][3]
        assert current["gimbal_left"]["physical"]["T_fcu_camera"][0][3] == pytest.approx(original_x + .003)
        assert current["gimbal_right"] == before["gimbal_right"]
        assert current["down"]["exposure_us"] == (2564.884 if key == "04-ue" else 8333.333)
    assert load_rig(tmp_path / "previous.json") == old
    assert load_rig("04-ue")["rig_hash"] != old["rig_hash"]


@pytest.mark.parametrize(("field", "replacement", "error"), [
    ("camera_id", "gimbal_right", "重复"),
    ("physical", {"width": 1280}, "分辨率"),
    ("algorithm", {"height": 1080}, "分辨率"),
    ("outputs", {"path": "../private"}, "路径"),
    ("outputs", {"path": "gimbal_left"}, "重复"),
    ("outputs", {"codec": "unknown"}, "编码"),
    ("T_mount_camera", np.diag([1, 1, -1, 1]).tolist(), "右手"),
    ("exposure_us", 40000, "曝光时间"),
    ("phase_ns", 1.4, "phase_ns"),
    ("reference_ev", math.inf, "reference_ev"),
    ("width", 640, "分辨率"),
    ("sensor", "gimbal", "传输协议"),
    ("effects", {"drop": 1.1}, "drop"),
    ("effects", {"rolling_shutter_s": 1}, "逐行"),
    ("effects", {"jitter_s": math.nan}, "jitter_s"),
])
def test_invalid_instance(field, replacement, error):
    draft = editable_rig()
    draft["instances"][0][field] = replacement
    with pytest.raises(ValueError, match=error):
        load_rig(draft)


def test_exact_absolute_slots_phase_pause_and_inactive_consumers():
    clock = ExposureClock({"a": {"fps": 29.97, "phase_ns": 123}, "b": {"fps": 60, "sync_group": "g"}},
                          group_origins={"g": 456})
    assert clock.due(0) == []
    assert clock.due(456) == [{"camera_id": "a", "seq": 0, "exposure_ns": 123},
                              {"camera_id": "b", "seq": 0, "exposure_ns": 456}]
    assert clock.due(456) == []
    assert clock.due(1_000_000_000, active=[]) == []
    assert clock.unsubscribed == {"a": 29, "b": 59}
    assert clock.due(1_000_000_456)[0] == {"camera_id": "b", "seq": 60, "exposure_ns": 1_000_000_456}
    assert clock.time_ns("a", 2997) == 100_000_000_123
    with pytest.raises(ValueError, match="seek"):
        clock.due(1_000)
    session_id = clock.session_id
    clock.seek(100_000_000_123)
    assert clock.session_id != session_id
    assert clock.due(100_000_000_123) == [{"camera_id": "a", "seq": 2997, "exposure_ns": 100_000_000_123}]


def test_stationary_noise_and_motion_readout_are_reproducible():
    draft = editable_rig()
    draft["instances"][0].update(output_size=[160, 100])
    lens = cameras(draft)["down"]
    image = np.full((100, 160, 3), 120, np.uint8)
    image[:, 78:82] = 240
    original = image.copy()
    assert readout(image, lens, 0) is image
    lens["effects"].update(delay_s=.03, jitter_s=.01, drop=.4, noise_std=4)
    assert delivery(lens, 1) == delivery(lens, 1)
    delays = [delivery(lens, t) for t in range(100)]
    assert all(20_000_000 <= delay <= 40_000_000 for delay, _ in delays)
    assert 0 < sum(lost for _, lost in delays) < 100
    noisy = readout(image, lens, 2)
    np.testing.assert_array_equal(noisy, readout(image, lens, 2))
    assert not np.array_equal(noisy, readout(image, lens, 3))
    lens["effects"].update(noise_std=0, rolling_shutter_s=.02)
    np.testing.assert_array_equal(readout(image, lens, 4, [0, 0, 0]), image)
    with pytest.raises(ValueError, match="角速度"):
        readout(image, lens, 4)
    for distortion in (lens["D"], lens["physical"]["D"]):
        lens["D"] = distortion
        moving = readout(image, lens, 4, [0, 4, 0])
        assert moving[0, :, 0].argmax() > 80
        assert moving[-1, :, 0].argmax() < 78
    np.testing.assert_array_equal(image, original)


def test_examples_cover_both_timing_profiles_and_visible_sides(tmp_path):
    summary = generate_examples(tmp_path)
    assert set(summary["invalid"]) == {"duplicate", "parent", "cycle", "resolution", "legacy", "required"}
    assert summary["04"] == {"down": 300, "gimbal_left": 300, "gimbal_right": 300}
    assert summary["04-mixed"] == {"down": 600, "gimbal_left": 300, "gimbal_right": 300}
    assert load_rig(tmp_path / "04-ue/camera_rig.json") == load_rig("04-ue")
    for key in ("04", "04-mixed"):
        events = [json.loads(line) for line in (tmp_path / key / "schedule.jsonl").read_text().splitlines()]
        assert all(e["exposure_ns"] == round(e["frame"] * 1e9 / 60) for e in events)
        for name, count in summary[key].items():
            assert [e["seq"] for e in events if e["camera_id"] == name] == list(range(count))
    cases = json.loads((tmp_path / "projection.json").read_text())["cases"]
    rest, _, _, turned, right = cases
    for camera, target in (("gimbal_left", "left17"), ("gimbal_right", "right38")):
        assert all(rest["pixels"][camera][target])
        assert not any(turned["pixels"][camera][target])
    assert all(turned["pixels"]["gimbal_left"]["right38"])
    assert all(turned["pixels"]["gimbal_right"]["left17"])
    assert rest["pixels"]["down"] == right["pixels"]["down"]
    np.testing.assert_allclose(rest["pixels"]["gimbal_left"]["left17"], right["pixels"]["gimbal_left"]["left17"])
    assert rest["pixels"]["gimbal_right"] != right["pixels"]["gimbal_right"]
    lens = cameras()["down"]
    center = project(lens, rest["T_world_camera"]["down"], [[.007, 0., 0.]])
    np.testing.assert_allclose(center[0], [lens["K"][0][2], lens["K"][1][2]])
