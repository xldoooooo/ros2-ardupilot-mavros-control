"""AprilTag-Odin 配置、SE(3)、同步、稳健估计与 extnav 数学回归测试。"""

from __future__ import annotations

import configparser
import importlib.util
import json
import math
import subprocess
import shutil
from dataclasses import replace
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pytest
import yaml
from correction_service.camera_process import LensControls, parse_v4l2_control_value
from correction_service.detector import AprilTagDetector
from correction_service.estimator import CorrectionEstimator, CorrectionSample
from correction_service.geometry import (
    compute_planar_correction,
    configured_tag_from_standard,
    homogeneous,
    planar_transform,
    project_fcu_reference_pose,
    rotation_z,
    world_tag_transform,
)
from correction_service.journal import JobJournal

from correction_service.config import load_config, save_tag_config

# Source configuration baseline copied into temporary test profiles.
PROJECT_ROOT = Path(__file__).resolve().parents[2]
CONFIG_DIR = PROJECT_ROOT / "config" / "aircraft" / "simulation" / "correction"


@pytest.mark.parametrize("aircraft_id", ["simulation", "uav001", "uav002", "uav003"])
def test_aircraft_correction_configs_are_complete(aircraft_id: str) -> None:
    """Each aircraft owns one directly readable correction configuration."""
    required = {"camera.conf", "intrinsics.yaml", "extrinsics.yaml", "lens.conf",
                "general_settings.yaml", "tag_pose.csv"}
    profile = PROJECT_ROOT / "config" / "aircraft" / aircraft_id / "correction"
    assert required <= {path.name for path in profile.iterdir()}
    shared = yaml.safe_load((profile.parent / "odin_extrinsics.yaml").read_text())
    parameters = shared["/**"]["ros__parameters"]
    config = load_config(profile)
    assert config.config_dir == profile
    assert np.allclose(config.fcu_reference.lever_arm_m,
                       [parameters[f"odin_{axis}"] for axis in "xyz"])


def test_shared_odin_geometry_changes_reference_and_fingerprint(tmp_path: Path) -> None:
    """Odin source edits affect correction geometry and invalidate saved windows."""
    root = tmp_path / "correction"
    shutil.copytree(CONFIG_DIR, root)
    odin_path = tmp_path / "odin_extrinsics.yaml"
    shutil.copy2(CONFIG_DIR.parent / "odin_extrinsics.yaml", odin_path)
    before = load_config(root)
    odin = yaml.safe_load(odin_path.read_text())
    odin["/**"]["ros__parameters"]["odin_x"] = float(before.fcu_reference.lever_arm_m[0]) + 0.12
    odin_path.write_text(yaml.safe_dump(odin))
    after = load_config(root)
    expected_lever = before.fcu_reference.lever_arm_m.copy()
    expected_lever[0] += 0.12
    assert np.allclose(after.fcu_reference.lever_arm_m, expected_lever)
    assert after.config_fingerprint != before.config_fingerprint
    odin_path.unlink()
    with pytest.raises(ValueError, match="odin_extrinsics.yaml"):
        load_config(root)


def test_dictionary_audit_uses_installed_opencv_without_touching_csv(tmp_path, monkeypatch, capsys):
    """预检只读，未引用的越界码提示即可，所需目标缺失或字典不可用才拒绝。"""
    import os
    import sys
    from types import SimpleNamespace

    from correction_service.tag_dictionary import dictionary_ids, main

    path = tmp_path / "tag_pose.csv"
    original = b"tag_id,x,y,z,yaw_deg,size_m\n586,0,0,0,0,0.2\n587,0,0,0,0,0.2\n"
    path.write_bytes(original)
    assert dictionary_ids() == range(587)
    check = subprocess.run(
        [sys.executable, "-m", "correction_service.tag_dictionary", str(path), "586"],
        cwd=PROJECT_ROOT, env={**os.environ, "PYTHONPATH": "correction_service"},
        capture_output=True, text=True, check=True,
    )
    assert "587" in check.stdout
    assert main([str(path), "587"]) != 0
    assert main([str(path), "585"]) != 0
    dictionary_ids.cache_clear()
    try:
        monkeypatch.setattr(cv2.aruco, "getPredefinedDictionary", lambda _: SimpleNamespace(bytesList=[1]))
        assert dictionary_ids() == range(1)
        dictionary_ids.cache_clear()
        monkeypatch.delattr(cv2, "aruco")
        assert main([str(path), "586"]) != 0
        assert "字典不可用" in capsys.readouterr().out
    finally:
        dictionary_ids.cache_clear()
    assert path.read_bytes() == original


def test_config_snapshot_never_hashes_new_intrinsics_with_old_geometry(tmp_path, monkeypatch):
    """解析内参后外部改焦距，单次加载的内存和指纹必须仍属于同一份输入。"""
    from correction_service import config as settings

    root = tmp_path / "correction"
    shutil.copytree(CONFIG_DIR, root)
    shutil.copy2(CONFIG_DIR.parent / "odin_extrinsics.yaml", tmp_path / "odin_extrinsics.yaml")
    before = load_config(root)
    read_intrinsics = settings._load_intrinsics

    def edit_during_load(*args, **kwargs):
        """在校验内参和形成整个档案指纹之间触发外部修改。"""
        calibration = read_intrinsics(*args, **kwargs)
        path = root / "intrinsics.yaml"
        values = yaml.safe_load(path.read_text())
        values["camera_matrix"]["data"][0] += 1.
        path.write_text(yaml.safe_dump(values))
        return calibration

    with monkeypatch.context() as patch:
        patch.setattr(settings, "_load_intrinsics", edit_during_load)
        snapshot = load_config(root)
    after = load_config(root)
    assert np.array_equal(snapshot.intrinsics.camera_matrix, before.intrinsics.camera_matrix)
    assert snapshot.config_fingerprint == before.config_fingerprint != after.config_fingerprint
    assert snapshot.intrinsics.camera_matrix[0, 0] != after.intrinsics.camera_matrix[0, 0]


@pytest.mark.parametrize("edit", ["intrinsics", "concurrent_csv"])
def test_tag_save_rechecks_external_changes_before_replace(tmp_path, monkeypatch, edit):
    """服务运行期间外部改配置或在临时文件写满时另存 Tag，不允许用旧内存覆盖。"""
    import os

    root = tmp_path / "correction"
    shutil.copytree(CONFIG_DIR, root)
    shutil.copy2(CONFIG_DIR.parent / "odin_extrinsics.yaml", tmp_path / "odin_extrinsics.yaml")
    config = load_config(root)
    path = root / "tag_pose.csv"
    original = path.read_bytes()
    external = b"tag_id,x,y,z,yaw_deg,size_m\n7,1,0,0,0,0.1\n"
    if edit == "intrinsics":
        calibration = root / "intrinsics.yaml"
        values = yaml.safe_load(calibration.read_text())
        values["camera_matrix"]["data"][0] += 1.
        calibration.write_text(yaml.safe_dump(values))
    else:
        sync = os.fsync

        def concurrent_save(fd):
            """在同目录临时文件完成写入后保存外部编辑。"""
            sync(fd)
            path.write_bytes(external)

        monkeypatch.setattr(os, "fsync", concurrent_save)
    with pytest.raises(ValueError, match="重新加载"):
        save_tag_config(config, "tag_id,x,y,z,yaw_deg,size_m\n5,1,0,0,0,0.1\n")
    assert path.read_bytes() == (original if edit == "intrinsics" else external)
    assert not list(root.glob(".tag_pose-*"))


def test_tag_writers_cannot_both_replace_the_same_snapshot(tmp_path, monkeypatch):
    """两个写入者使用同一旧快照，只有首个可提交；角度单位往返也不应重写原文。"""
    import os
    import threading
    from concurrent.futures import ThreadPoolExecutor

    from correction_service.config import format_tag_csv, parse_tag_csv

    root = tmp_path / "correction"
    shutil.copytree(CONFIG_DIR, root)
    shutil.copy2(CONFIG_DIR.parent / "odin_extrinsics.yaml", tmp_path / "odin_extrinsics.yaml")
    path = root / "tag_pose.csv"
    original = "tag_id,x,y,z,yaw_deg,size_m\n4,1,0,0,1.5,0.2\n"
    path.write_text(original)
    config = load_config(root)
    # 编辑器读取及提交时各规范化一次。
    display = format_tag_csv(config.tags)
    assert save_tag_config(config, display) is config
    submit = format_tag_csv(parse_tag_csv(display))
    assert save_tag_config(config, submit) is config
    assert path.read_text() == original
    ready = threading.Barrier(2, timeout=5.)
    sync = os.fsync

    def align_writers(fd):
        """两份临时文件都准备好后才让任意一方提交。"""
        sync(fd)
        ready.wait()

    def save(tag):
        """与另一写入者共用原始指纹。"""
        try:
            return save_tag_config(config, f"tag_id,x,y,z,yaw_deg,size_m\n{tag},0,0,0,0,0.2\n")
        except ValueError as exc:
            assert "重新加载" in str(exc)
            return None

    monkeypatch.setattr(os, "fsync", align_writers)
    with ThreadPoolExecutor(max_workers=2) as pool:
        checked = list(pool.map(save, [5, 6]))
    winner, = [item for item in checked if item is not None]
    reloaded = load_config(root)
    assert winner.tags == reloaded.tags and winner.config_fingerprint == reloaded.config_fingerprint
    assert not list(root.glob(".tag_pose-*"))


def test_tag_snapshot_is_installed_only_after_atomic_replace(tmp_path, monkeypatch):
    """Tag 更新失败保留旧配置和文件，成功时规范化 CSV 与重载指纹一致。"""
    root = tmp_path / "correction"
    shutil.copytree(CONFIG_DIR, root)
    shutil.copy2(CONFIG_DIR.parent / "odin_extrinsics.yaml", tmp_path / "odin_extrinsics.yaml")
    config = load_config(root)
    path = root / "tag_pose.csv"
    original = path.read_bytes()
    text = "tag_id,x,y,z,yaw_deg,size_m\n9,2,0,0,90,0.2\n5,1,0,0,0,0.1\n"

    def fail_replace(temporary, target):
        assert target == path and temporary.parent == root
        raise OSError("synthetic replace failure")

    with monkeypatch.context() as patch:
        patch.setattr(Path, "replace", fail_replace)
        with pytest.raises(OSError, match="synthetic replace failure"):
            save_tag_config(config, text)
    assert path.read_bytes() == original and not list(root.glob(".tag_pose-*"))
    updated = save_tag_config(config, text)
    assert updated is not config and updated.camera is config.camera
    assert updated.config_fingerprint != config.config_fingerprint
    assert updated.config_fingerprint == load_config(root).config_fingerprint
    assert path.read_text().splitlines()[1:] == ["5,1.0,0.0,0.0,0.0,0.1", "9,2.0,0.0,0.0,90.0,0.2"]


def test_job_journal_emits_strict_json_for_unavailable_metrics(tmp_path: Path) -> None:
    """失败任务尚无候选时应记录 null，不能把 NaN 写进 JSONL。"""
    journal = JobJournal(tmp_path, "strict-json")

    journal.write("failed", x_m=math.nan, nested={"quality": math.inf})
    record = json.loads(journal.path.read_text(encoding="utf-8"))

    assert record["x_m"] is None
    assert record["nested"]["quality"] is None


def test_v4l2_readback_accepts_numeric_value_with_enum_label() -> None:
    """Jetson v4l2-ctl 会在 exposure 枚举值后附加可读标签。"""
    assert parse_v4l2_control_value("auto_exposure: 1 (Manual Mode)\n") == 1
    assert parse_v4l2_control_value("gain: 240\n") == 240


def test_lens_controls_apply_in_file_order_then_verify_final_values(
    tmp_path: Path, monkeypatch: Any
) -> None:
    """下视相机须先稳定曝光模式，再在全部写入后核验最终值。"""
    config = load_config(CONFIG_DIR)
    calls: list[list[str]] = []
    sleeps: list[float] = []

    def run(command: list[str], **_kwargs: Any) -> subprocess.CompletedProcess[str]:
        calls.append(list(command))
        if "--get-ctrl" in command:
            name = command[-1]
            value = config.lens_controls[name]
            suffix = " (Manual Mode)" if name == "auto_exposure" else ""
            return subprocess.CompletedProcess(
                command, 0, f"{name}: {value}{suffix}\n", ""
            )
        return subprocess.CompletedProcess(command, 0, "", "")

    monkeypatch.setattr(
        "correction_service.camera_process.shutil.which",
        lambda _name: "/usr/bin/v4l2-ctl",
    )
    monkeypatch.setattr("correction_service.camera_process.subprocess.run", run)
    monkeypatch.setattr("correction_service.camera_process.time.sleep", sleeps.append)
    camera = LensControls(config.camera, config.lens_controls)
    readback = camera.apply_lens_controls()

    set_calls = [call for call in calls if "--set-ctrl" in call]
    get_calls = [call for call in calls if "--get-ctrl" in call]
    expected_names = list(config.lens_controls)
    assert [call[-1].split("=", 1)[0] for call in set_calls] == expected_names
    assert [call[-1] for call in get_calls] == expected_names
    assert calls.index(get_calls[0]) > calls.index(set_calls[-1])
    assert expected_names[:3] == [
        "auto_exposure",
        "white_balance_automatic",
        "focus_automatic_continuous",
    ]
    assert sleeps == [0.2]
    assert readback == config.lens_controls


def test_calibration_config_loads_explicit_values_without_profile_defaults(tmp_path) -> None:
    """临时配置的内外参、Tag、采集和镜头值应精确加载，不锁定现场历史参数。"""
    root = tmp_path / "correction"
    shutil.copytree(CONFIG_DIR, root)
    shutil.copy2(CONFIG_DIR.parent / "odin_extrinsics.yaml", tmp_path / "odin_extrinsics.yaml")
    camera = configparser.ConfigParser()
    camera.read(root / "camera.conf")
    camera["camera"].update(width="1280", height="720", fps="60", publish_fps="20",
                            device="/dev/test-camera", image_topic="/test/correction_image")
    with (root / "camera.conf").open("w") as stream:
        camera.write(stream)
    intrinsics_path = root / "intrinsics.yaml"
    intrinsics = yaml.safe_load(intrinsics_path.read_text())
    matrix = np.array(((750., 0., 640.), (0., 755., 360.), (0., 0., 1.)))
    distortion = [0.01, -0.02, 0.003, -0.004, 0.005]
    intrinsics.update(image_width=1280, image_height=720, rms_reprojection_error=0.42)
    intrinsics["camera_matrix"]["data"] = matrix.reshape(-1).tolist()
    intrinsics["distortion_coefficients"]["data"] = distortion
    intrinsics_path.write_text(yaml.safe_dump(intrinsics))
    extrinsics_path = root / "extrinsics.yaml"
    extrinsics = yaml.safe_load(extrinsics_path.read_text())
    expected_extrinsics = homogeneous(rotation_z(0.23), np.array((0.12, -0.03, 0.07)))
    extrinsics["matrix"]["data"] = expected_extrinsics.reshape(-1).tolist()
    extrinsics_path.write_text(yaml.safe_dump(extrinsics))
    (root / "lens.conf").write_text("[controls]\nauto_exposure = 1\nbrightness = 17\ngain = 23\n")
    (root / "tag_pose.csv").write_text("tag_id,x,y,z,yaw_deg,size_m\n7,1.25,-2.5,0.3,35,0.14\n")

    config = load_config(root)

    assert config.interface_version == "2.0"
    assert len(config.config_fingerprint) == 64
    assert (config.intrinsics.width, config.intrinsics.height) == (1280, 720)
    assert np.array_equal(config.intrinsics.camera_matrix, matrix)
    assert np.array_equal(config.intrinsics.distortion, distortion)
    assert config.intrinsics.calibration_rms_px == 0.42
    assert np.allclose(config.t_fcu_camera, expected_extrinsics)
    assert set(config.tags) == {7}
    tag = config.tags[7]
    assert (tag.x, tag.y, tag.z, tag.size_m) == (1.25, -2.5, 0.3, 0.14)
    assert tag.yaw_rad == math.radians(35)
    assert (config.camera.width, config.camera.height, config.camera.fps,
            config.camera.publish_fps) == (1280, 720, 60, 20)
    assert config.camera.device == "/dev/test-camera"
    assert config.camera.image_topic == "/test/correction_image"
    assert config.camera.driver_package == "correction_service"
    assert list(config.lens_controls.items()) == [("auto_exposure", 1), ("brightness", 17), ("gain", 23)]


def test_full_se3_chain_recovers_known_planar_world_from_odin() -> None:
    """先完整组合相机/FCU，再提取的 SE(2) 必须恢复已知真值。"""
    config = load_config(CONFIG_DIR)
    tag = config.tags[0]
    desired = planar_transform(1.25, -0.73, math.radians(37.0))
    odin_from_fcu = homogeneous(
        rotation_z(math.radians(-21.0)),
        np.array((0.42, 0.17, 0.31)),
    )
    world_from_fcu = desired @ odin_from_fcu
    world_from_camera = world_from_fcu @ config.t_fcu_camera
    camera_from_tag_configured = np.linalg.inv(world_from_camera) @ world_tag_transform(
        tag
    )
    camera_from_tag_standard = camera_from_tag_configured @ np.linalg.inv(
        configured_tag_from_standard()
    )

    correction = compute_planar_correction(
        camera_from_tag_standard,
        tag,
        config.t_fcu_camera,
        odin_from_fcu,
    )

    assert np.allclose(correction.world_from_odin, desired, atol=1e-10)
    assert math.isclose(correction.x_m, 1.25, abs_tol=1e-10)
    assert math.isclose(correction.y_m, -0.73, abs_tol=1e-10)
    assert math.isclose(correction.yaw_rad, math.radians(37.0), abs_tol=1e-10)
    assert correction.tilt_rad < 1e-8
    expected_odin_from_tag = (
        odin_from_fcu @ config.t_fcu_camera @ camera_from_tag_configured
    )
    assert np.allclose(correction.odin_from_tag, expected_odin_from_tag, atol=1e-10)
    assert np.allclose(
        (correction.odin_tag_x_m, correction.odin_tag_y_m),
        expected_odin_from_tag[:2, 3],
        atol=1e-10,
    )


def test_tilted_full_chain_preserves_task27_planar_projection() -> None:
    """非零 tilt 时首次仍直接提取 C_full 的 x/y/yaw，不能改成单点锚定。"""
    config = load_config(CONFIG_DIR)
    tag = config.tags[0]
    yaw = math.radians(-18.0)
    pitch = math.radians(8.0)
    pitch_rotation = np.array(
        (
            (math.cos(pitch), 0.0, math.sin(pitch)),
            (0.0, 1.0, 0.0),
            (-math.sin(pitch), 0.0, math.cos(pitch)),
        ),
        dtype=np.float64,
    )
    desired_full = homogeneous(
        rotation_z(yaw) @ pitch_rotation,
        np.array((0.08, -0.04, 0.72)),
    )
    odin_from_fcu = homogeneous(
        rotation_z(math.radians(11.0)), np.array((0.25, -0.31, 0.72))
    )
    world_from_fcu = desired_full @ odin_from_fcu
    world_from_camera = world_from_fcu @ config.t_fcu_camera
    camera_from_tag_configured = np.linalg.inv(world_from_camera) @ world_tag_transform(
        tag
    )
    camera_from_tag_standard = camera_from_tag_configured @ np.linalg.inv(
        configured_tag_from_standard()
    )

    correction = compute_planar_correction(
        camera_from_tag_standard,
        tag,
        config.t_fcu_camera,
        odin_from_fcu,
    )

    assert np.allclose(correction.world_from_odin, desired_full, atol=1e-10)
    assert math.isclose(correction.x_m, desired_full[0, 3], abs_tol=1e-10)
    assert math.isclose(correction.y_m, desired_full[1, 3], abs_tol=1e-10)
    assert math.isclose(correction.yaw_rad, yaw, abs_tol=1e-10)
    assert math.isclose(correction.tilt_rad, pitch, abs_tol=1e-10)

    # Task27 的 planar_xy_yaw(C_full) 保留坐标系原点平移。丢弃 tilt 后，
    # 单个三维点通常不再严格满足二维 P=RQ+t；该差值不是重算首次平移的依据。
    q_odin = correction.odin_from_tag[:2, 3]
    predicted_world = rotation_z(correction.yaw_rad)[:2, :2] @ q_odin + np.array(
        (correction.x_m, correction.y_m)
    )
    assert np.linalg.norm(predicted_world - np.array((tag.x, tag.y))) > 0.05


def test_nonzero_installation_preserves_full_tag_chain_and_final_center() -> None:
    """30°安装的新旧完整链等价；驱动中心输出经 Tag 修正后回到真实 FCU。"""
    config = load_config(PROJECT_ROOT / "config/aircraft/uav002/correction")
    tag = config.tags[0]
    pitch = -math.pi / 6.0
    fcu_from_imu = homogeneous(
        np.array(((math.cos(pitch), 0, math.sin(pitch)),
                  (0, 1, 0), (-math.sin(pitch), 0, math.cos(pitch)))),
        np.array((0.100, -0.029, 0.060)),
    )
    imu_from_camera = np.linalg.inv(fcu_from_imu) @ config.t_fcu_camera
    desired = planar_transform(-0.8, 1.6, math.radians(-42.0))
    # 非零机体倾斜和偏航，与固定安装角分开构造。
    body_rotation, _ = cv2.Rodrigues(np.array((0.12, -0.08, 0.33)))
    odin_from_fcu = homogeneous(body_rotation, np.array((2.0, -0.7, 0.4)))
    odin_from_imu = odin_from_fcu @ fcu_from_imu
    world_from_fcu = desired @ odin_from_fcu
    world_from_imu = world_from_fcu @ fcu_from_imu
    camera_from_tag_configured = np.linalg.inv(
        world_from_fcu @ config.t_fcu_camera
    ) @ world_tag_transform(tag)
    camera_from_tag_standard = camera_from_tag_configured @ np.linalg.inv(
        configured_tag_from_standard()
    )

    correction = compute_planar_correction(
        camera_from_tag_standard, tag, config.t_fcu_camera, odin_from_fcu
    )
    old_world_from_odin = world_from_imu @ np.linalg.inv(odin_from_imu)
    old_odin_from_tag = odin_from_imu @ imu_from_camera @ camera_from_tag_configured
    assert np.allclose(correction.world_fcu, world_from_fcu, atol=1e-12)
    assert np.allclose(correction.world_from_odin, old_world_from_odin, atol=1e-12)
    assert np.allclose(correction.world_from_odin, desired, atol=1e-12)
    assert np.allclose(correction.odin_from_tag, old_odin_from_tag, atol=1e-12)

    center = homogeneous(np.eye(3), np.array((tag.x, tag.y, 0.70)))
    raw_center = np.linalg.inv(desired) @ center
    projected = project_fcu_reference_pose(
        raw_center, (correction.x_m, correction.y_m, correction.yaw_rad),
        config.fcu_reference.lever_arm_m,
    )
    assert np.allclose(projected.position[:2], (tag.x, tag.y), atol=1e-12)
    assert np.allclose(projected.rotation, np.eye(3), atol=1e-12)
    assert math.isclose(projected.position[2],
                        raw_center[2, 3] + config.fcu_reference.lever_arm_m[2])


def test_detector_pose_solver_uses_metric_tag_size_and_scaled_intrinsics() -> None:
    """不同真实边长的 Tag 都必须用各自尺寸恢复公制位姿。"""
    config = load_config(CONFIG_DIR)
    detector = AprilTagDetector(config.intrinsics, config.detection)
    rotation_vector = np.array((0.08, -0.05, 0.23), dtype=np.float64)
    translation = np.array((0.04, -0.02, 0.82), dtype=np.float64)
    for tag_id, size_m in ((0, config.tags[0].size_m), (91, 0.245)):
        half = size_m / 2.0
        object_points = np.array(
            (
                (-half, half, 0.0),
                (half, half, 0.0),
                (half, -half, 0.0),
                (-half, -half, 0.0),
            ),
            dtype=np.float64,
        )
        projected, _ = cv2.projectPoints(
            object_points,
            rotation_vector,
            translation,
            detector.camera_matrix,
            config.intrinsics.distortion,
        )

        result = detector._estimate_pose(tag_id, projected.reshape(1, 4, 2), size_m)

        assert result is not None
        assert np.allclose(
            result.camera_from_tag_standard[:3, 3], translation, atol=1e-5
        )
        assert result.reprojection_error_px < 1e-4


def test_detector_pnp_accounts_for_distortion_without_double_correction() -> None:
    """原始畸变角点配 K/D 应等价于先去畸变角点再配 K/零畸变。"""
    config = load_config(CONFIG_DIR)
    detector = AprilTagDetector(config.intrinsics, config.detection)
    size_m = config.tags[0].size_m
    half = size_m / 2.0
    object_points = np.array(
        (
            (-half, half, 0.0),
            (half, half, 0.0),
            (half, -half, 0.0),
            (-half, -half, 0.0),
        ),
        dtype=np.float64,
    )
    rotation_vector = np.array((0.08, -0.05, 0.23), dtype=np.float64)
    translation = np.array((0.25, -0.15, 0.82), dtype=np.float64)
    distorted_points, _ = cv2.projectPoints(
        object_points,
        rotation_vector,
        translation,
        detector.camera_matrix,
        config.intrinsics.distortion,
    )
    detected = detector._estimate_pose(0, distorted_points, size_m)
    undistorted_points = cv2.undistortPoints(
        distorted_points,
        detector.camera_matrix,
        config.intrinsics.distortion,
        P=detector.camera_matrix,
    )
    solved, explicit_rotation, explicit_translation = cv2.solvePnP(
        object_points,
        undistorted_points,
        detector.camera_matrix,
        np.zeros_like(config.intrinsics.distortion),
        flags=cv2.SOLVEPNP_IPPE_SQUARE,
    )

    assert detected is not None and solved
    assert np.allclose(
        detected.camera_from_tag_standard[:3, 3],
        explicit_translation.reshape(3),
        atol=1e-10,
    )
    detected_rotation, _ = cv2.Rodrigues(explicit_rotation)
    assert np.allclose(
        detected.camera_from_tag_standard[:3, :3], detected_rotation, atol=1e-10
    )


@pytest.mark.parametrize("first", [False, True])
def test_quality_snapshot_tracks_processing_and_sample_windows_separately(first):
    """无效检测仅更新耗时；成功、FIFO 淘汰和重置均产生独立的样本快照。"""
    config = load_config(CONFIG_DIR)
    quality = replace(config.quality, minimum_samples=8, rolling_window_samples=10)
    estimator = CorrectionEstimator(quality, config.keyframe, first_calibration=first)
    previous = estimator.snapshot()
    for i in range(13):
        stamp = (i + 1) * 100_000_000
        estimator.record_processing(stamp, float(i))
        before = estimator.snapshot()
        assert before.processing_time_ms == i / 2
        assert before.processing_rate_hz == (10.0 if i else 0.0)
        assert replace(before, processing_rate_hz=previous.processing_rate_hz,
                       processing_time_ms=previous.processing_time_ms) == previous
        sample = CorrectionSample(
            stamp, i * 0.0001, 0.0, 0.0, 0.0, 0.25, 1.0, "header", float(i),
            odin_tag_x_m=i * 0.0001, odin_tag_y_m=0.0,
        )
        current = estimator.add(sample)
        assert current.capture_end_ns == stamp
        assert current.capture_start_ns == max(1, i - 8) * 100_000_000
        assert current.window_samples == min(i + 1, 10)
        assert current.processing_time_ms == before.processing_time_ms
        assert current == estimator.snapshot()
        previous = current
    with pytest.raises(ValueError, match="非有限"):
        estimator.add(replace(sample, x_m=math.nan))
    assert estimator.snapshot() == previous
    estimator.reset()
    assert estimator.snapshot() == CorrectionEstimator(quality, config.keyframe).snapshot()


def test_processing_only_frames_do_not_repeat_sample_statistics():
    """用时间块统计次数验证复用边界，避免依赖主机速度。"""
    from unittest.mock import patch

    config = load_config(CONFIG_DIR)
    estimator = CorrectionEstimator(config.quality, config.keyframe)
    sample = CorrectionSample(1, 0.0, 0.0, 0.0, 0.0, 0.25, 1.0, "header", 1.0, 1.5, 2.5)
    with patch.object(estimator, "_effective_sigma", wraps=estimator._effective_sigma) as sigma:
        estimator.add(sample)
        for stamp in (2, 3, 4):
            estimator.record_processing(stamp, 2.0)
            assert estimator.snapshot().capture_end_ns == 1
        assert sigma.call_count == 1
        assert estimator.add(replace(sample, stamp_ns=5)).capture_end_ns == 5
        assert sigma.call_count == 2


def test_estimator_converges_across_yaw_wrap_only_after_all_gates() -> None:
    """±180° 圆角样本不能产生 360° 离散度，且样本数/时长门都必须满足。"""
    config = load_config(CONFIG_DIR)
    estimator = CorrectionEstimator(config.quality)
    snapshot = None
    for index in range(30):
        jitter = (index % 5 - 2) * 0.0003
        yaw = math.radians(179.9 + (index % 3 - 1) * 0.03)
        if index % 2:
            yaw -= 2.0 * math.pi
        snapshot = estimator.add(
            CorrectionSample(
                stamp_ns=index * 100_000_000,
                x_m=0.4 + jitter,
                y_m=-0.2 - jitter,
                yaw_rad=yaw,
                tilt_rad=math.radians(1.2),
                reprojection_error_px=0.4,
                odom_match_error_ms=3.0,
                odom_time_source="header",
                processing_time_ms=8.0,
            )
        )

    assert snapshot is not None and snapshot.converged
    assert snapshot.inlier_samples >= config.quality.minimum_samples
    assert snapshot.span_seconds >= config.quality.minimum_span_seconds
    assert snapshot.yaw_std_rad < math.radians(0.1)
    assert abs(abs(math.degrees(snapshot.yaw_rad)) - 179.9) < 0.1


def _load_extnav_module() -> Any:
    """从受版本控制的部署源加载 extnav 数学，不依赖外部工作区路径。"""
    path = (
        PROJECT_ROOT
        / "correction_service"
        / "extnav_patch"
        / "extnav_to_vision_pose.py"
    )
    spec = importlib.util.spec_from_file_location("task27_extnav_patch", path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_extnav_planar_correction_left_multiplies_pose_and_keeps_body_velocity() -> None:
    """世界修正左乘位姿；FCU 机体系速度不随世界系 yaw 改变。"""
    from nav_msgs.msg import Odometry

    extnav = _load_extnav_module()
    raw = Odometry()
    raw.header.frame_id = "odom"
    raw.child_frame_id = "fcu"
    raw.pose.pose.position.x = 2.0
    raw.pose.pose.position.y = 1.0
    raw.pose.pose.position.z = 0.7
    raw.pose.pose.orientation.w = 1.0
    raw.twist.twist.linear.x = 1.0
    raw.twist.twist.linear.y = 0.0
    corrected = extnav.apply_planar_correction(raw, 0.5, -0.25, math.pi / 2.0)

    assert corrected is not raw
    assert math.isclose(corrected.pose.pose.position.x, -0.5, abs_tol=1e-12)
    assert math.isclose(corrected.pose.pose.position.y, 1.75, abs_tol=1e-12)
    assert corrected.pose.pose.position.z == 0.7
    assert math.isclose(corrected.pose.pose.orientation.z, math.sqrt(0.5))
    assert math.isclose(corrected.pose.pose.orientation.w, math.sqrt(0.5))
    assert corrected.twist.twist.linear.x == 1.0
    assert corrected.twist.twist.linear.y == 0.0
    assert raw.pose.pose.position.x == 2.0
