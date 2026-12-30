"""Experiment-local FCU, optical and calibration service configuration snapshots."""

import configparser
import csv
import shutil
from pathlib import Path

import yaml

from .isolation import workspace

HOME = (-35.363261, 149.165230, 584.0, 90.0)  # SITL CMAC home, heading east (world yaw 0).
# The bridge sends VISION_POSITION_ESTIMATE only. Velocity comes from the estimator.
REQUIRED = {
    "SIM_JSON_MASTER": 0,
    "AHRS_EKF_TYPE": 3,
    "GPS1_TYPE": 0,
    "GPS2_TYPE": 0,
    "VISO_TYPE": 1,
    "EK3_SRC_OPTIONS": 0,
    "EK3_SRC1_POSXY": 6,
    "EK3_SRC1_POSZ": 6,
    "EK3_SRC1_YAW": 6,
    "EK3_SRC1_VELXY": 0,
    "EK3_SRC1_VELZ": 0,
    "GUID_OPTIONS": 8,
}
# As in the existing lightweight simulation, do not model battery depletion.
PARAMS = {
    **REQUIRED,
    "BATT_FS_LOW_ACT": 0,
    "BATT_FS_CRT_ACT": 0,
    "BATT_LOW_MAH": 0,
    "BATT_CRT_MAH": 0,
    "BATT_ARM_MAH": 0,
    "BATT_ARM_VOLT": 0,
    "SIM_BATT_CAP_AH": 0,
    "LOG_DISARMED": 1,
    "VISO_POS_M_NSE": 0.1,
    "VISO_YAW_M_NSE": 0.05,
}


def fcu_parameters(experiment):
    """Keep the noise assumptions in the parameter file and readback identical."""
    params = dict(PARAMS)
    if experiment["fault"] == "slow_fusion":
        # Change EKF observation noise without touching controller acceptance gates.
        params["VISO_POS_M_NSE"] = 0.45
    return params


def _save(path, data):
    path.write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding="utf-8")


def write_configs(rec):
    """Write only under an empty experiment's own directory. No live aircraft selector."""
    root = rec.path / "config"
    root.mkdir(parents=True)
    profile = workspace() / "config/aircraft"
    for source in ("control.yaml", "mavros/apm_config.yaml"):
        shutil.copyfile(profile / "simulation" / source, root / Path(source).name)
    m = rec.manifest
    experiment = m["experiment"]
    if experiment.get("cruise_m_s") is not None:
        control = root / "control.yaml"
        data = yaml.safe_load(control.read_text())
        ros = data["/**"]["ros__parameters"]
        if experiment["cruise_m_s"] > ros["straight_max_velocity_xy"]:
            raise ValueError("试验速度高于被测版本的仿真默认限速")
        ros["straight_max_velocity_xy"] = float(experiment["cruise_m_s"])
        _save(control, data)
    params = fcu_parameters(experiment)
    (root / "sitl.parm").write_text("".join(f"{k} {v}\n" for k, v in params.items()))
    x, y, z = experiment["offset"]
    _save(
        root / "odin_extrinsics.yaml",
        {
            "/**": {
                "ros__parameters": {
                    "roll_cam": 0.0,
                    "pitch_cam": 0.0,
                    "yaw_cam": 0.0,
                    "odin_x": float(x),
                    "odin_y": float(y),
                    "odin_z": float(z),
                    "auto_installation": False,
                }
            },
            "/extnav_to_vision_pose": {"ros__parameters": {"vision_rate_hz": 40.0, "ctrl_rate_hz": 100.0}},
        },
    )
    if experiment["video"]["backend"] == "none":
        return root
    folder = root / "correction"
    folder.mkdir()
    scene, c = m["scene"], m["calibration"]
    general = yaml.safe_load((profile / "simulation/correction/general_settings.yaml").read_text())
    general["logging"]["directory"] = "../../service"
    general["detection"].update(roi_enabled=True, image_scale=1.0, opencv_threads=1)
    if experiment["fault"] == "timeout":
        general["timeouts"]["first_tag_seconds"] = 4.0
    _save(folder / "general_settings.yaml", general)
    _save(
        folder / "intrinsics.yaml",
        {
            "image_width": c["width"],
            "image_height": c["height"],
            "camera_matrix": {"rows": 3, "cols": 3, "data": [v for row in c["K"] for v in row]},
            "distortion_coefficients": {"rows": 1, "cols": len(c["D"]), "data": c["D"]},
        },
    )
    _save(
        folder / "extrinsics.yaml",
        {
            "transform_name": "T_fcu_camera",
            "matrix": {"rows": 4, "cols": 4, "data": [v for row in c["T_fcu_camera"] for v in row]},
        },
    )
    with (folder / "tag_pose.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("tag_id", "x", "y", "z", "yaw_deg", "size_m"))
        for tag in scene.get("configured_tags", scene["tags"]):
            writer.writerow(
                [
                    tag["id"],
                    tag["x"],
                    tag["y"],
                    tag.get("z", scene["ground_z"]),
                    tag.get("yaw_deg", 0.0),
                    tag["size"],
                ]
            )
    # A missing device name is deliberate: the virtual source is provided by injection.
    ini = configparser.ConfigParser()
    ini["camera"] = {
        "device": "/dev/visual_simulation_no_uvc",
        "width": str(c["width"]),
        "height": str(c["height"]),
        "fps": str(max(1, round(experiment["video"]["fps"]))) if experiment["shared_camera"] else "60",
        "pixel_format": "mjpeg",
        "frame_id": "virtual_camera_optical",
        "image_topic": general["topics"]["camera_image"],
        "max_capture_age_ms": "200.0",
    }
    ini["driver"] = {"package": "correction_service", "executable": "uvc_camera_node"}
    with (folder / "camera.conf").open("w", encoding="utf-8") as fd:
        ini.write(fd)
    (folder / "lens.conf").write_text("[controls]\nbrightness=0\n")
    return root
