"""Versioned editable camera assemblies and resolved calibration snapshots.

Transforms map child column vectors into the parent frame. All matrices in
the exchange file are JSON arrays of rows, with translations in metres.
"""

import hashlib
import json
import math
import re
import warnings
from copy import deepcopy
from pathlib import Path

import numpy as np

from ..camera import CAMERAS, load_camera
from ..recording import write_json

# Shared by the selectors and the package allowlist. Exposure and rate variants are experiments.
AIRCRAFT_RIGS = ("01", "03", "04")
RIG_PRESETS = (*AIRCRAFT_RIGS, "04-fixed")

# Keep these defaults aligned with the native UE lenses and the inspection relay.
OPTICS = {"output_mode": "rectified", "reference_ev": -8.65, "exposure_us": 8333.333, "gain": 1,
          "white_balance_k": 6500, "aperture": 0, "focus_m": 1, "jpeg_quality": 92, "fps": 30}
OUTPUTS = {"preview": False, "record": False, "snapshot": False, "stream": False, "ros": False,
           "path": "{camera_id}", "codec": "h264", "bitrate_bps": 8_000_000}
EFFECTS = {"noise_std": 0, "rolling_shutter_s": 0, "delay_s": 0, "jitter_s": 0, "drop": 0}
# The existing model counter-rotates about body X and Y, limited to 30 degrees.
JOINT = {"mode": "stabilized", "stabilization": .9, "limits_rad": [[-math.pi / 6, math.pi / 6]] * 2,
         "max_rate_rad_s": 0, "response_s": 0}


def _id(key, value):
    if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_-]*", value):
        raise ValueError(f"{key} 需要非空的字母、数字或下划线 ID，可在中间使用短横线")
    return value


def _number(key, value, *, low=0, high=math.inf, positive=False, integer=False):
    if (type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high
            or (positive and value <= 0) or (integer and not float(value).is_integer())):
        raise ValueError(f"{key} 数值无效 {value!r}")
    return int(value) if integer else value


def _index(rows, key):
    if not isinstance(rows, list) or not rows:
        raise ValueError(f"需要包含 {key} 的非空数组")
    by_id = {}
    for row in rows:
        if not isinstance(row, dict):
            raise TypeError(f"{key} 需要对象")
        name = _id(key, row.get(key))
        if name in by_id:
            raise ValueError(f"重复 {key} {name}")
        by_id[name] = row
    return by_id


def _options(value, defaults, label):
    if not isinstance(value, dict) or value.keys() - defaults.keys():
        raise ValueError(f"未知的 {label} 选项 {value!r}")
    return {**defaults, **value}


def _array(value, shape, label):
    try:
        array = np.asarray(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label} 需要 {shape} 个有限数值") from exc
    if array.dtype.kind not in "fiu" or array.shape != shape or not np.isfinite(array).all():
        raise ValueError(f"{label} 需要 {shape} 个有限数值")
    return array.astype(float)


def transform(value, label):
    """Validate a rigid transform without silently normalizing a reflection or scale."""
    matrix = _array(value, (4, 4), label)
    rotation = matrix[:3, :3]
    if (not np.allclose(matrix[3], [0, 0, 0, 1], rtol=0) or np.linalg.det(rotation) < 0
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0)):
        raise ValueError(f"{label} 需要 4×4 右手刚体变换")
    return matrix


def _mounts(rig):
    """Check external roots and order all mounts parent-first, including unused mounts."""
    external = rig.get("scene_parents", [])
    if not isinstance(external, list):
        raise TypeError("scene_parents 需要场景组件 ID 数组")
    roots = {"body", "world", *(_id("scene_parents", name) for name in external)}
    pending = _index(rig.get("mounts"), "mount_id")
    if len(roots) != len(external) + 2 or roots & pending.keys():
        raise ValueError("挂载与场景父级 ID 重复")
    for name, mount in pending.items():
        parent = _id("parent_id", mount.get("parent_id"))
        if parent not in roots and parent not in pending:
            raise ValueError(f"{name} 未知父级 {parent}")
        transform(mount.get("T_parent_mount"), f"{name}.T_parent_mount")
        if "T_install_error" in mount:
            transform(mount["T_install_error"], f"{name}.T_install_error")
        if "joint" in mount:
            joint = _options(mount["joint"], dict(JOINT, home_rad=None), f"{name}.joint")
            limits = _array(joint["limits_rad"], (2, 2), f"{name}.limits_rad")
            if (joint["mode"] not in ("stabilized", "manual") or (limits[:, 0] > 0).any()
                    or (limits[:, 1] < 0).any() or (abs(limits) > math.pi).any()):
                raise ValueError(f"{name} 云台模式或限位无效，限位须包含零位")
            _number(f"{name}.stabilization", joint["stabilization"], high=1)
            if "home_rad" in mount["joint"]:
                home = _array(joint["home_rad"], (2,), f"{name}.home_rad")
                if (home < limits[:, 0]).any() or (home > limits[:, 1]).any():
                    raise ValueError(f"{name} 初始偏转 home_rad 超出云台限位")
            else:
                del joint["home_rad"]
            for key in ("max_rate_rad_s", "response_s"):
                _number(f"{name}.{key}", joint[key])
            mount["joint"] = deepcopy(joint)
    ordered = {}
    while pending:
        ready = [name for name, row in pending.items() if row["parent_id"] in roots]
        if not ready:
            raise ValueError(f"挂载成环，检查 {'、'.join(pending)}")
        for name in ready:
            ordered[name] = pending.pop(name)
            roots.add(name)
    return ordered


def _lens(profile):
    """Prefer an explicit calibration. Only derive missing intrinsics from physical data."""
    name = profile["profile_id"]
    width, height = (_number(f"{name}.{k}", profile.get(k), positive=True, high=32766, integer=True)
                     for k in ("width", "height"))
    if profile.get("distortion_model", "plumb_bob") != "plumb_bob":
        raise ValueError(f"{name} 仅支持 plumb_bob 五参数畸变")
    focal = None
    if "hfov_deg" in profile:
        angle = _number(f"{name}.hfov_deg", profile["hfov_deg"], positive=True)
        if angle >= 180:
            raise ValueError(f"{name} 横向视角应小于 180 度")
        focal = width / (2 * math.tan(math.radians(angle / 2)))
    if "sensor_width_mm" in profile or "focal_length_mm" in profile:
        size = _number(f"{name}.sensor_width_mm", profile.get("sensor_width_mm"), positive=True)
    if "focal_length_mm" in profile:
        f = _number(f"{name}.focal_length_mm", profile.get("focal_length_mm"), positive=True)
        if focal and not math.isclose(focal, f * width / size):
            warnings.warn(f"{name} 视场角与物理焦距不符，优先采用焦距与传感器宽度")
        focal = f * width / size
    if "K" in profile:
        k = _array(profile["K"], (3, 3), f"{name}.K")
        if focal and not math.isclose(k[0, 0], focal):
            warnings.warn(f"{name} 视场角或焦距与 K 冲突，采用 K")
    elif focal:
        k = np.array([[focal, 0, width / 2], [0, focal, height / 2], [0, 0, 1]])
    else:
        raise ValueError(f"{name} 缺少 K 或推导内参的视角与焦距")
    d = _array(profile.get("D", [0] * 5), (5,), f"{name}.D")
    return load_camera({"name": name, "width": width, "height": height, "K": k, "D": d, "T_fcu_camera": np.eye(4)})


def _calibration(lens, override, mount, instance):
    """Apply a native-grid calibration override, crop and pixel-centred resize in order."""
    name = instance["camera_id"]
    if not isinstance(override, dict) or override.keys() - lens.keys():
        raise ValueError(f"{name} 标定字段无效")
    if any(override.get(k, lens[k]) != lens[k] for k in ("width", "height")):
        raise ValueError(f"{name} 标定与分辨率冲突，缩放请使用 output_size")
    if "T_fcu_camera" in override:
        transform(override["T_fcu_camera"], f"{name}.T_fcu_camera")
    native = dict(lens, T_fcu_camera=mount.tolist())
    native.update(override)
    if "D" in override:
        _array(override["D"], (5,), f"{name}.D")
    if "K" in override:
        _array(override["K"], (3, 3), f"{name}.K")
    width, height = lens["width"], lens["height"]
    crop = _array(instance.get("crop", [0, 0, width, height]), (4,), f"{name}.crop")
    size = _array(instance.get("output_size", crop[2:]), (2,), f"{name}.output_size")
    x, y, w, h = crop
    if (min(x, y) < 0 or min(w, h, *size) <= 0 or x+w > width or y+h > height
            or np.any(crop % 1) or np.any(size % 1)):
        raise ValueError(f"{name} 裁切或缩放尺寸无效")
    sx, sy = size / [w, h]
    # OpenCV maps pixel centres, not the upper-left corners of pixel squares.
    scale = np.array([[sx, 0, (.5-x)*sx-.5], [0, sy, (.5-y)*sy-.5], [0, 0, 1]])
    native.update(K=scale @ native["K"], width=int(size[0]), height=int(size[1]))
    return load_camera(native)


def _resolve(instance, profile, lens, base, physical_base):
    """Resolve per-camera settings without sharing mutable profiles or algorithm truth."""
    name = instance["camera_id"]
    if {"width", "height", "K", "D", "T_fcu_camera", "distortion_model"} & instance.keys():
        raise ValueError(f"{name} 请把标定与分辨率写入 physical 或 algorithm，缩放请使用 output_size")
    if {"sensor", "sensors", "protocol_version"} & instance.keys():
        raise ValueError(f"{name} 不能把传输协议字段写入相机实例")
    camera = {**OPTICS, **{k: profile[k] for k in OPTICS if k in profile},
              "enabled": True, "required": True, "phase_ns": 0, "sync_group": "mission",
              "role": "monitor", "seed": 0, **deepcopy(instance)}
    if name in ("all", "both") or camera["role"] not in ("navigation", "inspection", "monitor"):
        raise ValueError(f"{name} 是保留选择器或用途无效")
    _id("sync_group", camera["sync_group"])
    if not all(isinstance(camera[k], bool) for k in ("enabled", "required")):
        raise ValueError(f"{name} enabled 和 required 须为布尔值")
    if camera["output_mode"] not in ("raw", "rectified"):
        raise ValueError(f"{name} output_mode 需要 raw 或 rectified")
    _number(f"{name}.reference_ev", camera["reference_ev"], low=-math.inf)
    for k in ("exposure_us", "gain", "white_balance_k", "focus_m", "fps"):
        _number(f"{name}.{k}", camera[k], positive=True)
    if camera["fps"] > 1_000_000 / camera["exposure_us"]:
        raise ValueError(f"{name} 曝光时间超过帧周期")
    _number(f"{name}.aperture", camera["aperture"])
    for k in ("seed", "phase_ns"):
        camera[k] = _number(f"{name}.{k}", camera[k], integer=True, high=2**53-1)
    camera["jpeg_quality"] = _number(f"{name}.jpeg_quality", camera["jpeg_quality"],
                                     positive=True, integer=True, high=100)
    options = _options(profile.get("outputs", {}), OUTPUTS, "outputs")
    outputs = _options(instance.get("outputs", {}), options, "outputs")
    for k in ("preview", "record", "snapshot", "stream", "ros"):
        if not isinstance(outputs[k], bool):
            raise TypeError(f"{name}.outputs.{k} 须为布尔值")
    path = outputs["path"]
    if not isinstance(path, str) or outputs["codec"] not in ("h264", "mjpeg"):
        raise ValueError(f"{name} 需要相对目录与 h264 或 mjpeg 编码")
    path = path.replace("{camera_id}", name)
    if not all(re.fullmatch(r"[A-Za-z0-9_-]+", part) for part in path.split("/")):
        raise ValueError(f"{name} 输出路径需要不含 .. 的相对目录")
    outputs["path"] = path
    outputs["bitrate_bps"] = _number("bitrate_bps", outputs["bitrate_bps"], integer=True, positive=True)
    effects = _options(instance.get("effects", {}), EFFECTS, "effects")
    for key, value in effects.items():
        _number(f"{name}.{key}", value, high=1 if key == "drop" else math.inf)
    if effects["rolling_shutter_s"] * camera["fps"] > 1:
        raise ValueError(f"{name} 逐行读出时间超过帧周期")
    transform_optical = transform(camera.get("T_mount_camera"), f"{name}.T_mount_camera")
    if isinstance(instance.get("physical"), dict) and "T_fcu_camera" in instance["physical"]:
        raise ValueError(f"{name} 物理外参请通过 T_parent_mount 和 T_mount_camera 设置")
    physical = _calibration(lens, instance.get("physical", {}), physical_base @ transform_optical, instance)
    algorithm = _calibration(lens, instance.get("algorithm", {}), base @ transform_optical, instance)
    if "sensor_width_mm" in profile or "sensor_width_mm" in instance:
        width_mm = instance.get("sensor_width_mm", profile.get("sensor_width_mm"))
        _number(f"{name}.sensor_width_mm", width_mm, positive=True)
        if "crop" in instance:
            width_mm *= instance["crop"][2] / lens["width"]
        camera["sensor_width_mm"] = width_mm
    rectified = camera["output_mode"] == "rectified"
    if rectified:
        algorithm["D"] = [0.] * 5
    algorithm["rectified"] = rectified
    camera.update(physical=physical, algorithm=algorithm, outputs=outputs, effects=effects,
                  distortion_model="plumb_bob", width=physical["width"], height=physical["height"],
                  K=deepcopy(physical["K"]), D=[0.] * 5 if rectified else physical["D"].copy())
    return camera


def _canonical(value):
    """Ignore JSON int/double spelling and insignificant differences in UE round trips."""
    if isinstance(value, list):
        return [_canonical(element) for element in value]
    if isinstance(value, dict):
        return {key: _canonical(element) for key, element in value.items()}
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError("装配中不能使用非有限数值")
        return int(value) if value.is_integer() else float(format(value, ".15g"))
    return value


def _hash(rig):
    data = dict(rig)
    for key, field in (("profiles", "profile_id"), ("mounts", "mount_id"),
                       ("instances", "camera_id"), ("resolved", "camera_id")):
        data[key] = sorted(data[key], key=lambda row: row[field])
    packed = json.dumps(_canonical(data), allow_nan=False, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(packed.encode()).hexdigest()


def _from_04(delta):
    """Expand the two built-in 04 variants before validation. No file indirection in snapshots."""
    rig = json.loads((CAMERAS / "04/camera_rig.json").read_text(encoding="utf-8-sig"))
    if not isinstance(rig, dict) or "schema_version" not in rig:
        raise ValueError("04 需要完整的相机装配")
    if "resolved" in rig or "rig_hash" in rig:
        rig = editable_rig(rig)
    if set(delta) == {"base", "down_exposure_us"}:
        down = _index(rig["instances"], "camera_id").get("down")
        if not down or down.get("role") != "navigation":
            raise ValueError("04-ue 需要 04 的 down 下视导航相机")
        down["exposure_us"] = delta["down_exposure_us"]
    elif set(delta) == {"base", "rig_id", "mounts", "instances"}:
        rig["rig_id"] = delta["rig_id"]
        rig["mounts"].extend(delta["mounts"])
        rig["instances"].extend(delta["instances"])
    else:
        raise ValueError("04 派生预设只能调整下视曝光或追加固定相机")
    return rig


def load_rig(source="04"):
    """Load a preset, JSON file or detached dict. Recheck both hashes and frozen outputs."""
    if isinstance(source, dict):
        rig = deepcopy(source)
    else:
        path = Path(source).expanduser()
        if not path.is_file() and path.name == str(path) and not path.suffix:
            path = CAMERAS / path.name / "camera_rig.json"
        rig = json.loads(path.read_text(encoding="utf-8-sig"))
    if isinstance(rig, dict) and "schema_version" not in rig and rig.get("base") == "04":
        rig = _from_04(rig)
    if isinstance(rig, dict) and rig.get("base") == "04-ue" and "schema_version" not in rig:
        if set(rig) != {"base", "down_fps", "down_bitrate_bps", "inspection_bitrate_bps"}:
            raise ValueError("04-ue 派生录像装配需要下视频率和两种码率")
        # Inherit the short navigation exposure and all optical calibration from 04-ue.
        rates = rig
        rig = _from_04(json.loads((CAMERAS / "04-ue/camera_rig.json").read_text(encoding="utf-8-sig")))
        for lens in rig["instances"]:
            down = lens["role"] == "navigation"
            if down:
                lens["fps"] = rates["down_fps"]
            lens["outputs"]["bitrate_bps"] = rates["down_bitrate_bps" if down else "inspection_bitrate_bps"]
    if not isinstance(rig, dict) or type(rig.get("schema_version")) is bool or rig.get("schema_version") != 1:
        raise ValueError("camera_rig 需要 schema_version=1")
    if "sensor" in rig or "sensors" in rig or rig.get("protocol_version", 2) != 2:
        raise ValueError("装配不能使用旧协议字段，需 protocol_version=2")
    for key in ("aircraft_id", "rig_id"):
        _id(key, rig.get(key))
    profiles = _index(rig.get("profiles"), "profile_id")
    lenses = {name: _lens(profile) for name, profile in profiles.items()}
    rig["mounts"] = list(_mounts(rig).values())
    # Neutral extrinsics for static calibration. Runtime joints never enter algorithm data.
    roots = ("body", "world", *rig.get("scene_parents", []))
    nominal = {key: np.eye(4) for key in roots}
    actual = dict(nominal)
    for row in rig["mounts"]:
        name, parent = row["mount_id"], row["parent_id"]
        nominal[name] = nominal[parent] @ row["T_parent_mount"]
        actual[name] = actual[parent] @ row["T_parent_mount"] @ row.get("T_install_error", np.eye(4))
    resolved = []
    paths = set()
    for name, instance in _index(rig.get("instances"), "camera_id").items():
        profile = _id("profile_id", instance.get("profile_id"))
        mount = _id("mount_id", instance.get("mount_id"))
        if profile not in profiles or mount in roots or mount not in nominal:
            raise ValueError(f"{name} 未知型号或挂载 {profile} / {mount}")
        camera = _resolve(instance, profiles[profile], lenses[profile], nominal[mount], actual[mount])
        path = camera["outputs"]["path"].casefold()
        if path in paths:
            raise ValueError(f"{name} 输出目录重复 {path}")
        paths.add(path)
        resolved.append(camera)
    if "resolved" in rig:
        previous = _index(rig["resolved"], "camera_id")
        if _canonical(previous) != _canonical({c["camera_id"]: c for c in resolved}):
            raise ValueError("resolved 与装配有冲突，编辑时移除 resolved 和 rig_hash 再冻结")
    rig["resolved"] = resolved
    frozen = "rig_hash" in rig
    old = rig.pop("rig_hash", None)
    digest = _hash(rig)
    if frozen and old != digest:
        raise ValueError("rig_hash 与装配内容不符")
    rig["rig_hash"] = digest
    return rig


def editable_rig(source="04"):
    """Start a new draft from a validated snapshot without stale derived fields."""
    rig = load_rig(source)
    del rig["resolved"], rig["rig_hash"]
    return rig


def save_rig(source, path):
    """Write and immediately recheck the frozen exchange file."""
    rig = load_rig(source)
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    write_json(path, rig)
    return load_rig(path)


def select(rig, sensors):
    """Return enabled instances by stable ID. Explicit selection is for subset tests."""
    enabled = {row["camera_id"]: row for row in rig["resolved"] if row["enabled"]}
    if sensors == "all":
        missing = [c["camera_id"] for c in rig["resolved"] if c["required"] and not c["enabled"]]
        if missing:
            raise ValueError(f"必需相机被禁用 {missing}，请启用或设为选配")
        names = list(enabled)
    else:
        names = sensors.split(",") if isinstance(sensors, str) else list(sensors)
    if not names or len(names) != len(set(names)) or set(names) - enabled.keys():
        raise ValueError(f"相机未启用、未知、重复或无可用相机 {names}，旧版 both 不可与装配混用")
    return {name: enabled[name] for name in names}


def cameras(rig="04", sensors="all"):
    """Resolve enabled camera IDs to fresh dictionaries, separate from the frozen source."""
    return select(load_rig(rig), sensors)
