"""Shared experiment configuration. YAML uses m, s and degrees, except pose in rad."""

import math
import sys
from copy import deepcopy
from pathlib import Path

import yaml

from .disturbances import validate as validate_disturbances

EXPERIMENTS = Path(__file__).with_name("experiments")

# Optional UE overrides never enter old experiment fingerprints.
_UE_OPTIONS = {"ue_mega", "ue_opaque", "ue_wpo_cm", "ue_world_shadows", "ue_no_ssao", "ue_core_limit"}

# Shared labels for the preflight and editor. Only JPEG retention changes.
RIG_RETENTION = {
    "checkpoints": "日常巡检 · 各路仅留抓拍时刻原片",
    "events": "视觉研究与定位复现 · 下视全留，其余仅留抓拍原片",
    "full": "正式验收、专项压力测试与数据集 · 保留全部原片",
}

# Field reference from the saved refresh installation. This is a constant origin
# convention in the downstream FCU odometry, not another body-frame lever arm.
REFRESH_OFFSET = [0.085, -0.0315, 0.060]
DEFAULTS = {
    "strategy": "straight",
    "shared_camera": False,
    "shared_recording": False,
    "native_planner": False,  # Explicit opt-in. Never substitute simulated CHECK_LINE.

    "generator": "trapezoidal_profile",
    "tracker": "trajectory_pd_dob",
    "motion_guard": "monitor",  # Observe only unless the experiment explicitly requests braking.
    "tag_search": False,
    "search_forward_clearance_m": 0.0,  # Explicitly surveyed space beyond the final point.
    "search_step_m": 0.0,  # Nonzero requires the experimental controller build.
    "search_dwell_s": 0.5,
    "line_exit_after_s": 0.0,  # Isolated camera failure experiment. Zero leaves it running.
    "correction": "off",
    "inspection": False,  # Local protocol + synthetic gimbal, available only with SITL.
    "inspection_rounds": [],  # Ordered sorties sharing one flight graph and odometry session.
    "gimbal_fps": 30,  # Independent virtual side camera, always 1920 x 1080.
    "camera_rig": None,  # A versioned rig selects the multi-instance path explicitly.
    "sensors": "all",
    "rig_retention": "full",  # Preserve records and experiments predating the 04 daily preset.
    "cruise_m_s": None,  # An optional per-run straight speed limit, never written to stored profiles.
    "calibration": None,
    "offset": REFRESH_OFFSET,
    "odin": {
        "bias": [0, 0, 0],
        "drift_s": [0, 0, 0],
        "drift_m": [0, 0, 0],
        "turn_rad": [0, 0, 0],
        "noise": [0, 0, 0],
        "delay_s": 0.0,
        "jumps": [],
        "outages": [],
        "wave": None,
    },
    "video": {
        "backend": "opencv",
        "rectify": True,
        "residual_px": 0.25,  # Synthetic maximum shift at the four ideal corners.
        "fps": 10.0,
        "fps_changes": [],
        "delay_s": 0.0,
        "jitter_s": 0.0,
        "drop": 0.0,
        "clock_offset_s": 0.0,
        "effects": {},
    },
    "sample": {"speed_m_s": 1.0, "hold_s": 0.5, "pose": None},
    "fault": None,
    "disturbances": [],  # One-shot SITL sensor interruptions on the FDM clock.
    "shove": None,
    "metrics": [],
    "baseline_hold_s": 0.0,
}


def _vector(v, length):
    if not isinstance(v, (list, tuple)) or len(v) != length or not all(map(math.isfinite, v)):
        raise ValueError(f"期望 {length} 个有限值，实际为 {v!r}")


def navigation_lenses(cfg):
    """Use separate algorithm and physical calibrations, including the rig's own mount."""
    from .camera import load_camera
    from .camera_rig import cameras

    selected = cameras(cfg["camera_rig"], cfg["sensors"])
    down = next(c for c in selected.values() if c["role"] == "navigation")
    return load_camera(down["physical"]), load_camera(down["algorithm"])


def _configure_rig(cfg, supplied):
    """Freeze the rig once. Reject legacy knobs that would reprocess an exposure."""
    from .camera_rig import cameras, load_rig

    rig = cfg["camera_rig"] = load_rig(cfg["camera_rig"])
    selected = cameras(rig, cfg["sensors"])
    navigation = [c for c in selected.values() if c["role"] == "navigation"]
    if len(navigation) != 1 or not navigation[0]["required"]:
        raise ValueError("隔离 SITL 须选择一台必需的 navigation 下视相机")
    down = navigation[0]
    # The original line and Tag services consume a static T_fcu_camera.
    mounts = {mount["mount_id"]: mount for mount in rig["mounts"]}
    parent = down["mount_id"]
    while parent in mounts and "joint" not in mounts[parent]:
        parent = mounts[parent]["parent_id"]
    if parent != "body":
        raise ValueError("navigation 下视相机须刚性固定在机体上，校准链只接收静态机体外参")
    video = cfg["video"]
    if video["backend"] not in ("egl", "ue"):
        raise ValueError("camera_rig 须指定 video.backend 为 egl 或 ue")
    if cfg["calibration"] is not None:
        raise ValueError("请在 camera_rig 实例 algorithm 内指定独立标定，不能同时指定 calibration")
    if any(video[k] for k in ("effects", "fps_changes", "drop", "delay_s", "jitter_s")):
        raise ValueError("多相机实验请逐实例配置 fps 和 effects，不能重复应用单路视频增强或故障")
    effective = {"fps": down["fps"], "rectify": down["output_mode"] == "rectified", "residual_px": 0}
    for key, value in effective.items():
        if key in supplied and (supplied[key] != value or isinstance(supplied[key], bool) != isinstance(value, bool)):
            raise ValueError(f"video.{key} 与 camera_rig 下视冲突，应为 {value}")
    video.update(effective)
    inspections = [c for c in selected.values() if c["role"] == "inspection"]
    if cfg["inspection"]:
        if not any(c["required"] and c["outputs"]["record"] and c["outputs"]["snapshot"] for c in inspections):
            raise ValueError("上位机巡检须选择可录像及抓拍的必需 inspection 相机")
        missing = [c["camera_id"] for c in rig["resolved"] if c["required"] and c["camera_id"] not in selected]
        if missing:
            raise ValueError(f"上位机巡检未选择必需相机 {missing}")
        if not down["outputs"]["record"]:
            raise ValueError("上位机巡检须开启下视同步录像")
    if video["backend"] == "ue":
        for name, c in selected.items():
            if c["effects"]["noise_std"] or c["effects"]["rolling_shutter_s"]:
                raise ValueError(f"{name} 的噪声和滚动快门仅支持 EGL，UE 在 JPEG 或 H.264 编码前完成光学处理")
    if cfg.get("rig_video") == "nvenc":
        if cfg["rig_retention"] != "checkpoints" or not cfg["shared_camera"]:
            raise ValueError("显卡直通需要共享下视和 checkpoints，其他配置请移除 rig_video")
        if video["backend"] == "ue" and sys.platform != "linux":
            raise ValueError("UE 显卡直通仅支持本机 Linux")
        for name, c in selected.items():
            if (not c["outputs"]["record"] or c["outputs"]["codec"] != "h264"
                    or c["width"] % 2 or c["height"] % 2):
                raise ValueError(f"{name} 显卡直通需要偶数宽高和 H.264 录像")
            if video["backend"] == "ue":
                # The native encoder accepts positive int32 settings after UE's optical pass.
                if not (0 < c["fps"] < 2**31 and float(c["fps"]).is_integer()
                        and 0 < c["outputs"]["bitrate_bps"] < 2**31):
                    raise ValueError(f"{name} UE 显卡直通需要正整数 fps 和 bitrate_bps，最大 2147483647")
                continue
            from .egl.lens import Lens

            lens = Lens(c)
            if (lens.maps or lens.response is not None or lens.aperture
                    or c["effects"]["noise_std"] or c["effects"]["rolling_shutter_s"]):
                raise ValueError(f"{name} 需要 CPU 镜头处理，请移除 rig_video 以保留光学效果")


def experiment_fields(path=None, *, base=None):
    """Read authored values before changing the rig or deriving video defaults."""
    if path is None:
        data = {}
    elif isinstance(path, dict):
        data = deepcopy(path)
    else:
        path = Path(path).expanduser()
        if base is not None and (path.suffix or len(path.parts) > 1):
            path = base / path
        if not path.is_file() and not path.suffix and path.name == str(path):
            path = EXPERIMENTS / f"{path}.yaml"
        base = path.parent
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        # Never inherit a newer preset's retention or rectification in an old snapshot.
        if path.name == "experiment.yaml" and (path.parent / "manifest.json").is_file() and isinstance(data, dict):
            data.setdefault("rig_retention", "full")
            if isinstance(data.get("video"), dict):
                data["video"].setdefault("rectify", False)
    if not isinstance(data, dict):
        raise TypeError("实验需要 YAML 对象")
    if data.get("base") == "inspection04":
        # The UE preset shares the authored mission. Never follow a user-provided file chain.
        del data["base"]
        fields = yaml.safe_load((EXPERIMENTS / "inspection04.yaml").read_text(encoding="utf-8"))
        if not data.get("inspection", fields["inspection"]) or not data.get("camera_rig", fields["camera_rig"]):
            fields.pop("rig_retention", None)
        data = {**fields, **data}
    for key in ("calibration", "camera_rig"):
        if base is not None and isinstance(data.get(key), str):
            profile = Path(data[key]).expanduser()
            if profile.suffix or len(profile.parts) > 1:
                data[key] = str((base / profile).resolve())
    return data


def inspection04_imaging(backend):
    """Return just the authored rig and video choices for automatic or manual inspection."""
    if backend not in ("egl", "ue"):
        raise ValueError("04 巡检需要 EGL 或 UE 成像")
    preset = "inspection04-ue" if backend == "ue" else "inspection04"
    fields = experiment_fields(EXPERIMENTS / f"{preset}.yaml")
    return {name: fields[name] for name in ("camera_rig", "video")}


def standard_04(rig, backend):
    """Only an unmodified preset can follow a backend switch automatically."""
    if backend not in ("egl", "ue") or not rig:
        return False
    from .camera_rig import load_rig

    if isinstance(rig, dict) and rig.get("aircraft_id") == "04":
        # Compare the entire frozen assembly. Trusting its ID or a stale hash could lose edits.
        try:
            return rig == load_rig(inspection04_imaging(backend)["camera_rig"])
        except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError):
            # A detached assembly remains usable. The comparison in preflight reports the missing reference.
            return False
    return isinstance(rig, str) and rig == inspection04_imaging(backend)["camera_rig"]


def select_backend(fields, backend, *, standard=False):
    """Update an editable experiment, leaving explicit comparison rigs untouched."""
    video = fields["video"]
    if video["backend"] == "ue" and backend != "ue":
        for key in _UE_OPTIONS:
            video.pop(key, None)
    if standard and backend in ("egl", "ue"):
        imaging = inspection04_imaging(backend)
        fields["camera_rig"] = imaging["camera_rig"]
        video.update(imaging["video"])
    video["backend"] = backend


def _offset_change(actual, standard, parent, transform):
    """Only compare translations expressed in the same parent coordinates."""
    if actual[parent] != standard[parent]:
        return f" · {standard[parent]} → {actual[parent]}"
    offset = [actual[transform][i][3] - standard[transform][i][3] for i in range(3)]
    if not any(offset):
        return ""
    xyz = ", ".join(f"{value * 1000:.4g}" for value in offset)
    return f" · {actual[parent]} ΔXYZ ({xyz}) mm"


def rig_differences(cfg):
    """Describe 04 comparison settings without changing a custom assembly or old snapshot."""
    from .camera_rig import load_rig

    rig, video = cfg.get("camera_rig"), cfg["video"]
    if not rig or rig["aircraft_id"] != "04" or video["backend"] not in ("egl", "ue"):
        return []
    try:
        imaging = inspection04_imaging(video["backend"])
        standard = load_rig(imaging["camera_rig"])
    except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as exc:
        return [f"保留冻结装配，无法对照标准 04 预设 · {exc}"]
    differences = []
    if rig["rig_hash"] != standard["rig_hash"]:
        differences.append(f"对照装配 {rig['rig_hash'][:10]}，标准 {imaging['camera_rig']} {standard['rig_hash'][:10]}")
        for key, field, label in (("mounts", "mount_id", "安装或关节"), ("profiles", "profile_id", "镜头型号")):
            current = {row[field]: row for row in rig[key]}
            reference = {row[field]: row for row in standard[key]}
            changed = [k for k in sorted(current.keys() | reference.keys()) if current.get(k) != reference.get(k)]
            for name in changed:
                detail = ""
                if key == "mounts" and name in current and name in reference:
                    detail = _offset_change(current[name], reference[name], "parent_id", "T_parent_mount")
                differences.append(f"{label}变更 · {name}{detail}")
        actual = {row["camera_id"]: row for row in rig["resolved"]}
        for expected in standard["resolved"]:
            name = expected["camera_id"]
            if name not in actual:
                differences.append(f"缺少标准镜头 {name}")
                continue
            if any(actual[name][key] != expected[key] for key in ("mount_id", "T_mount_camera")):
                detail = _offset_change(actual[name], expected, "mount_id", "T_mount_camera")
                differences.append(f"{name} 安装位置或朝向变更{detail}")
            for key, unit in (("exposure_us", "µs"), ("fps", "Hz")):
                value = actual[name][key]
                if value != expected[key]:
                    differences.append(f"{name} {value} {unit}，标准 {expected[key]} {unit}")
    # Absence omits -Mega entirely. An explicit zero enables full-resolution MegaLights.
    grid = imaging["video"].get("ue_mega")
    if video["backend"] == "ue" and video.get("ue_mega") != grid:
        differences.append(f"MegaLights {video.get('ue_mega', '关闭')}，标准 {grid if grid is not None else '关闭'}")
    return differences


def calibration_mode(options):
    """Describe the effective behavior of a calibration waypoint in a validated experiment."""
    return "timed" if options.get("timed_calibration") else options["correction"]


def load_experiment(path=None, *, camera_rig=None, sensors=None, backend=None, rig_retention=None):
    """Merge a full or partial YAML experiment into fresh independent defaults."""
    cfg = deepcopy(DEFAULTS)
    data = experiment_fields(path)
    for name, values in data.items():
        # Keep the optional timing switch out of pre-existing visual batch fingerprints.
        if name == "timed_calibration":
            if not isinstance(values, bool):
                raise TypeError("timed_calibration 必须是布尔值")
            cfg[name] = values
            continue
        if (name, values) in (("rig_archive", "tar"), ("rig_video", "nvenc")):
            cfg[name] = values  # Keep old frozen experiments and batch fingerprints unchanged.
            continue
        if name not in cfg:
            raise ValueError(f"未知实验选项 {name}")
        if name in ("video", "odin", "sample"):
            options = _UE_OPTIONS if name == "video" else set()
            if not isinstance(values, dict) or values.keys() - cfg[name].keys() - options:
                raise ValueError(f"{name} 配置无效 {values}")
            cfg[name].update(values)
        else:
            cfg[name] = values
    video = cfg["video"]
    if backend is not None and backend != video["backend"]:
        standard = camera_rig is None and standard_04(cfg["camera_rig"], video["backend"])
        select_backend(cfg, backend, standard=standard)
    if camera_rig is not None:
        cfg["camera_rig"] = camera_rig
    if sensors is not None:
        cfg["sensors"] = sensors
    if rig_retention is not None:
        cfg["rig_retention"] = rig_retention
    if video["backend"] == "none" and cfg["camera_rig"] is not None:
        raise ValueError("无图模式不能启用 camera_rig，请移除装配或选择对应成像后端")
    retention = cfg["rig_retention"]
    if not isinstance(retention, str) or retention not in RIG_RETENTION:
        raise ValueError("rig_retention 仅支持 full、events 或 checkpoints")
    if retention != "full" and (cfg["camera_rig"] is None or not cfg["inspection"]):
        raise ValueError(f"rig_retention: {retention} 需要 camera_rig 和巡检录像")
    if "rig_archive" in cfg and (retention != "full" or not cfg["camera_rig"] or not cfg["inspection"]):
        raise ValueError("rig_archive 分卷需要多相机巡检和 full 原片留存")
    if "rig_video" in cfg and (not cfg["camera_rig"] or not cfg["inspection"]):
        raise ValueError("rig_video 需要多相机巡检")
    if cfg["camera_rig"] is not None:
        _configure_rig(cfg, data.get("video", {}))
    elif cfg["sensors"] != "all" or sensors is not None:
        raise ValueError("选择摄像头实例须显式提供 camera_rig")
    validate_disturbances(cfg["disturbances"])
    if cfg["correction"] is False:  # Plain YAML 'off' is a boolean.
        cfg["correction"] = "off"
    if cfg["correction"] not in ("off", "single", "multi"):
        raise ValueError("correction 仅支持 off / single / multi")
    if cfg.get("timed_calibration") and (cfg["correction"] != "off" or cfg["baseline_hold_s"]):
        raise ValueError("定时校准需要 correction=off，不能与视觉校准或分段悬停并用")
    if (cfg.get("timed_calibration") or video["backend"] == "none") and cfg["fault"] in (
        "restart", "timeout", "late_result", "delay_raw", "session_after",
    ):
        raise ValueError("该故障注入依赖视觉校准服务或其应用结果")
    if video["backend"] == "none":
        cfg.setdefault("timed_calibration", False)
        if cfg["correction"] != "off" or cfg["tag_search"]:
            raise ValueError("无图模式不能使用视觉校准和自动寻码，请选择定时校准或关闭校准")
        if cfg["inspection"] or cfg["shared_camera"] or cfg["strategy"] == "line":
            raise ValueError("无图模式不支持虚拟巡检录像、共享下视或视觉巡线")
        if (video["effects"] or video["fps_changes"] or video["drop"]
                or any(event["action"] in ("camera_stop", "hide_tags") for event in cfg["disturbances"])):
            raise ValueError("无图模式不支持相机效果、帧率变化、掉图或隐藏 Tag")
    if not isinstance(cfg["inspection"], bool) or (
        cfg["inspection"] and (cfg["baseline_hold_s"] or cfg["correction"] != "multi")
    ):
        raise ValueError("上位机巡检须开启 multi 校准，不能分段悬停")
    if cfg["inspection_rounds"] != []:
        from .inspection_media.rounds import validate_rounds

        validate_rounds(cfg)
    if cfg["gimbal_fps"] not in (30, 60) or (cfg["gimbal_fps"] == 60 and not cfg["inspection"]):
        raise ValueError("云台支持 30 Hz 或巡检模式下的 60 Hz")
    speed = cfg["cruise_m_s"]
    if speed is not None and (cfg["strategy"] != "straight" or isinstance(speed, bool)
                              or not 0 < speed <= 1.0):
        raise ValueError("巡航速度仅支持直线且不得超过仿真档案的 1 m/s")
    for flag in ("native_planner", "shared_camera", "shared_recording"):
        if not isinstance(cfg[flag], bool):
            raise TypeError(f"{flag} 必须是布尔值")
    if cfg["shared_recording"] and not cfg["shared_camera"]:
        raise ValueError("共享录像需要 shared_camera")
    if cfg["strategy"] == "avoid" and not cfg["native_planner"]:
        raise ValueError("自主避障需要 native_planner")
    if cfg["inspection"] and cfg["strategy"] == "hover_on_obstacle" and not cfg["native_planner"]:
        raise ValueError("上位机巡检不得使用模拟 CHECK_LINE 应答，请单独运行原生遇障悬停")
    if cfg["native_planner"] and (cfg["correction"] != "off" or cfg.get("timed_calibration") or cfg["strategy"] not in
                                  ("avoid", "hover_on_obstacle")):
        raise ValueError("原生规划仅用于不校准的避障或遇障悬停实验")
    if cfg["strategy"] not in ("straight", "line", "line_no_camera", "hover_on_obstacle", "avoid"):
        raise ValueError("未知航点实验策略")
    if cfg["generator"] not in ("step_position", "second_order_filter", "trapezoidal_profile",
                                "jerk_limited_s_curve", "path_follow"):
        raise ValueError("未知轨迹生成器")
    if cfg["tracker"] not in ("position_pd_dob", "trajectory_pd_dob"):
        raise ValueError("未知航点跟踪控制器")
    if cfg["motion_guard"] not in ("monitor", "off", "enforce"):
        raise ValueError("motion_guard 须为 monitor、'off' 或 enforce，YAML 中 off 要加引号")
    if cfg["motion_guard"] != "monitor" and cfg["strategy"] not in ("straight", "line", "line_no_camera"):
        raise ValueError("运动保护模式仅支持直线或巡线，其他策略须使用默认 monitor")
    if cfg["generator"] == "path_follow" and (
        cfg["strategy"] not in ("straight", "line", "line_no_camera") or cfg["tracker"] != "trajectory_pd_dob"
    ):
        raise ValueError("路径跟随只支持直线或巡线，须配合轨迹 PD+DOB")
    if not isinstance(cfg["tag_search"], bool) or (cfg["tag_search"] and cfg["correction"] == "off"):
        raise ValueError("自动寻码须选择单码或多码校准")
    for key in ("search_step_m", "search_dwell_s", "search_forward_clearance_m"):
        v = cfg[key]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not 0 <= v < math.inf:
            raise ValueError(f"{key} 须为非负有限值")
    if cfg["search_step_m"] and (not cfg["tag_search"] or not cfg["search_dwell_s"]):
        raise ValueError("分段寻码须启用自动寻码并设置正停留时间")
    if cfg["fault"] in ("miss_enroute", "lost_on_stop", "search_cancel", "search_odin",
                         "search_camera", "blocked") and not cfg["tag_search"]:
        raise ValueError("寻码故障注入须启用自动寻码")
    if cfg["fault"] == "preflight_service" and cfg["correction"] == "off":
        raise ValueError("飞前校准服务故障需要启用校准")
    if cfg["fault"] == "blocked" and cfg["strategy"] != "hover_on_obstacle":
        raise ValueError("阻挡注入须使用遇障悬停")
    exit_s = cfg["line_exit_after_s"]
    if not math.isfinite(exit_s) or exit_s < 0 or (exit_s and cfg["strategy"] != "line"):
        raise ValueError("视觉退出注入只支持已启用巡线相机的非负秒数")
    _vector(cfg["offset"], 3)
    odin, video = cfg["odin"], cfg["video"]
    if video["backend"] not in ("none", "opencv", "egl", "ue"):
        raise ValueError("video.backend 仅支持 none、opencv、egl 或 ue")
    if "ue_mega" in video and (video["backend"] != "ue" or type(video["ue_mega"]) is not int
                              or video["ue_mega"] not in (0, 1, 2)):
        raise ValueError("video.ue_mega 仅支持 UE 的光照网格 0、1 或 2")
    if "ue_core_limit" in video and (video["backend"] != "ue" or cfg["camera_rig"] is None
                                     or type(video["ue_core_limit"]) is not int or video["ue_core_limit"] <= 0):
        raise ValueError("video.ue_core_limit 需要本机 UE 装配和正整数")
    if video.keys() & (_UE_OPTIONS - {"ue_mega", "ue_core_limit"}) and ("ue_mega" not in video or cfg["camera_rig"] is None):
        raise ValueError("ue_opaque、ue_wpo_cm、ue_world_shadows 和 ue_no_ssao 仅用于本机 UE 装配和 ue_mega 光照网格")
    for key in ("ue_opaque", "ue_world_shadows", "ue_no_ssao"):
        if key in video and type(video[key]) is not bool:
            raise ValueError(f"video.{key} 必须为布尔值")
    if "ue_wpo_cm" in video and (type(video["ue_wpo_cm"]) is not int or video["ue_wpo_cm"] <= 0):
        raise ValueError("video.ue_wpo_cm 必须为正整数，单位 cm")
    if (cfg["camera_rig"] is None and video["backend"] in ("egl", "ue")
            and (not video["rectify"] or video["residual_px"] != 0)):
        raise ValueError(f"{video['backend'].upper()} 传感器必须显式指定 rectify: true, residual_px: 0")
    if video["backend"] == "ue" and (
        video["effects"] or cfg["fault"] in ("miss_enroute", "lost_on_stop")
        or any(event["action"] == "hide_tags" for event in cfg["disturbances"])
    ):
        raise ValueError("UE 的 JPEG 和 H.264 直通均不支持额外图像效果或隐藏 Tag")
    if video["backend"] != "none":
        from .camera import validate_effects

        validate_effects(video["effects"])
    if not isinstance(video["rectify"], bool):
        raise ValueError("video.rectify 需要 true 或 false")  # noqa: TRY004 - YAML validation uses ValueError.
    residual = video["residual_px"]
    if (isinstance(residual, bool) or not isinstance(residual, (int, float))
            or not 0 <= residual < math.inf):
        raise ValueError("video.residual_px 须为非负有限像素数")
    for name in ("bias", "drift_s", "drift_m", "turn_rad", "noise"):
        _vector(odin[name], 3)
    for jump in odin["jumps"]:
        _vector(jump, 4)
    for interval in odin["outages"]:
        _vector(interval, 2)
        if interval[1] <= interval[0]:
            raise ValueError("中断区间终点须晚于起点")
    if odin["wave"] is not None:
        if not isinstance(odin["wave"], dict) or set(odin["wave"]) != {"amplitude", "period_s"}:
            raise ValueError("波动误差需要 amplitude 和 period_s")
        _vector(odin["wave"]["amplitude"], 3)
        if not 0 < odin["wave"]["period_s"] < math.inf:
            raise ValueError("波动周期须为正数")
    if min(odin["noise"]) < 0 or any(
        not 0 <= v < math.inf
        for v in (
            odin["delay_s"],
            video["delay_s"],
            video["jitter_s"],
            cfg["sample"]["hold_s"],
            cfg["baseline_hold_s"],
        )
    ):
        raise ValueError("标准差、延迟、抖动和停留时间应为非负数")
    if not 0 < video["fps"] < math.inf or not 0 <= video["drop"] <= 1:
        raise ValueError("帧率须为正，丢帧概率应在 0～1 内")
    if not math.isfinite(video["clock_offset_s"]):
        raise ValueError("相机时钟偏移无效")
    if not 0 < cfg["sample"]["speed_m_s"] < math.inf:
        raise ValueError("样例速度应为正数")
    if cfg["sample"]["pose"] is not None:
        _vector(cfg["sample"]["pose"], 6)
    last_time = -1
    for change in video["fps_changes"]:
        _vector(change, 2)
        if change[1] <= 0 or change[0] <= last_time or change[0] < 0:
            raise ValueError("帧率变化须按 [非负递增时间, 正帧率] 给出")
        last_time = change[0]
    if cfg["fault"] not in (
        None,
        "preflight_service",
        "cancel",
        "restart",
        "session",
        "session_after",
        "timeout",
        "delay_raw",
        "slow_fusion",
        "late_result",
        "miss_enroute",
        "lost_on_stop",
        "search_cancel",
        "search_odin",
        "search_camera",
        "blocked",
    ):
        raise ValueError("未知校准状态切换实验")
    if cfg["shove"] is not None:
        _vector(cfg["shove"], 3)  # [lateral body acceleration, duration, time after trigger]
        if cfg["shove"][1] <= 0 or cfg["shove"][2] < 0:
            raise ValueError("受力时长须为正数，触发延迟须非负")
        if cfg["correction"] == "off" and not cfg["baseline_hold_s"]:
            raise ValueError("无校准受力对照需要设置 baseline_hold_s")
    if not isinstance(cfg["metrics"], list) or set(cfg["metrics"]) - {"cross_track", "startup_calls"}:
        raise ValueError("未知扩展指标")
    return cfg
