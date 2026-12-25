"""Shared experiment configuration. YAML uses m, s and degrees, except pose in rad."""

import math
from copy import deepcopy
from pathlib import Path

import yaml

from .disturbances import validate as validate_disturbances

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
    "tag_search": False,
    "search_forward_clearance_m": 0.0,  # Explicitly surveyed space beyond the final point.
    "search_step_m": 0.0,  # Nonzero requires the experimental controller build.
    "search_dwell_s": 0.5,
    "line_exit_after_s": 0.0,  # Isolated camera failure experiment. Zero leaves it running.
    "correction": "off",
    "inspection": False,  # Local protocol + synthetic gimbal, available only with SITL.
    "inspection_rounds": [],  # Ordered sorties sharing one flight graph and odometry session.
    "gimbal_fps": 30,  # Independent virtual side camera, always 1920 x 1080.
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


def load_experiment(path=None):
    """Merge a full or partial YAML experiment into fresh independent defaults."""
    cfg = deepcopy(DEFAULTS)
    if path is None:
        return cfg
    if isinstance(path, dict):
        data = deepcopy(path)
    else:
        path = Path(path).expanduser()
        if not path.is_file() and not path.suffix and path.name == str(path):
            path = Path(__file__).with_name("experiments") / f"{path}.yaml"
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        # Old recording snapshots predate rectification and always contained raw frames.
        if (path.name == "experiment.yaml" and (path.parent / "manifest.json").is_file()
                and isinstance(data, dict) and isinstance(data.get("video"), dict)):
            data["video"].setdefault("rectify", False)
        if isinstance(data, dict) and isinstance(data.get("calibration"), str):
            profile = Path(data["calibration"]).expanduser()
            if profile.suffix or len(profile.parts) > 1:
                data["calibration"] = str((path.parent / profile).resolve())
    if not isinstance(data, dict):
        raise TypeError("实验需要 YAML 对象")
    for name, values in data.items():
        if name not in cfg:
            raise ValueError(f"未知实验选项 {name}")
        if name in ("video", "odin", "sample"):
            if not isinstance(values, dict) or values.keys() - cfg[name].keys():
                raise ValueError(f"{name} 配置无效 {values}")
            cfg[name].update(values)
        else:
            cfg[name] = values
    validate_disturbances(cfg["disturbances"])
    if cfg["correction"] is False:  # Plain YAML 'off' is a boolean.
        cfg["correction"] = "off"
    if cfg["correction"] not in ("off", "single", "multi"):
        raise ValueError("correction 仅支持 off / single / multi")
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
    if cfg["native_planner"] and (cfg["correction"] != "off" or cfg["strategy"] not in
                                  ("avoid", "hover_on_obstacle")):
        raise ValueError("原生规划仅用于不校准的避障或遇障悬停实验")
    if cfg["strategy"] not in ("straight", "line", "line_no_camera", "hover_on_obstacle", "avoid"):
        raise ValueError("未知航点实验策略")
    if cfg["generator"] not in ("step_position", "second_order_filter", "trapezoidal_profile",
                                "jerk_limited_s_curve"):
        raise ValueError("未知轨迹生成器")
    if cfg["tracker"] not in ("position_pd_dob", "trajectory_pd_dob"):
        raise ValueError("未知航点跟踪控制器")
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
    if video["backend"] not in ("opencv", "egl", "ue"):
        raise ValueError("video.backend 仅支持 opencv、egl 或 ue")
    if video["backend"] in ("egl", "ue") and (not video["rectify"] or video["residual_px"] != 0):
        raise ValueError(f"{video['backend'].upper()} 传感器必须显式指定 rectify: true, residual_px: 0")
    if video["backend"] == "ue" and (
        video["effects"] or cfg["fault"] in ("miss_enroute", "lost_on_stop")
        or any(event["action"] == "hide_tags" for event in cfg["disturbances"])
    ):
        raise ValueError("UE 直传原始 JPEG，目前不支持额外图像效果或隐藏 Tag")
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
