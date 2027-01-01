"""Resolve the same flight inputs for the workbench, CLI, batch and manual station.

This layer never starts a renderer, ROS node or vehicle. The worker rechecks
the frozen mission and the actual private network before dispatch.
"""

from pathlib import Path

from .experiment import RIG_RETENTION, load_experiment, navigation_lenses
from .scene import load_scene


def resolve_inputs(scene, camera, opts):
    """Resolve the inputs used both for the batch fingerprint and for the actual run."""
    # A change of mount moves the calibration offset and the nominal framing height.
    # Manual missions have their own submitted waypoints, independent of this survey.
    rig = opts["camera_rig"] if opts["inspection"] else None
    scene = load_scene(scene, rig=rig)
    if opts["video"]["backend"] == "none":
        return scene, None, None
    if opts["camera_rig"]:
        physical, assumed = navigation_lenses(opts)
    else:
        from .camera import load_camera, scene_camera

        physical = scene_camera(scene, camera)
        assumed = load_camera(opts["calibration"] or camera)
    if any(physical[k] != assumed[k] for k in ("width", "height")):
        raise ValueError("实际与算法标定分辨率应相同。请为对应图像尺寸设置算法标定。")
    return scene, physical, assumed


def prepare(mode, scene, camera, experiment, seed, *, manual=False):
    """Build a detached recorder spec. Keep control and output handles out of editable inputs."""
    if type(seed) is not int or seed < 0 or mode not in ("sample", "sitl", "flight"):
        raise ValueError("种子应为非负整数，模式需为 sample、flight 或 sitl")
    opts = load_experiment(experiment)
    if manual and mode != "sitl":
        raise ValueError("ground_station 手动控制只适用于隔离 SITL")
    if mode != "sitl" and (opts["video"]["backend"] == "none" or opts.get("timed_calibration")):
        raise ValueError("无图模式和机载定时校准仅用于隔离 SITL")
    source = scene
    scene, physical, assumed = resolve_inputs(scene, camera, opts)
    world = scene.get("world", {})
    backend = opts["video"]["backend"]
    if backend == "egl" and (mode != "sitl" or world.get("model") != "factory"):
        raise ValueError("EGL 传感器仅用于携带工厂模型的隔离 SITL")
    if backend == "ue" and (mode != "sitl" or not world.get("crop")):
        raise ValueError("UE 传感器仅用于种植工厂的隔离 SITL")
    if backend == "ue" and world.get("layout") and not opts["camera_rig"]:
        raise ValueError("UE 多廊成像需选择摄像头装配，例如 04")
    if mode != "sitl" and any(opts[key] for key in ("inspection", "shared_camera", "native_planner", "disturbances")):
        raise ValueError("巡检媒体、共享采集、原生规划和事件扰动必须使用隔离 SITL")
    if opts["native_planner"] and "lidar" not in world:
        raise ValueError("原生规划需要 world.lidar 扫描配置")
    if mode == "sitl":
        from .sitl.mission import layout_preflight

        # An editor may have expanded the nominal plan before a custom rig was
        # selected. Accept that source, but never silently repair a third plan.
        if isinstance(source, dict) and "inspection_plan" in source:
            from .inspection_plan import build_plan

            existing = source["inspection_plan"]
            if existing != scene.get("inspection_plan") and (
                not opts["camera_rig"] or not world.get("layout") or existing != build_plan(world["layout"])
            ):
                raise ValueError("冻结计划与当前场地不一致，请重新生成任务")
        layout_preflight(scene, opts)
    return {"mode": mode, "scene": scene, "camera": physical, "calibration": assumed,
            "experiment": opts, "seed": seed}


def resources(spec, *, manual=False):
    """Collect missing resources for this choice only, including UE's actual native binding."""
    if spec["mode"] != "sitl":
        return []
    from .sitl.isolation import flight_paths, planner_available, probe_namespace
    from .sitl.versions import visual_issues

    options = spec["experiment"]
    backend = options["video"]["backend"]
    _, paths, missing = flight_paths(spec, manual)
    if manual:
        # Desktop and development sessions can have different AppArmor permissions.
        try:
            probe_namespace()
        except (OSError, RuntimeError) as exc:
            missing.append(str(exc))
    missing.extend(visual_issues(Path(paths["VISUAL_SIM_STACK"]), options, manual=manual))
    if options["native_planner"] and not planner_available():
        missing.append("未找到原生规划器和桥，请以 VISUAL_SIM_AVOIDANCE=1 构建隔离副本")
    world = spec["scene"].get("world", {})
    if backend == "egl" and not (Path(__file__).parent / "local/egl/_warehouse.so").is_file():
        missing.append("缺少 EGL 模块，请先执行 bash visual_simulation/egl/build.sh")
    if backend == "ue" and "VISUAL_SIM_UE_DATA" in paths:
        from .ue.multicam import check_data, legacy_layout

        site = world["crop"]["site"]
        try:
            check_data(site, spec["scene"].get("layout_hash", legacy_layout(site)), world,
                       data=paths["VISUAL_SIM_UE_DATA"])
        except (OSError, ValueError, KeyError, TypeError) as exc:
            missing.append(f"UE 场地数据不可用 · {exc}")
    return missing


def describe(spec, *, manual=False, output=None, missing=None):
    """Summarize precisely the selected inputs, without publishing or dispatching them."""
    from .capacity import storage_summary

    scene, options = spec["scene"], spec["experiment"]
    layout = scene.get("world", {}).get("layout")
    site = scene["name"]
    if layout:
        site = f"{layout['layout_id']} r{layout['revision']} · {scene['layout_hash'][:12]}"
    control = "ground_station 手动" if manual else "自动实验"
    if spec["mode"] != "sitl":
        control = "记录生成 · 无飞控"
    lines = [f"{site} · {options['video']['backend'].upper()} · {control} · 种子 {spec['seed']}"]
    if spec["mode"] == "sitl" and not manual:
        lines.append(f"参考 · {options['generator']} · 运动保护 · {options['motion_guard']}")
    calibration = "定时 · 每个校准点停留 5 秒" if options.get("timed_calibration") else {
        "off": "关闭", "single": "视觉单码", "multi": "视觉多码",
    }[options["correction"]]
    lines.append(f"校准 · {calibration}")
    if options["video"]["backend"] == "ue":
        lines.append(f"科研照明 · MegaLights {options['video'].get('ue_mega', '关闭')}")
        if options["video"].get("ue_opaque"):
            lines.append("跳过半透明光照体积更新，仅适用于没有受光半透明物体的场景")
        if radius := options["video"].get("ue_wpo_cm"):
            lines.append(f"光追形变半径 {radius} cm，范围外的动态阴影可能变化")
        if options["video"].get("ue_world_shadows"):
            lines.append("MegaLights 直接追踪场景几何，关闭屏幕空间追踪，接触阴影可能变化")
        if options["video"].get("ue_no_ssao"):
            lines.append("关闭屏幕空间环境光遮蔽，叶片交叠处等局部暗部可能变亮")
        if cores := options["video"].get("ue_core_limit"):
            lines.append(f"本机 UE 按 {cores} 核分配工作线程，其他仿真进程仍使用全部可用核心")
    if layout:
        plan = scene["inspection_plan"]
        purpose = "预览计划，实际提交另检" if manual else "计划"
        lines.append(f"{purpose} {plan['plan_hash'][:12]} · {len(plan['aisles'])} 廊 · "
                     f"{len(plan['cells'])} 架面层位 · {len(plan['checkpoints'])} 抓拍点")
    if options["video"]["backend"] == "none":
        lines.append("无图 · 保留模拟 Odin、外部定位和飞控记录，不启用虚拟相机或巡线")
    elif rig := options["camera_rig"]:
        from .camera_rig import cameras
        from .experiment import rig_differences

        lenses = cameras(rig, options["sensors"])
        lines.append(f"机型 {rig['aircraft_id']} · {rig['rig_id']} · {rig['rig_hash'][:12]}")
        lines.extend(f"{name} · {c['width']}×{c['height']} · {c['fps']:g} Hz · {c['exposure_us']:.3f} µs"
                     for name, c in lenses.items())
        lines.extend(f"对照差异 · {note}" for note in rig_differences(options))
        if options["inspection"]:
            mode = options.get("rig_retention", "full")
            lines.append(f"巡检录像 · {mode} · {RIG_RETENTION[mode]}")
            if options.get("rig_video") == "nvenc":
                renderer = "本机 Linux UE" if options["video"]["backend"] == "ue" else "EGL"
                lines.append(f"{renderer} 纹理直通 NVENC H.264 · 共享下视灰度 · 保留同步抓拍和逐帧索引")
            elif mode != "full":
                lines.append("仅精简录像镜头在录像期间留存的 JPEG，采样频率、逐帧处理和录像不变。")
        else:
            lines.append("全部订阅原片 · 未启用自动巡检驱动")
    else:
        lens = spec["camera"]
        lines.append(f"下视 {lens['name']} · {lens['width']}×{lens['height']} · {options['video']['fps']:g} Hz"
                     + (" · 巡检媒体" if options["inspection"] else " · 单路记录"))
    # These are the sensor profiles, before applying the output rectification grid.
    if spec["camera"] is not None:
        different = [key for key in ("K", "D", "T_fcu_camera") if spec["camera"][key] != spec["calibration"][key]]
        if different:
            lines.append(f"下视物理与算法标定差异 · {', '.join(different)}")
    lines.append(storage_summary(spec, output, manual=manual))
    if missing is None:
        missing = resources(spec, manual=manual)
    lines.extend(f"缺项 · {item}" for item in missing)
    return "\n".join(lines)
