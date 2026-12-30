"""Verify one recording before opening it in Qt, a UE export or the offline review.

Use the frozen inputs, never current presets. Large streams and assets are checked
by their consumers so a preview does not have to read the entire flight twice.
"""

from contextlib import closing
from math import isfinite
from pathlib import Path

from .recording import capture_identity, iter_streams, sha256
from .scene import read_document


def _snapshot(path):
    if path.is_symlink():
        raise ValueError(f"记录快照不应为符号链接 {path.name}")
    if not path.exists():
        return None
    data = read_document(path)
    if not isinstance(data, dict):
        raise ValueError(f"记录快照需要对象 {path.name}")  # noqa: TRY004 - malformed snapshot
    return data


def _match(source, expected, label):
    """Older snapshots can omit identifiers. A conflicting declaration is never advisory."""
    if not isinstance(source, dict):
        raise ValueError(f"{label} 需要对象")  # noqa: TRY004 - malformed snapshot
    for key in (source.keys() & expected.keys()) - {"warnings"}:
        if source[key] != expected[key]:
            raise ValueError(f"{label} 与航次不符 · {key}")


def acquisition_identity(manifest):
    """Use the same known identifiers in metrics, coverage and the offline review."""
    capture = manifest.get("rig_capture", {})
    expected = {
        "run_id": manifest.get("run_id"),
        "session_id": manifest.get("rig_pipeline", {}).get("session_id") or capture.get("session_id"),
        "origin_source_ns": capture.get("origin_source_ns"),
    }
    return {key: value for key, value in expected.items() if value is not None}


def recorded_metrics(path, manifest):
    """Use only metrics from this acquisition. Early summaries omit clock identifiers."""
    metrics = _snapshot(Path(path) / "metrics.json")
    if metrics is None:
        raise FileNotFoundError("原记录缺少 metrics.json")
    known = acquisition_identity(manifest)
    _match(metrics, known, "metrics.json")
    _match(metrics.get("rig_capture", {}), known, "metrics.json 采集回执")
    return metrics


def _layout(root, scene, identity):
    """Check L1 derivatives without regenerating the planner or rebuilding a local GLB."""
    from .factory.multihall import SUPPORTED_MESH_VERSIONS
    from .inspection_plan import plan_hash
    from .layout import layout_digests, layout_hash, load_layout
    from .ue.bridge import layout_identity

    world = scene["world"]
    layout = world["layout"]
    warnings = identity["warnings"]
    if "schema_version" not in layout:
        if "run_id" in identity or ("layout_hash" in scene and scene["layout_hash"] != layout_hash(layout)):
            raise ValueError("场地快照缺少 L1 版本或与布局摘要不符")
        warnings.append("旧记录缺少完整 L1 布局，不能核对网格与器官绑定")
        return
    digests = layout_digests(load_layout(layout))
    if scene.get("layout_hash") != digests["layout_hash"]:
        raise ValueError("记录缺少匹配的 L1 布局摘要")
    _match(scene.get("layout_digests", {}), digests, "布局派生摘要")
    identity.update(layout_identity(world, digests))
    if type(identity["mesh_version"]) is not int or identity["mesh_version"] not in SUPPORTED_MESH_VERSIONS:
        raise ValueError(f"未知原生几何版本 mesh_version={identity['mesh_version']}")
    if "mesh_version" not in world["crop"]:
        warnings.append("旧记录未声明网格版本，按历史版本 1 核对")
    snapshot = _snapshot(root / "scene.yaml")
    if snapshot is not None:
        portable = snapshot.get("world", {}).get("layout", snapshot)
        if layout_hash(portable) != identity["layout_hash"]:
            raise ValueError("scene.yaml 与冻结布局不符")
    plan = scene.get("inspection_plan", {})
    saved = _snapshot(root / "inspection_plan.json")
    if saved is not None and saved != plan:
        raise ValueError("inspection_plan.json 与航次冻结计划不符")
    if "version" in plan or "route_hash" in plan or "run_id" in identity:
        if (type(plan.get("version")) is not int or plan["version"] != 1 or plan.get("plan_hash") != plan_hash(plan)
                or plan.get("route_hash") != digests["route_hash"]
                or plan.get("waypoints") != scene.get("waypoints") or plan.get("targets") != world.get("targets")):
            raise ValueError("巡检计划版本、摘要、航点或目标与冻结场地不符")
        identity["plan_hash"] = plan["plan_hash"]
    else:
        warnings.append("旧记录缺少可复算的巡检计划摘要")


def _assembly(root, manifest, identity):
    """A named preset cannot stand in for a recorded, resolved calibration."""
    cfg = manifest["experiment"]
    stored = _snapshot(root / "camera_rig.json")
    supplied = cfg.get("camera_rig", stored)
    if supplied is None and manifest.get("rig_hash"):
        supplied = stored
    if supplied is None and stored is None and not any(
        manifest.get(k) for k in ("rig_hash", "rig_pipeline", "rig_capture")
    ):
        return
    from .cameras.schema import load_rig, select

    if (not isinstance(supplied, dict) or not supplied.get("rig_hash") or not supplied.get("resolved")
            or manifest.get("camera_rig", "camera_rig.json") != "camera_rig.json"):
        raise ValueError("记录缺少冻结的相机装配，不能使用当前预设替代")
    rig = load_rig(supplied)
    identity["rig_hash"] = rig["rig_hash"]
    if stored is None:
        identity["warnings"].append("缺少 camera_rig.json，仅使用航次内嵌的冻结装配")
    elif stored != supplied and (not stored.get("resolved") or not stored.get("rig_hash")
                                 or load_rig(stored)["rig_hash"] != rig["rig_hash"]):
        raise ValueError("camera_rig.json 与航次冻结装配不符")
    selected = select(rig, cfg.get("sensors", "all"))
    for section in ("rig_pipeline", "rig_capture"):
        routes = manifest.get(section, {}).get("cameras")
        if routes is not None and routes.keys() != selected.keys():
            raise ValueError(f"{section} 相机列表与冻结装配选择不符")
    return rig


def check_recording(path, manifest):
    """Return portable identity fields plus warnings. Refuse mixed flights and revisions."""
    return recording_inputs(path, manifest)[0]


def station_executions(manifest, events):
    """Match in submission order. A raw controller ticket can recur under a new lease."""
    executions = manifest.get("executions") or events  # Early recordings only saved the event.
    if len(executions) != len(events):
        raise ValueError("清单与时间线的航点提交次数不符")
    for saved, event in zip(executions, events, strict=True):
        if saved["ticket"] != event.get("ticket") or any(
            key in saved and key in event and saved[key] != event[key] for key in ("request", "points")
        ):
            raise ValueError("执行副本与提交请求不符")
        request = saved.get("request", {})
        if "session" in request and request["session"] != manifest.get("station_id"):
            raise ValueError("提交请求不属于当前会话")
    return executions


def recording_inputs(path, manifest):
    """Also return the verified rig, even if only the original sidecar has survived."""
    from .ue.bridge import bind_geometry

    root = Path(path)
    scene = manifest["scene"]
    world = scene.get("world", {})
    pipeline = manifest.get("rig_pipeline", {})
    capture = manifest.get("rig_capture", {})
    warnings = []
    identity = {"warnings": warnings}
    if run_id := manifest.get("run_id"):
        identity["run_id"] = run_id
    if manifest.get("layout_hash", scene.get("layout_hash")) != scene.get("layout_hash"):
        raise ValueError("记录布局摘要与场地快照不匹配")
    if "layout" in world:
        _layout(root, scene, identity)
        asset = world.get("asset")
        if asset in manifest.get("assets", {}):
            identity["hall_sha256"] = manifest["assets"][asset]
        elif asset:
            warnings.append("旧记录缺少厂房 GLB 摘要，不能核对原始模型字节")
    elif scene.get("layout_hash"):
        raise ValueError("布局摘要缺少对应的场地快照")
    rig = _assembly(root, manifest, identity)
    if manifest["experiment"].get("video", {}).get("backend") == "none" and (
        rig or any(manifest.get(key) is not None for key in ("camera", "image_camera", "calibration"))
    ):
        raise ValueError("无图记录与相机快照不符")
    if session := pipeline.get("session_id"):
        identity["session_id"] = session
        binding = {}
        if run_id or (root / "timeline.jsonl").is_file():
            # This binding precedes every truth row. No second full timeline pass.
            with closing(iter_streams(root, ("capture", "truth"))) as rows:
                binding = next(rows, {})
        if run_id:
            expected = capture_identity(manifest, pipeline)
            if (binding.get("stream") != "capture" or binding.get("native_sha256") != expected.get("native_sha256")
                    or any(binding.get(k) != v for k, v in expected.items())):
                raise ValueError("时间线、航次与采集会话的绑定不符")
        elif binding.get("stream") == "capture" and binding.get("run_id"):
            raise ValueError("时间线已有航次号，但 manifest.json 缺少对应航次号")
        else:
            warnings.append("旧记录缺少独立航次号，按采集会话核对曝光")
    elif run_id and capture.get("session_id"):
        raise ValueError("采集回执与航次缺少对应的采集会话")
    elif "rig_hash" in identity and manifest.get("status") != "running":
        warnings.append("记录缺少采集会话，无法确认完整的航次关联")
    if capture.get("origin_source_ns") is not None:
        if type(capture["origin_source_ns"]) is not int:
            raise ValueError("采集源时钟起点必须为整数纳秒")
        identity["origin_source_ns"] = capture["origin_source_ns"]
    elif session and manifest.get("status") != "running":
        warnings.append("缺少曝光源时钟起点，无法核对绝对源时刻")
    native = _snapshot(root / "native.json")
    if "native_sha256" in pipeline and (native is None or sha256(root / "native.json") != pipeline["native_sha256"]):
        raise ValueError("原生层采集清单 native.json 缺失或摘要不符")
    if native is not None:
        bind_geometry(identity, native)
        _match(native, identity, "原生层")
        if native.get("revision", identity.get("layout_revision")) != identity.get("layout_revision"):
            raise ValueError("原生层与布局修订不符")
        for key in ("geometry_sha256", "organ_hash"):
            if key in native:
                identity[key] = native[key]
    elif ("layout_hash" in identity and session and manifest["experiment"].get("video", {}).get("backend") == "ue"):
        warnings.append("旧记录缺少 native.json，无法核对原生网格和器官表摘要")
    for source in (manifest, scene, manifest.get("plan_preflight", {}), pipeline, capture):
        bind_geometry(identity, source)
        _match(source, identity, "记录身份")
    return identity, rig


def exposure_clock(row):
    """Keep the scheduled, sampled and source clocks together when joining camera records."""
    return (row["t"], row["exposure_ns"], row["sample_ns"],
            row.get("source_s"), row.get("source_ns"), row.get("sample_delta_ns"))


def same_exposure(receipt, frame):
    """Business stills and camera-local PTS both refer to an original FDM exposure."""
    return (receipt["frame"] == frame.get("source_frame", frame["frame"])
            and exposure_clock(receipt) == exposure_clock(frame)
            and all(receipt.get(k) == frame.get(k)
                    for k in ("h264_sha256", "h264_bytes", "keyframe", "gray_sha256", "gray_bytes"))
            and all(receipt[k] == frame[k] for k in ("camera_id", "seq", "sha256", "session_id", "rig_hash", "path")))


def exposure_time_matches(row, origin):
    """Compare scheduled and sampled nanoseconds, using the original clock when available."""
    if origin is None and "source_ns" not in row and "sample_delta_ns" not in row:
        return True  # Early records only preserve the nominal exposure and relative t.
    source, delta, exposure = row.get("source_ns"), row.get("sample_delta_ns"), row.get("exposure_ns")
    if (type(source) is not int or type(delta) is not int or type(exposure) is not int
            or not 0 <= delta == source - exposure):
        return False
    stamp = row.get("source_s")
    return origin is None or (type(stamp) in (int, float) and isfinite(stamp) and round(stamp * 1e9) == origin + source)
