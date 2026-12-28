"""Build a browser-only inspection review. Original evidence stays in the recording."""

import json
import shutil
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
from pathlib import Path

from ..cameras.schema import select
from ..inspection_media.handoff import jpeg_receipt, navigation_ranges
from ..inspection_media.originals import check_record, load_archive, verify_volumes
from ..inspection_media.volume_io import local_proof
from ..inspection_media.rig_video import frame_path
from ..recording import batch_records, write_json
from ..replay import acquisition_identity, recorded_metrics, recording_inputs
from ..report import _lines, _link, _read
from .checks import (
    attach_visibility,
    capture_issues,
    coverage_rows,
    gates,
    geometry_audit,
    video_product,
)
from .evidence import (
    Exposure,
    camera_stats,
    check_original,
    checked_frames,
    exposures,
    group_exposures,
    local_file,
    rows_of,
    timeline,
    usage,
)
from .map import plot

# At 30 Hz this is 16 seconds. The browser requests only the selected block.
CHUNK_SIZE = 480
ASSETS = ("index.html", "review.js", "review.css")


def _asset(folder, name, output, suffixes=()):
    """Only include local references under the selected run or media directory."""
    asset = local_file(folder, name, suffixes)
    return _link(asset, output) if asset else None


def _archive(root, output, issues, originals):
    """Check the current index, optionally against an actual scan of the same run's volumes."""
    path = root / "original-archive.json"
    if not path.exists() and not path.is_symlink():
        if originals is not None:
            raise ValueError("实测分卷缺少本航次归档清单")
        return None, None
    try:
        if path.is_symlink():
            raise ValueError("清单不能是符号链接")
        index = load_archive(root)
        if originals is not None:
            originals.check_catalog(index)
        archives = []
        for item in index.archives:
            info = {
                k: item[k] for k in ("name", "sha256", "bytes", "count", "index", "index_sha256", "first", "last")
            }
            info["index_link"] = _asset(root, item["index"], output, (".json",))
            archives.append(info)
        return index.files, {
            "index_valid": True,
            "exposures_sha256": index.exposures_sha256,
            "archives": archives,
            "archive_bytes_verified": originals is not None,
        }
    except (ValueError, OSError, KeyError, TypeError) as exc:
        if originals is not None:
            raise
        issues.append(f"原片归档索引无效，所有缺片仍按缺失处理 · {exc}")
        return None, {"index_valid": False, "archives": [], "archive_bytes_verified": False}


def _legacy(root, output, down, verify, manifest):
    """Read the original gimbal PTS and stills. Never invent a second gimbal."""
    lens = manifest["camera"]

    def candidates():
        for row in down:
            path, error = check_original(root, row["path"], row["sha256"], lens["width"], lens["height"], False)
            cap = Exposure(
                row["t"],
                round(row["t"] * 1e9),
                row["frame"],
                row["frame"],
                _link(path, output) if path else None,
                error,
                1000 * row["latency_s"] if row["latency_s"] is not None else None,
                row["queued"],
                row["arrival_ns"],
                digest=row["sha256"],
            )
            yield "down", cap, path, lens

    return {"down": [cap for _, cap in checked_frames(candidates(), verify)]}


def _gimbal(folder, output, summary, cameras):
    """Associate the original JPEG by command, ticket and independent frame number."""
    events, photos = [], {}
    video = None
    for item in _read(folder / "inventory.json", []):
        name = item["ftp_path"].lstrip("/")
        meta = item["metadata"]
        if meta.get("command_id") != summary.get("command_id") or meta.get("mission_sequence") != summary.get(
            "ticket"
        ):
            continue
        if item["kind"] == "video":
            video = _asset(folder, "public/" + name, output, (".mp4",))
        elif item["kind"] == "image":
            capture = meta["exposure"]
            path, error = check_original(folder, "internal/" + name, item["sha256"], 1920, 1080, True)
            photos[capture["frame"]] = (_link(path, output) if path else None, error)
            events.append(
                {
                    "waypoint_index": meta["waypoint_index"],
                    "photo_no": meta["photo_no"],
                    "event_id": item["id"],
                    "t": capture["t"],
                    "errors": [error] if error else [],
                }
            )
    for row in _lines(folder / "gimbal.jsonl"):
        path, error = photos.get(row["frame"], (None, None if video else "无云台录像"))
        cameras.setdefault("gimbal", []).append(
            Exposure(
                row["t"],
                round(row["source_s"] * 1e9),
                row["frame"],
                row["frame"],
                path,
                error,
                (row["encoded_ns"] - row["sample_ns"]) / 1e6,
                row.get("packet_queue"),
                row["encoded_ns"],
                summary.get("command_id", ""),
                pts_ms=row["pts_ms"],
                video=video,
            )
        )
    return events, {
        "gimbal": {
            "video": video,
            "expected": summary.get("slots"),
            "received": summary.get("frames"),
            "missing": summary.get("dropped"),
        }
    }


def _media(root, folder, output, summary, specs, rig_hash, plan_hash, stamps, issues):
    """Read the v2 per-camera receipts and validate every original event image."""
    products = {}
    receipts = summary.get("per_camera") or {}
    for name, spec in specs.items():
        if not spec["outputs"]["record"]:
            continue
        item = receipts.get(name) or {}
        product = video_product(name, item, folder, output, stamps, rig_hash, spec,
                                direct=summary.get("rig_video") == "nvenc")
        product["required"] = spec["required"]
        products[name] = product
    events = []
    records = list(
        rows_of(folder / "events.jsonl", issues, ("event_id", "exposure_ns", "waypoint_index", "photo_no"))
    )
    ids = Counter(r["event_id"] for r in records)
    event_times = Counter(r["exposure_ns"] for r in records)
    for row in records:
        errors, images = [], {}
        if row.get("command_id") != summary.get("command_id") or row.get("mission_sequence") != summary.get(
            "ticket"
        ):
            errors.append("抓拍不属于本轮 03")
        if row.get("plan_hash") != plan_hash or row.get("rig_hash") != rig_hash:
            errors.append("抓拍引用的航线或装配摘要不符")
        if str(row.get("point_no")) != str(row.get("waypoint_index")):
            errors.append("航点编号不符")
        if not row["event_id"] or row["exposure_ns"] is None:
            errors.append("事件标识或曝光时刻缺失")
        if ids[row["event_id"]] > 1 or event_times[row["exposure_ns"]] > 1:
            errors.append("同一事件或曝光重复入账")
        candidates = stamps.get(row["exposure_ns"], [])
        for key, image in row.get("images", {}).items():
            spec = specs.get(key)
            capture = candidates[0][2].get(key) if len(candidates) == 1 else None
            if (
                not spec
                or not capture
                or not capture.matches(image)
                or (capture.packet and not jpeg_receipt(image))
                or key != image.get("camera_id")
                or image.get("rig_hash") != rig_hash
                or image.get("path") != frame_path(spec, capture.seq)
            ):
                errors.append(f"{key} 抓拍路由或曝光错误")
                continue
            # The down image is archived once in the record's frames/ outside media/.
            scope, name = (
                (folder, image.get("original_path")) if spec["outputs"]["snapshot"] else (root, image.get("path"))
            )
            if spec["outputs"]["snapshot"]:
                original = local_file(folder, name, (".jpeg", ".jpg"))
                if not original or not original.is_relative_to(folder / "cameras" / key):
                    errors.append(f"{key} 原片不在本路目录或已缺失")
                    continue
                # Event-only capture still archives the source JPEG for this exact exposure.
                _, source_error = check_original(
                    root, image["path"], image.get("sha256"), spec["width"], spec["height"], True
                )
                if source_error:
                    errors.append(f"{key} 源图 {source_error}")
            path, error = check_original(scope, name, image.get("sha256"), spec["width"], spec["height"], True)
            if error:
                errors.append(f"{key} {error}")
            elif capture.packet and path.stat().st_size != capture.checkpoint_bytes:
                errors.append(f"{key} 抓拍原片字节数不符")
            images[key] = {
                "seq": image.get("seq"),
                "session": image.get("session_id"),
                "frame": image.get("frame"),
                "sha256": image.get("sha256"),
                "path": _link(path, output) if path else None,
            }
        events.append(
            {
                "waypoint_index": row["waypoint_index"],
                "photo_no": row["photo_no"],
                "target_ids": row.get("target_ids"),
                "event_id": row["event_id"],
                "ns": row["exposure_ns"],
                "images": images,
                "errors": errors,
            }
        )
    return events, products


def _checkpoints(scene, events, by_time, checks, required):
    """Use the frozen checkpoint list as denominator, including missing and repeated events."""
    plan = scene.get("inspection_plan") or {}
    points = plan.get("checkpoints") or [p for p in scene.get("waypoints", []) if p.get("inspection")]
    targets = {p["id"]: p for p in plan.get("targets", [])}
    measured = {p["index"]: p for p in checks}
    for point in points:
        index = point["index"]
        rows = [e for e in events if e["waypoint_index"] == index]
        event = rows[0] if len(rows) == 1 else {}
        result = measured.get(index, {})
        errors = list(event.get("errors", []))
        faces = {
            name: targets[ident]["face"] for name, ident in point.get("target_ids", {}).items() if ident in targets
        }
        if len(rows) != 1:
            errors.append("缺少抓拍" if not rows else f"重复抓拍 {len(rows)} 次")
        if event and point.get("photo_no") and str(point["photo_no"]) != str(event["photo_no"]):
            errors.append("照片编号不符")
        if event and point.get("target_ids") and point["target_ids"] != event.get("target_ids"):
            errors.append("计划标牌与抓拍回执不匹配")
        t, group_id = event.get("t"), None
        if event.get("ns") is not None:
            candidates = by_time.get(event["ns"], [])
            if len(candidates) != 1:
                errors.append("曝光时刻缺失或不唯一")
            else:
                group_id, t, group = candidates[0]
                for key in sorted(set(faces) | required | set(event["images"])):
                    row = group.get(key)
                    receipt = event["images"].get(key)
                    if row and row.archive:
                        row.error = "抓拍要求本机保留原片，归档登记无法替代"
                    if row and row.checkpoint_bytes and not (receipt and receipt["path"]):
                        row.error = "缺少检查点原片，录像无法替代"
                        row.video = row.pts_ms = None
                    if (
                        not receipt
                        or not row
                        or row.error
                        or row.seq != receipt["seq"]
                        or row.frame != receipt["frame"]
                        or row.digest != receipt["sha256"]
                        or row.session != receipt["session"]
                    ):
                        errors.append(f"{key} 与原曝光索引不符")
                    elif row.retained_event and receipt["path"]:
                        row.path = receipt["path"]
        receipt_errors = errors
        errors = list(dict.fromkeys([*receipt_errors, *result.get("errors", [])]))
        details = {
            k: {
                field: row.get(field)
                for field in ("valid", "target_id", "cell_id", "witness_px", "corners_px", "visible_method")
            }
            for k, row in result.get("images", {}).items()
        }
        yield {
            "index": index,
            "aisle_id": point.get("aisle_id"),
            "level": point.get("level"),
            "photo_no": point.get("photo_no") or event.get("photo_no", str(index)),
            "faces": faces,
            "targets": point.get("target_ids"),
            "x": point.get("x"),
            "y": point.get("y"),
            "z": point.get("z"),
            "valid": False if errors else result.get("valid"),
            "errors": errors,
            "t": t,
            "group": group_id,
            "id": event.get("event_id"),
            "images": event.get("images", {}),
            "receipt_errors": receipt_errors,
            "details": details,
            "exposure_ns": event.get("ns"),
        }


def _coverage(root, dest, plan, warnings):
    """Preserve the trajectory scorer's own verdict. Missing evidence stays ungraded."""
    if not plan:
        return {}
    try:
        data = _read(root / "coverage.json")
        if data is None:
            from ..coverage import review_record

            data = review_record(root, output_dir=dest)
            write_json(dest / "coverage.json", data)
        if not isinstance(data, dict) or not isinstance(data.get("rounds", []), list) or any(
            not isinstance(entry, dict) for entry in data.get("rounds", [])
        ):
            raise ValueError("覆盖结果或分轮记录格式错误")
        if data.get("plan_hash") and data["plan_hash"] != plan.get("plan_hash"):
            raise ValueError("覆盖结果与冻结计划摘要不符")
        return data
    except ImportError:
        warnings.append("未安装覆盖核验模块。下列计数反映原片归档情况，通廊、换廊和架面覆盖尚未评分。")
        return {}
    except (OSError, ValueError, TypeError, KeyError, RuntimeError) as exc:
        warnings.append(f"覆盖未核验 · {exc}")
        return {}


def _script(path, callback, *args):
    """Use a local classic script, which works under file:// without a web server."""
    payload = json.dumps(args, allow_nan=False, ensure_ascii=False, separators=(",", ":")).replace("<", r"\u003c")
    path.write_text(f"{callback}({payload[1:-1]});\n", encoding="utf-8")


def _chunks(groups, positions, destination, number):
    """Write an index for fast binary search and load media references on demand."""
    index = []
    for start in range(0, len(groups), CHUNK_SIZE):
        block = groups[start : start + CHUNK_SIZE]
        rows = []
        for t, ns, group in block:
            key = next(iter(group.values())).source()
            rows.append([t, ns, {name: row.preview(t) for name, row in group.items()}, positions.get(key)])
        _script(destination / f"frames-{len(index)}.js", "reviewChunk", number, len(index), rows)
        index.append(block[0][0])
    return {"count": len(groups), "size": CHUNK_SIZE, "times": index}


def _maps(scene, groups, trace, changes, rounds, metrics, dest):
    """Clip each resident interval and use the same transform in standalone and browser views."""
    maps = []
    for i, sortie in enumerate(rounds, 1):
        lo = sortie["start_t"] if len(rounds) > 1 else None
        hi = sortie["end_t"] if len(rounds) > 1 else None
        start = lo if lo is not None else -float("inf")
        end = hi if hi is not None else float("inf")
        first = bisect_left(groups, start, key=lambda r: r[0])
        stop = bisect_right(groups, end, key=lambda r: r[0])
        sortie["frame_range"] = [first, stop]
        for p in sortie["points"]:
            if p["t"] is not None and not start <= p["t"] <= end:
                p["valid"], p["group"], p["t"] = False, None, None
                p["errors"].append("抓拍曝光越出本轮时间")
                p["receipt_errors"].append("抓拍曝光越出本轮时间")
        clearance = sortie["coverage"].get("clearance") or (metrics.get("clearance") if len(rounds) == 1 else None)
        sortie["clearance"] = clearance or {}
        sortie["changes"] = [row for row in changes if start <= row["t"] <= end]
        route = [r for r in trace if start <= r[0] <= end]
        svg, transform = plot(scene, route, sortie["coverage"], sortie["clearance"])
        (dest / f"coverage-{i}.svg").write_text(svg, encoding="utf-8")
        sortie["transform"] = transform
        maps.append(svg)
    return maps


def _coverage_geometry(score, manifest, identity):
    """Match the scorer's frozen GLB keys without rereading or relocating either model."""
    from ..ue.bridge import bind_geometry

    bind_geometry(identity.copy(), score)
    complete = "mesh_version" in identity and "mesh_version" in score
    models = score.get("models_sha256", {})
    if not isinstance(models, dict):
        raise TypeError("models_sha256 格式错误")
    hall = (manifest["scene"].get("world") or {}).get("asset")
    for role in ("hall", "aircraft"):
        key = str(Path(hall).with_name(f"{role}.glb")) if hall else None
        expected = manifest.get("assets", {}).get(key)
        if role not in models or not expected:
            complete = False
        elif models[role] != expected:
            raise ValueError(f"{role}.glb 摘要不符")
    return complete


def _rounds(root, output, manifest, identity, rig, specs, cameras, coverage, score_dir, warnings):
    """Join the planned inventory and archived camera products within each command."""
    legacy = not rig
    scene = manifest["scene"]
    plan = scene.get("inspection_plan") or {}
    required = {
        name
        for name, spec in specs.items()
        if spec["required"] and (spec["outputs"]["snapshot"] or spec["role"] == "navigation")
    }
    acquisition = acquisition_identity(manifest)
    if "rounds" in coverage:
        warnings.extend(coverage.get("errors", []))
    rounds = []
    stamps = defaultdict(list)
    groups = group_exposures(cameras, False) if not legacy else []
    for index, (t, ns, group) in enumerate(groups):
        stamps[ns].append((index, t, group))
    for i, summary in enumerate(manifest.get("inspections") or [manifest.get("inspection") or {}], 1):
        media = root / "media"
        if manifest.get("inspections"):
            media /= f"round-{i:02d}"
        if not media.resolve().is_relative_to(root):
            raise ValueError("媒体目录越出当前记录")
        receipt_issues = []
        events, products = (
            _gimbal(media, output, summary, cameras)
            if legacy
            else _media(
                root, media, output, summary, specs, rig["rig_hash"], plan.get("plan_hash"), stamps, receipt_issues
            )
        )
        score = coverage if "rounds" not in coverage else next(iter(coverage["rounds"][i - 1 : i]), {})
        identities = {
            **acquisition,
            "rig_hash": rig.get("rig_hash"),
            "plan_hash": plan.get("plan_hash"),
            "layout_hash": scene.get("layout_hash"),
            "ticket": summary.get("ticket"),
            "command_id": summary.get("command_id"),
        }
        # A resident report and the selected round must both agree with the recording.
        sources = (coverage, score) if "rounds" in coverage else (score,)
        mismatch = next((k for s in sources for k, v in identities.items() if k in s and s[k] != v), None)
        if mismatch:
            warnings.append(f"第 {i} 轮覆盖结果与记录的身份不符，停止采用 · {mismatch}")
            score = {}
        elif score:
            if missing := acquisition.keys() - score.keys():
                warnings.append(f"第 {i} 轮覆盖结果缺少 {', '.join(sorted(missing))}，仅核对已记录的身份")
            try:
                if not _coverage_geometry(score, manifest, identity):
                    warnings.append(f"第 {i} 轮覆盖结果或记录缺少网格版本或模型摘要，无法完整核对")
            except (TypeError, ValueError) as exc:
                warnings.append(f"第 {i} 轮覆盖结果与记录的几何身份不符，停止采用 · {exc}")
                score = {}
        measured = coverage_rows(plan, score)
        points = list(_checkpoints(scene, events, stamps, measured.pop("checkpoints"), required))
        if len(events) != len(points) or summary.get("photos") != len(points):
            receipt_issues.append("抓拍回执、事件与检查点总数不符")
        if not legacy:
            if summary.get("rig_hash") != rig["rig_hash"] or summary.get("plan_hash") != plan.get("plan_hash"):
                receipt_issues.append("媒体清单与冻结装配或计划不符")
            for name, spec in specs.items():
                if (
                    spec["required"]
                    and spec["outputs"]["snapshot"]
                    and (summary.get("photos_by_camera") or {}).get(name) != len(points)
                ):
                    receipt_issues.append(f"{name} 原片回执与计划数量不符")
        fields = (
            "ticket",
            "command_id",
            "start_t",
            "end_t",
            "terminal",
            "error",
            "photos",
            "landed",
            "scenario",
            "photos_by_camera",
            "max_capture_skew_ns",
        )
        rounds.append(
            dict(
                {k: summary.get(k) for k in fields},
                products=products,
                points=points,
                receipt_issues=receipt_issues,
                coverage=measured,
                links={
                    file: _asset(media, file, output)
                    for file in ("events.jsonl", "summary.json", "wire.jsonl", "inventory.json", "route.json")
                },
            )
        )
        if score.get("visibility_path"):
            visibility = local_file(score_dir, score["visibility_path"], (".jsonl",))
            if visibility:
                attach_visibility(visibility, measured, stamps, warnings)
                rounds[-1]["links"]["visibility.jsonl"] = _link(visibility, output)
            else:
                warnings.append("未找到覆盖评分列出的逐帧可见区间")
    return rounds, groups


def _record(root, source, output, number, profile, verify, originals):
    """Summarize a single run, retaining each resident sortie's independent receipts."""
    manifest = _read(root / "manifest.json")
    if not manifest and source:
        # A selected but incomplete batch attempt must remain selectable.
        failed = {
            "name": root.name,
            "farm": source.get("farm") or "待核记录",
            "outcome": source.get("outcome"),
            "unavailable": "缺少 manifest.json，无法核对轨迹、曝光和业务回执",
        }
        dest = output / f"run-{number}"
        dest.mkdir()
        write_json(dest / "summary.json", failed)
        _script(dest / "data.js", "reviewCase", number, failed)
        return failed
    if not manifest or manifest.get("mode") != "sitl":
        raise ValueError(f"需要隔离 SITL 记录 · {root.name}")
    scene, cfg = manifest["scene"], manifest["experiment"]
    plan = scene.get("inspection_plan") or {}
    world = scene.get("world") or {}
    layout = world.get("layout") or {}
    identity, rig = recording_inputs(root, manifest)
    warnings = [*source.get("missing", []), *identity.pop("warnings")]
    try:
        metrics = recorded_metrics(root, manifest)
    except (OSError, ValueError) as exc:
        metrics = {}
        warnings.append(f"未采用航次指标 · {exc}")
    rig = rig or {}
    legacy = not rig
    if legacy and originals is not None:
        raise ValueError("原片分卷只能用于多相机记录")
    specs = select(rig, cfg.get("sensors", "all")) if rig else {}
    origin = identity.get("origin_source_ns")
    retention = cfg.get("rig_retention", "full")
    issues = []
    if retention == "checkpoints" and (legacy or cfg.get("inspection") is not True):
        issues.append("checkpoints 需要开启多路巡检录像")
    summaries = manifest.get("inspections") or [manifest.get("inspection") or {}]
    try:
        ranges = navigation_ranges(cfg, summaries, specs)
    except ValueError as exc:
        issues.append(str(exc))
        ranges = None
    for summary in summaries:
        if (retention == "checkpoints") != (summary.get("rig_retention") == "checkpoints"):
            issues.append("巡检录像与曝光原片保留策略不符")
    if verify:
        originals = local_proof(root, manifest, originals)
    archived, inventory = _archive(root, output, issues, originals) if not legacy else (None, None)
    cameras = (
        {}
        if legacy
        else exposures(root, output, specs, rig["rig_hash"], identity.get("session_id"), verify, retention, issues,
                       archived, origin=origin, originals=originals, ranges=ranges)
    )
    del archived  # Drop the large path-to-digest index before scoring coverage.
    positions = {row.source(): None for rows in cameras.values() for row in rows}
    if (root / "timeline.jsonl").is_file():
        trace, period, down, failures, changes = timeline(root, legacy, positions)
    else:
        trace, period, down, failures, changes = [], None, [], [], []
        warnings.append("时间线文件缺失")
    if legacy:
        cameras = _legacy(root, output, down, verify, manifest)
    elif origin is not None:
        for captures in cameras.values():
            for row in captures:
                if not row.error and positions[row.source()] is None:
                    row.error, row.path = "曝光源帧或采样时刻与时间线不符", None
    dest = output / f"run-{number}"
    dest.mkdir()
    coverage = _coverage(root, dest, plan, warnings)
    score_dir = dest if (dest / "coverage.json").is_file() else root
    rounds, groups = _rounds(root, output, manifest, identity, rig, specs, cameras, coverage, score_dir, warnings)
    if legacy:
        groups = group_exposures(cameras, True)
    for index, (t, ns, group) in enumerate(groups):
        for name, cap in group.items():
            if cap.retained_event and not cap.path and not cap.video and not cap.error:
                cap.error = "此帧未留原片且没有可核对的录像"
            if cap.error:
                failures.append({"group": index, "t": t, "camera_id": name, "seq": cap.seq, "reason": cap.error})
    maps = _maps(scene, groups, trace, changes, rounds, metrics, dest)
    if not groups:
        warnings.append("没有可核对的曝光记录")
    if not trace:
        warnings.append("没有可核对的真值轨迹")
    if not manifest.get("finished_ns"):
        warnings.append("本次记录未正常收尾")
    if metrics.get("status") and metrics["status"] != manifest["status"]:
        warnings.append("记录与指标状态不一致")
    links = {
        file: _asset(root, file, output)
        for file in (
            "manifest.json",
            "metrics.json",
            "exposures.jsonl",
            "camera_rig.json",
            "timeline.jsonl",
            "flight-audit.json",
            "experiment.yaml",
            "scene.yaml",
            "inspection_plan.json",
            "native.json",
        )
    }
    links["coverage.json"] = _asset(score_dir, "coverage.json", output)
    if profile and profile.is_file() and not profile.is_symlink():
        links["profile.jsonl"] = _link(profile, output)
    result = {
        **identity,
        "name": root.name,
        "farm": layout.get("farm") or world.get("crop", {}).get("site") or scene.get("name") or "其他场地",
        "mode": manifest["mode"],
        "git": manifest.get("code", {}).get("git"),
        "seed": manifest.get("seed"),
        "layout": layout.get("layout_id"),
        "layout_hash": scene.get("layout_hash"),
        "planned": {k: len(plan.get(k, [])) for k in ("aisles", "transitions", "cells", "checkpoints")},
        "rig_hash": rig.get("rig_hash"),
        "aircraft": rig.get("aircraft_id"),
        "plan_hash": plan.get("plan_hash"),
        "legacy": legacy,
        "events_only": retention in ("events", "checkpoints"),
        "rig_retention": retention,
        "verify_images": verify,
        "backend": cfg.get("video", {}).get("backend"),
        "status": manifest["status"],
        "error": manifest.get("error"),
        "outcome": source.get("outcome"),
        "links": links,
        "warnings": warnings,
        "rounds": rounds,
        "controls": metrics.get("control", {}),
        "periods": period,
        "timing": metrics.get("timing") or {},
        "landed": metrics.get("landed"),
        "clearance": metrics.get("clearance") or {},
        "jobs": metrics.get("jobs", []),
        "resources": usage(profile, manifest, warnings),
        "failures": failures,
        "capture": manifest.get("rig_capture", {}),
        "camera": {key: camera_stats(rows) for key, rows in cameras.items()},
        "frames": _chunks(groups, positions, dest, number),
    }
    if "rig_video" in cfg:
        result["rig_video"] = cfg["rig_video"]
    result["capture_issues"] = [] if legacy else issues + capture_issues(result["camera"], specs, result["capture"])
    if inventory is not None:
        links["original-archive.json"] = _asset(root, "original-archive.json", output)
        offline = Counter(r.archive for rows in cameras.values() for r in rows if r.archive)
        inventory["offline"] = sum(offline.values())
        for item in inventory["archives"]:
            item["offline"] = offline[item["name"]]
        for key, rows in cameras.items():
            result["camera"][key]["archived"] = sum(bool(r.archive) for r in rows)
        result["original_archive"] = inventory
        if inventory["offline"] and not inventory["archive_bytes_verified"]:
            warnings.append(
                f"{inventory['offline']} 张原片仅有离线归档登记。已核对本机索引和曝光日志，未复核归档包及其中的原片。"
            )
    for sortie in rounds:
        sortie["gates"] = gates(result, sortie)
    proof = root / "geometry-audit.json"
    if proof.exists() or proof.is_symlink():
        try:
            audit = geometry_audit(root, manifest, metrics, result["aircraft"])
            json.dumps(audit, allow_nan=False)
            result["geometry_audit"] = audit
            links[proof.name] = _asset(root, proof.name, output)
        except (ValueError, TypeError, KeyError, AttributeError, OSError, OverflowError, RecursionError) as exc:
            warnings.append(f"几何复核未采用 · {exc}。仍显示原始净空与告警。")
    write_json(dest / "summary.json", result)
    _script(dest / "data.js", "reviewCase", number, dict(result, maps=maps, trace=trace))
    return {key: result[key] for key in ("name", "farm", "backend", "layout", "aircraft")}


def generate(records, output, *, verify_images=False, originals=None):
    """Produce a new offline report directory, never editing or copying original runs."""
    if originals is not None:
        records = list(records)
        if len(records) != 1 or (Path(records[0]) / "batch.json").is_file():
            raise ValueError("原片分卷只适用于单个航次")
        if isinstance(originals, (str, Path)):
            originals = verify_volumes(records[0], originals)
        check_record(records[0], originals)
        verify_images = True
    output = Path(output).expanduser().resolve()
    if output.exists() and (not output.is_dir() or any(output.iterdir())):
        raise FileExistsError(f"请选择空目录 · {output}")
    output.mkdir(parents=True, exist_ok=True)
    catalog = []
    for location in records:
        path = Path(location).expanduser().resolve()
        rows = batch_records(path) if (path / "batch.json").is_file() else [({}, path)]
        profile = path.with_name(path.name + "-profile.jsonl")
        for source, root in rows:
            print(f"读取 {path.name} / {root.name}", flush=True)
            if not root.resolve().is_relative_to(path):
                raise ValueError("批次记录不在所选目录中")
            entry = _record(root.resolve(), source, output, len(catalog), profile, verify_images, originals)
            catalog.append(dict(entry, batch=None if path == root else path.name))
    if not catalog:
        raise ValueError("未指定记录")
    _script(output / "catalog.js", "reviewCatalog", catalog)
    for name in ASSETS:
        shutil.copyfile(Path(__file__).with_name(name), output / name)
    return output / "index.html"
