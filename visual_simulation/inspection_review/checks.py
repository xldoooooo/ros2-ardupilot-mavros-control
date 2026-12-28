"""Audit plan denominators, video indexes and capture receipts without modifying a run."""

from collections import Counter
from math import isfinite
from pathlib import Path

from ..inspection_media.handoff import video_totals
from ..inspection_media.rig_video import frame_path
from ..recording import sha256
from ..report import _link, _read
from ..review_inputs import shared_video
from .evidence import local_file, rows_of


def geometry_audit(root, manifest, metrics, aircraft):
    """Bind the independent 04 replay to this complete run, without changing any gate."""
    from ..layout import layout_hash

    path = root / "geometry-audit.json"
    if path.is_symlink() or not path.is_file():
        raise ValueError("复核文件必须是记录内的普通文件")
    data = _read(path)
    scene = manifest["scene"]
    world = scene["world"]
    if aircraft != "04" or data["record"] != root.name or data["status"] != manifest["status"]:
        raise ValueError("机型、记录名或状态不符")
    if data["layout_hash"] != scene["layout_hash"] or scene["layout_hash"] != layout_hash(world["layout"]):
        raise ValueError("布局摘要不符")
    hall = Path(world["asset"]).name
    assets = [digest for name, digest in manifest["assets"].items() if Path(name).name == hall]
    if data["source"] != manifest["code"] or assets != [data["hall_sha256"]]:
        raise ValueError("复核源码或厂房模型与记录不符")
    for name in ("manifest.json", "metrics.json", "timeline.jsonl"):
        source = root / name
        if source.is_symlink() or not source.is_file() or sha256(source) != data[source.stem + "_sha256"]:
            raise ValueError(f"{name} 缺失或摘要不符")

    # Coverage may clip the first and last samples. The independent replay uses the full metrics.
    original = metrics["clearance"]
    total = data["truth_chords"]
    if data["original"] != original or type(total) is not int or total < 1 or total != original["samples"] - 1:
        raise ValueError("原始净空或真值区间数不符")
    alerts = original["contacts"] + original["plant_travel"]["contacts"]
    expected = Counter((a["box"], a["part"], a["t"]) for a in alerts)
    observed = Counter()
    unresolved = 0
    for box, row in data["reviewed"].items():
        count, pending = row["chords"], row["unresolved_chords"]
        start, end = row["interval_s"]
        gaps = row["component_min_m"]
        if not (
            type(count) is int and type(pending) is int and 0 < count <= total and 0 <= pending <= count
            and isfinite(start) and isfinite(end) and start < end
            and gaps and all(isfinite(v) for v in gaps.values())
            and min(gaps.values()) == row["min_axis_gap_m"] and (min(gaps.values()) <= 0) == bool(pending)
        ):
            raise ValueError(f"{box} 复核区间或部件间隙无效")
        unresolved += pending
        for event in row["review"]:
            values = event["component_min_m"]
            if values.keys() != gaps.keys() or not all(isfinite(v) and v >= gaps[k] for k, v in values.items()):
                raise ValueError(f"{box} 告警时刻的部件间隙无效")
            observed[box, event["part"], event["t"]] += 1
    if expected != observed or data["all_chords_separated"] is not (unresolved == 0):
        raise ValueError("复核对象、告警时刻或分离结论不符")
    return {key: data[key] for key in ("truth_chords", "all_chords_separated", "reviewed")}


def coverage_rows(plan, score):
    """Keep every planned identifier, even when the scorer omitted a row."""
    keys = (
        "passed",
        "covered_length_m",
        "distance_m",
        "trajectory_gaps",
        "line_audit",
        "clearance",
        "pad_error_m",
        "originals_expected",
        "valid_originals",
        "valid_checkpoints",
        "duplicates",
        "wrong_aisle",
        "visibility_model",
        "calibrations",
        "exposures",
        "scope",
    )
    result = {k: score[k] for k in keys if k in score}
    result["planned_length_m"] = plan.get("planned_length_m")
    errors = list(score.get("errors") or [])
    for field, key in (
        ("aisles", "aisle_id"),
        ("cells", "cell_id"),
        ("transitions", "id"),
        ("checkpoints", "index"),
    ):
        planned, actual = plan.get(field, []), score.get(field, [])
        counts = Counter(row[key] for row in actual)
        if score and counts != Counter(row[key] for row in planned):
            errors.append(f"{field} 评分对象缺失、重复或与计划不符")
        unique = {r[key]: r for r in actual if counts[r[key]] == 1}
        result[field] = []
        for item in planned:
            # Coordinates and directions are frozen before flight. Never adopt shorter extents.
            measured = unique.get(item[key], {})
            result[field].append({**measured, **item})
    result["errors"] = errors
    if errors:
        result["passed"] = False
    return result


def video_product(name, item, folder, output, stamps, rig_hash, spec=None, *, direct=False):
    """Reconcile indexed PTS, source identities and actual MP4 bytes with the recorder."""
    fields = (
        "expected",
        "received",
        "written",
        "decoded",
        "missing",
        "duplicates",
        "out_of_order",
        "wrong_route",
        "video_sha256",
        "encoder",
        "queue_peak",
        "error",
        "effective_hz",
        "max_gap_ms",
        "source_hz",
        "overload",
        "required",
        "first_seq",
        "last_seq",
    )
    product = {k: item.get(k) for k in fields}
    issues = []
    if direct and (not spec or spec["outputs"]["codec"] != "h264"):
        issues.append("直通录像编码不是 H.264")
    video = local_file(folder, item.get("video_path"), (".mp4", ".mkv"))
    frames = local_file(folder, item.get("frames_path"), (".jsonl",))
    directory = folder / "cameras" / name
    if video and not video.is_relative_to(directory):
        video = None
        issues.append("成品录像错路")
    if frames and frames != directory / "frames.jsonl":
        frames = None
        issues.append("录像索引错路")
    decoded = shared_video(video)
    if not video:
        issues.append("录像文件缺失或路径越界")
    elif not item.get("video_sha256") or (decoded.digest if decoded else sha256(video)) != item["video_sha256"]:
        issues.append("录像摘要缺失或不符")
    if decoded and spec:
        if decoded.size != (spec["width"], spec["height"]) or decoded.codec != spec["outputs"]["codec"]:
            issues.append("已解码录像与冻结装配的尺寸或编码不符")
        product.update(decoded_frames=len(decoded.pts), decoded_size=decoded.size, decoded_codec=decoded.codec)
    movie_verified = not issues
    if not frames:
        issues.append("逐帧索引缺失或路径越界")
    if item.get("error"):
        issues.append(str(item["error"]))
    if any(item.get(k) for k in ("missing", "duplicates", "out_of_order", "wrong_route", "overload")):
        issues.append("录像回执包含丢失、重复、逆序、错路或过载")
    count = h264_bytes = 0
    base_ns = prev_pts = prev_seq = None
    video_url = _link(video, output) if video else None
    mismatches = 0
    first_bad = None
    if frames:
        for row in rows_of(frames, issues, ("camera_id", "seq", "exposure_ns", "frame", "pts_ms")):
            ns, seq, pts = row.get("exposure_ns"), row.get("seq"), row.get("pts_ms")
            if base_ns is None:
                base_ns = ns
            candidates = stamps.get(ns, [])
            cap = candidates[0][2].get(name) if len(candidates) == 1 else None
            if (
                not cap
                or not cap.matches(row)
                or bool(cap.packet) != direct
                or (direct and not count and not row.get("keyframe"))
                or (direct and spec and row.get("path") != frame_path(spec, seq))
                or (cap.checkpoint_bytes is not None and (
                    row.get("retention") != "checkpoints" or cap.checkpoint_bytes != row.get("jpeg_bytes")
                ))
                or row.get("camera_id") != name
                or row.get("rig_hash") != rig_hash
                or pts is None
                or (decoded and (count >= len(decoded.pts) or type(pts) is not int or pts != decoded.pts[count]))
                or pts != round((ns - base_ns) / 1e6)
                or (prev_pts is not None and pts <= prev_pts)
                or (prev_seq is not None and seq != prev_seq + 1)
            ):
                mismatches += 1
                if first_bad is None:
                    first_bad = row.get("t")
            elif movie_verified and (cap.retained_event or cap.archive) and not cap.path:
                cap.pts_ms, cap.video = pts, video_url
            if direct and type(row.get("h264_bytes")) is int:
                h264_bytes += row["h264_bytes"]
            prev_seq, prev_pts = seq, pts
            count += 1
    if not video_totals(item, direct, h264_bytes):
        issues.append("直通录像编码或字节总数不符")
    if (not count or (decoded and count != len(decoded.pts))
            or any(item.get(k) != count for k in ("expected", "received", "written", "decoded"))):
        issues.append("应收、实收、写入、解码和逐帧索引数量不匹配或为空")
    if mismatches:
        issues.append(f"{mismatches} 条索引与曝光、序号或 PTS 不符")
    product.update(
        video=video_url,
        frames=_link(frames, output) if frames else None,
        checked=count,
        issues=issues,
        first_bad=first_bad,
    )
    return product


def attach_visibility(path, score, stamps, warnings):
    """Index the widest in-aisle witness by cell and camera, with no out-of-aisle credit."""
    cells = {cell["cell_id"]: cell for cell in score.get("cells", [])}
    dependencies = ("camera_id", "exposure_ns", "seq", "frame", "segments")
    mismatched = 0
    for row in rows_of(path, warnings, dependencies):
        camera = row["camera_id"]
        rows = stamps.get(row["exposure_ns"], [])
        cap = rows[0][2].get(camera) if len(rows) == 1 else None
        if not cap or (cap.frame, cap.seq) != (row["frame"], row["seq"]):
            mismatched += 1
            continue
        if cap.error:
            continue
        cap.segments = []
        for ident, a, b in row["segments"]:
            if ident not in cells or a >= b:
                mismatched += 1
                continue
            cap.segments.append([ident, round(a, 4), round(b, 4)])
            witnesses = cells[ident].setdefault("witnesses", {})
            if camera not in witnesses or b - a > witnesses[camera]["length_m"]:
                witnesses[camera] = {"group": rows[0][0], "seq": cap.seq, "length_m": b - a, "t": cap.t}
    if mismatched:
        warnings.append(f"{mismatched} 条可见区间无法关联曝光，已跳过")


def capture_issues(cameras, specs, capture):
    """Use the source's demand count. Unsubscribed slots are not missing frames."""
    issues = []
    sources = capture.get("cameras", {})
    for name, stats in cameras.items():
        source = sources.get(name, {})
        required = specs.get(name, {}).get("required")
        if required and not source:
            issues.append(f"{name} 缺少采集回执")
        if required and not stats["available"]:
            issues.append(f"{name} 没有可用原片")
        delivered = stats["available"] + stats.get("navigation_only", 0)
        if source and any(source.get(k) != delivered for k in ("expected", "delivered", "decoded")):
            issues.append(f"{name} 应收、交付、解码和可用索引数量不匹配")
        if source.get("missing") or source.get("drops") or source.get("error"):
            issues.append(f"{name} 采集回执记录了缺帧或异常")
        if source.get("out_of_order") or stats["out_of_order"]:
            issues.append(f"{name} 曝光到达逆序")
    return issues


def gates(record, sortie):
    """Expose independent evidence; 08 alone is not an overall acceptance verdict."""
    g = sortie.get("clearance") or {}
    legacy = record["legacy"]
    pts = sortie["points"]
    products = sortie["products"]
    business = sortie["terminal"] == "08" and sortie["landed"] if sortie.get("terminal") else None
    if record["landed"] is False:
        business = False
    checked = bool(pts) and all(p["id"] and not p["receipt_errors"] for p in pts)
    captured = None if legacy else not record["capture_issues"] and not record["failures"]
    archive = record.get("original_archive", {})
    if captured and (record.get("events_only") or (archive.get("offline") and not archive["archive_bytes_verified"])):
        captured = None  # Neither video nor an index proves the bytes of an absent JPEG.
    result = {
        "business": business,
        "clearance": None if g.get("clearance_m") is None else not g.get("collision") and g["clearance_m"] > 0,
        "coverage": sortie["coverage"].get("passed"),
        "receipts": checked and not sortie["receipt_issues"] if pts else None,
        "recording": None
        if legacy or not products
        else all(not p["issues"] for p in products.values() if p.get("required")),
        "capture": captured,
    }
    if "line_audit" in sortie["coverage"]:
        # Only the scorer's checkpoint-to-checkpoint sections decide this gate.
        audit = sortie["coverage"]["line_audit"]
        verdict = audit.get("each_section_has_adoption") if isinstance(audit, dict) else None
        result["line"] = verdict if isinstance(verdict, bool) else None
    return result
