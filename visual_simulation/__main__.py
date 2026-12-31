"""Research CLI. Headless commands import neither ROS nor UI libraries."""

from __future__ import annotations

import argparse
import csv
import fcntl
import hashlib
import itertools
import json
import sys
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
from contextlib import ExitStack, closing, nullcontext
from copy import deepcopy
from datetime import datetime, timezone
from pathlib import Path

import yaml

from .capacity import (
    batch_storage_summary,
    check_storage,
    storage_estimate,
    storage_guard,
    writes,
)
from .experiment import RIG_RETENTION, experiment_fields, load_experiment
from .inspection_media.volume_io import check_volume_frame, read_jpeg, volume_location
from .metrics import evaluate, export
from .preflight import describe, prepare, resolve_inputs, resources
from .recording import ROOT, Recorder, Recording, output_directory, write_json
from .scene import generate_lines, load_scene, save_scene

LOCAL = ROOT / "visual_simulation/local"


def _report_preflight(spec, output):
    """Report the exact selected inputs before writing files or requesting control."""
    missing = resources(spec)
    print(describe(spec, output=output, missing=missing), flush=True)
    if missing:
        raise ValueError("预检未通过 · " + " · ".join(missing))


def run_experiment(mode, scene, camera, experiment, output, seed, *, flight=None, source=None, batch=None):
    """Run the selected source and recompute metrics from exactly the stored observations."""
    spec = prepare(mode, scene, camera, experiment, seed)
    opts = spec["experiment"]
    folder = output_directory(output, mode, opts)
    spec["path"] = str(folder)
    if batch is not None:
        spec["batch_jobs"] = batch.jobs
    if mode == "flight" and source:
        spec["duration_s"] = source["duration_s"]
    _report_preflight(spec, folder)
    # The batch parent already owns the reservation for all pending cases.
    budget = nullcontext() if batch else storage_guard.reserve(writes([storage_estimate(spec, folder)]))
    spec.pop("duration_s", None)
    with budget:
        return _execute(spec, folder, flight, source, batch)


def _execute(spec, folder, flight, source, batch):
    """Keep the reservation until the worker has exited and the metrics are written."""
    mode, opts = spec["mode"], spec["experiment"]
    if mode in ("sample", "flight"):
        if mode == "flight" and (flight is None or not source):
            raise ValueError("实飞轨迹请用 from-log 导入")
        rec = Recorder(**spec, flight=source)
        if mode == "flight":
            print("实飞回放只采用日志中的估计位姿和虚拟相机，不运行控制、Odin 注入或 Tag 校准。")
        elif opts["correction"] != "off" or opts["fault"] or opts["shove"]:
            print("已知位姿样例只生成观测与无修正本地坐标。校准、控制和受力实验仅在 SITL 执行。")
        try:
            if mode == "flight":
                from .flight import run

                run(rec, flight)
            else:
                from .sample import run

                run(rec, stopping=batch.stopping if batch else None)
        except KeyboardInterrupt:
            rec.close("cancelled")
            return 130
        except Exception as exc:
            rec.close("failed", error=str(exc))
            raise
        rec.close("complete")
        code = 0
    else:
        from .capacity import capture_line
        from .sitl.isolation import launch, worker_result

        state, code = worker_result(folder, launch(spec, batch=batch))
        if state is None:
            return code
        if capture := capture_line(state.get("rig_capture"), final=True, timeline=state.get("timeline_writer")):
            print(f"采集结算 · {capture}", flush=True)
        if state.get("error"):
            print(f"仿真收尾 · {state['error']}", file=sys.stderr, flush=True)
    recording = Recording(folder, metrics_only=True)
    summary = evaluate(recording)
    write_json(folder / "metrics.json", summary)
    print(f"{summary['status']} · {summary['camera']['frames']} 帧 · {folder}", flush=True)
    return code


def _destination():
    return LOCAL / "runs" / datetime.now(timezone.utc).astimezone().strftime("%Y%m%d-%H%M%S-%f")


def _from_log(opt, experiment):
    """Keep one-based historical ARM numbers and EV segments in separate namespaces."""
    from .flight import intervals, read_flights
    from .recording import sha256

    path = opt.log.expanduser().resolve()
    if opt.intervals:
        choices = intervals(path)
        if not choices:
            raise ValueError("BIN 没有 ARM 开始或 EV 28 离地记录")
        if opt.output:
            data = json.dumps(choices, ensure_ascii=False).encode("utf-8")
            with storage_guard.reserve([(opt.output, len(data))]), opt.output.open("xb") as out:
                out.write(data)
        else:
            for choice in choices:
                end = choice["end_us"] if choice["end_us"] is not None else "…"
                print(f"{choice['label']} · {choice['start_us']}～{end} µs")
        return 0
    if not opt.list:
        print(f"正在读取本机飞控日志 {path.name}", flush=True)
    airborne = opt.segment is not None
    flights = read_flights(path, airborne=True) if airborne else read_flights(path)
    if opt.list:
        for number, flight in enumerate(flights, 1):
            if not flight.ekf:
                print(f"{number} · 缺少主 EKF 数据")
                continue
            summary = flight.summary()
            lo, hi = summary["bounds_m"][0]
            print(f"{number} · {summary['duration_s']:.2f} s · X {lo:.2f}～{hi:.2f} m"
                  f" · 峰值 {summary['max_speed_xy_m_s']:.2f} m/s · {summary['samples']} 个位姿")
        return 0
    selected = opt.segment if airborne else opt.flight
    unit = "空中片段" if airborne else "航次"
    if not 1 <= selected <= len(flights):
        raise ValueError(f"{unit}编号须在 1～{len(flights)} 之间")
    digest = sha256(path)
    output = opt.output or _destination()
    if opt.all:
        output.mkdir(parents=True, exist_ok=False)
    done = 0
    for number, flight in enumerate(flights, 1):
        if not opt.all and number != selected:
            continue
        if not flight.ekf:
            print(f"第 {number} {unit}缺少主 EKF 数据，已跳过", file=sys.stderr)
            continue
        source = dict(file=str(path), sha256=digest, **flight.summary())
        if airborne:
            # For an open segment summary.end_us is the last pose, not a landing.
            source.update(segment=number, arm_number=flight.arm_number, closed=flight.end_us is not None)
        else:
            source.update(number=number)
        folder = output / f"flight-{number:02d}" if opt.all else output
        code = run_experiment("flight", opt.scene, opt.camera, experiment, folder, opt.seed,
                              flight=flight, source=source)
        if code:
            return code
        done += 1
    return 0 if done else 1


def _missing_evidence(folder, summary, evidence, recheck, manifest=None):
    """Check the actual files referenced by the timeline without loading all poses into RAM."""
    counts = {"frames": summary["camera"]["frames"], "scans": summary.get("scan_count")}
    if type(counts["frames"]) is not int or counts["frames"] < 0:
        return ["metrics.json 相机帧数无效"]
    line_events = []
    ready = segments = 0
    timeline = folder / "timeline.jsonl"
    manifest = manifest or {}
    capture = manifest.get("rig_capture", {})
    writer = capture.get("exposure_writer") or {}
    bound = bool(manifest.get("run_id"))

    def navigation(stream):
        """One archive thread emits navigation rows in the same order to both logs."""
        count = 0
        for line in stream:
            if not line.endswith(b"\n"):
                raise ValueError("exposures.jsonl 末行不完整")
            row = json.loads(line)
            count += 1
            if bound and (row["status"] not in ("ok", "drop") or row["session_id"] != capture["session_id"]
                          or row["rig_hash"] != manifest["rig_hash"]):
                raise ValueError("曝光索引与本次采集不符")
            if (row["status"] == "ok" and row["path"].startswith("frames/")
                    and (bound or row.get("retention") == "checkpoints" or volume_location(row))):
                yield row
        if count != writer.get("written", count) or (not count and summary["camera"]["frames"]):
            raise ValueError("exposures.jsonl 行数与采集记录不符")

    try:
        with timeline.open("rb") as stream, ExitStack() as stack:
            receipts = None
            if evidence.get("rig_retention"):
                from .inspection_media.handoff import jpeg_receipt, navigation_allowed, navigation_ranges, video_packet
                from .replay import same_exposure

                cfg = manifest.get("experiment", {})
                direct = cfg.get("rig_video") == "nvenc"
                if direct:
                    from .camera_rig import cameras

                    rounds = manifest.get("inspections") or [manifest.get("inspection") or {}]
                    ranges = navigation_ranges(cfg, rounds, cameras(cfg["camera_rig"], cfg["sensors"]))
                index = folder / "exposures.jsonl"
                if bound and not {"accepted", "written", "written_bytes"} <= writer.keys():
                    return ["缺少曝光索引写入回执"]
                if (writer.get("error") or writer.get("rejected")
                        or ("written_bytes" in writer and writer["written_bytes"] != index.stat().st_size)
                        or ("accepted" in writer and writer["accepted"] != writer["written"])):
                    return ["exposures.jsonl 与写入回执不符或存在拒写"]
                if not bound:
                    evidence["exposure_warning"] = "旧记录缺少航次号，无法核对全部下视曝光身份"
                receipts = navigation(stack.enter_context(index.open("rb")))
            for line in stream:
                if not line.endswith(b"\n"):
                    return ["timeline.jsonl 末行不完整"]
                if line.startswith(b'{"stream":"events",') and b'"stage":"line_' in line:
                    line_events.append(json.loads(line))
                    continue
                if line.startswith(b'{"stream":"plans",'):
                    plan = json.loads(line)
                    if plan["ready"]:
                        ready += 1
                        segments += len(plan["segments"])
                    continue
                if not line.startswith((b'{"stream":"frames",', b'{"stream":"scans",')):
                    continue
                item = json.loads(line)
                name = item["stream"]
                path = Path(item["path"])
                if path.parent != Path(name):
                    return [f"记录文件无效 · {path}"]
                location = volume_location(item) if name == "frames" else None
                transient = name == "frames" and item.get("retention") == "checkpoints"
                gray_only = name == "frames" and item.get("retention") == "navigation"
                if gray_only and (receipts is None or not direct or not navigation_allowed(item, ranges)):
                    return [f"下视灰度回执与录像窗口不符 · {path}"]
                if ((transient and evidence.get("rig_retention") != "checkpoints")
                        or (location and evidence.get("rig_retention") != "full")):
                    return [f"下视留存策略与航次不符 · {path}"]
                if receipts is not None and name == "frames" and (bound or transient or gray_only or location):
                    row = next(receipts, None)
                    packet = video_packet(item, direct and transient)
                    if (not row or item.get("retention", "full") != row.get("retention", "full")
                            or volume_location(row) != location
                            or (not gray_only and (packet is None or packet != video_packet(row, direct and transient)))
                            or (gray_only and not navigation_allowed(row, ranges))
                            or (transient and (not (packet or jpeg_receipt(item))
                                               or item["jpeg_bytes"] != row["jpeg_bytes"]))
                            or not same_exposure(row, item)):
                        return [f"录像曝光与下视时间线不一致 · {path}"]
                if location:
                    if recheck:
                        read_jpeg(folder, item)
                    else:
                        check_volume_frame(folder, item)
                elif not transient and not gray_only:
                    if not (folder / path).stat().st_size:
                        return [f"记录文件无效 · {path}"]
                    if recheck and item.get("sha256"):
                        from .recording import sha256

                        if sha256(folder / path) != item["sha256"]:
                            return [f"记录文件摘要不一致 · {path}"]
                if counts[name] is not None:
                    counts[name] -= 1
            if receipts is not None and next(receipts, None) is not None:
                return ["下视时间线缺少录像曝光"]
    except (KeyError, ValueError, OSError, TypeError) as exc:
        return [str(exc)]
    if evidence.get("planner"):
        evidence.update(planner=bool(ready), ready_plans=ready, segments=segments)
    if line_events:
        from .line.collect import reacquisitions

        evidence["line_reacquired"] = bool(next(reacquisitions(line_events), None))
    return [f"{name} 与指标数量不一致" for name, count in counts.items() if count]


def _case_result(case, folder, code, *, recheck=False):
    """A damaged record must not suppress later independent experiments."""
    try:
        return _inspect_case(case, folder, code, recheck)
    except (OSError, ValueError, KeyError, TypeError, IndexError, AttributeError) as exc:
        return {
            "name": case["name"], "record": folder.name, "seed": case.get("seed"),
            "outcome": "incomplete", "code": code, "expected": case.get("expect", "complete"),
            "status": None, "error": str(exc), "evidence": {}, "evidence_complete": False,
            "missing": [f"无法核实记录 · {exc}"], "unmet": {}, "passed": False,
        }


def _inspect_case(case, folder, code, recheck):
    """Check the terminal status and any requested protocol evidence separately."""
    manifest, metrics = folder / "manifest.json", folder / "metrics.json"
    actual = json.loads(manifest.read_text()) if manifest.is_file() else {}
    expected = case.get("expect", "complete")
    ok = actual.get("status") == expected and code == (0 if expected == "complete" else 1)
    reasons = case.get("reason", [])
    if isinstance(reasons, str):
        reasons = [reasons]
    if reasons:
        ok = ok and any(reason in (actual.get("error") or "") for reason in reasons)
    evidence = {}
    missing = [p.name for p in (manifest, metrics) if not p.is_file()]
    if actual.get("status") in ("running", "interrupted"):
        missing.append(f"隔离进程未正常结束（返回码 {code}）")
    if metrics.is_file():
        from .replay import recorded_metrics

        summary = recorded_metrics(folder, actual)
        if summary["mode"] != actual.get("mode"):
            missing.append("metrics.json 与 manifest.json 记录模式不符")
        ok = ok and summary["status"] == actual.get("status")
        if summary["mode"] == "sitl":
            jobs = summary.get("jobs", [])
            evidence = {
                "instances": len(summary["instances"]),
                "sessions": len(summary["sessions"]),
                "jobs": len(jobs),
                "waypoints": len(summary["waypoints"]),
                "seen": sorted({tag for j in jobs for tag in j["seen"]}),
                "accepted": sum(j["accepted"] for j in jobs),
                "outcomes": [j["outcome"] for j in jobs],
                "applied": sum(j["times"]["active"] is not None for j in jobs),
                "matched": sum(j["identity_matched"] is True for j in jobs),
                "fused": sum(j["times"]["fused"] is not None for j in jobs),
                "released": sum(j["camera_released"] is True for j in jobs),
            }
            rig = actual.get("rig_hash") or actual.get("experiment", {}).get("camera_rig")
            if actual.get("rig_capture") or (rig and actual.get("status") == "complete"):
                evidence["rig_retention"] = actual["experiment"].get("rig_retention", "full")
            if actual.get("experiment", {}).get("inspection") and not actual.get("inspection"):
                missing.append("巡检业务终态与媒体记录")
            if media := actual.get("inspection"):
                evidence.update(
                    terminal=media.get("terminal"),
                    photos=media.get("photos"),
                    recording_frames=media.get("frames"),
                    media_drops=media.get("dropped"),
                    rounds=media.get("rounds", 1),
                    terminals=media.get("terminals", [media.get("terminal")]),
                )
                try:
                    from .inspection_media.__main__ import MissedTarget, verify

                    try:
                        check = verify(
                            folder, media["terminal"], require_search=case.get("require_search", False)
                        )
                    except MissedTarget as exc:
                        check = exc.result
                        evidence["visibility_error"] = str(exc)
                    evidence["command_id"] = check["command_id"]
                    evidence["command_ids"] = check.get("command_ids", [check["command_id"]])
                    evidence["video_hz"] = check.get("effective_hz")
                except (ImportError, OSError, TypeError, ValueError, KeyError, RuntimeError) as exc:
                    missing.append(f"媒体复核失败 · {exc}")
            if gap := summary.get("clearance"):
                evidence.update(collision=gap["collision"], clearance_m=gap["clearance_m"])
            evidence["windows"] = [job.get("window") for job in jobs]
            evidence["planner"] = bool(actual.get("planner") and next((folder / "scans").glob("*.npy"), None))
            evidence["fresh_recovery"] = [r["fresh"] for r in summary.get("camera_recovery", [])]
            evidence["landed"] = summary.get("landed")
            evidence["ever_armed"] = summary.get("ever_armed")
            evidence["actions"] = summary.get("disturbances", [])
            evidence["downcam_drops"] = summary["camera"]["dropped"] if "camera" in summary else None
            if actual.get("status") == "complete" and not actual.get("preflight"):
                missing.append("飞前自检")
        if "camera" in summary:
            missing.extend(_missing_evidence(folder, summary, evidence, recheck, actual))
        elif actual.get("status") == "complete":
            missing.append("metrics.json 缺少相机指标")
        cfg = actual.get("experiment", {})
        if (cfg.get("native_planner") and actual.get("status") == "complete"
                and (not evidence.get("planner") or (cfg["strategy"] == "avoid" and not evidence.get("segments")))):
            missing.append("原生规划回执或有效轨迹")
    else:
        ok = False
    mismatch = {k: v for k, v in case.get("check", {}).items() if k not in evidence or evidence[k] != v}
    if "visibility_error" in evidence:
        mismatch["visibility_error"] = None
    passed = ok and not mismatch and not missing
    outcome = "completed" if expected == "complete" else "expected_failure"
    return {
        "name": case["name"],
        "record": folder.name,
        "seed": actual.get("seed"),
        "outcome": outcome if passed else ("incomplete" if missing else "unmet"),
        "code": code,
        "expected": expected,
        "status": actual.get("status"),
        "error": actual.get("error"),
        "evidence": evidence,
        "evidence_complete": not missing,
        "missing": missing,
        "unmet": mismatch,
        "passed": passed,
    }


def _batch_fields(layer, base):
    """Resolve the two retention spellings before cases replace whole default fields."""
    if not isinstance(layer, dict):
        raise TypeError("defaults 和每个实验必须是映射")
    for field in ("camera_rig", "sensors"):
        if field in layer:
            raise ValueError(f"请用 overrides.{field} 或 matrix.{field} 选择镜头，不能直接放在 defaults 或单例中")
    if "overrides" not in layer:
        return layer
    extra = experiment_fields(layer["overrides"], base=base)
    if "rig_retention" not in extra:
        return {**layer, "overrides": extra}
    retention = extra.pop("rig_retention")
    if layer.get("rig_retention", retention) != retention:
        raise ValueError("同一层的 rig_retention 与 overrides.rig_retention 不一致")
    result = {**layer, "rig_retention": retention, "overrides": extra}
    if not extra:
        # A retention-only case must not replace the default control parameters with an empty mapping.
        del result["overrides"]
    return result


def _expand(plan, *, base=None):
    """Use explicit Cartesian axes. Never mutate aliases shared between YAML cases."""
    axes = plan.get("matrix", {})
    allowed = {"scene", "camera", "seed", "strategy", "fault", "correction", "generator", "tracker", "motion_guard",
               "camera_rig", "sensors", "rig_retention", "backend", "timed_calibration"}
    if (
        not isinstance(axes, dict)
        or axes.keys() - allowed
        or any(not isinstance(v, list) or not v for v in axes.values())
    ):
        raise ValueError("matrix 需要非空的场景、镜头、种子或实验参数数组")
    defaults = _batch_fields(plan.get("defaults", {}), base)
    for original in plan["cases"]:
        original = _batch_fields(original, base)
        if not original.get("name") or not isinstance(original["name"], str):
            raise ValueError("无效实验名")
        # Resolve checks alongside flight inputs so resumed cases use identical criteria.
        template = {**defaults, **original}
        if template.get("expect") == "failed":
            reasons = template.get("reason")
            if isinstance(reasons, str):
                reasons = [reasons]
            if not isinstance(reasons, list) or not reasons or not all(
                isinstance(r, str) and r.strip() for r in reasons
            ):
                raise ValueError(f"{original['name']} 预期失败时需指定非空 reason")
        for choice in itertools.product(*axes.values()):
            case = deepcopy(template)
            changes = dict(zip(axes, choice))
            if changes:
                case["name"] += "".join(f"-{key}-{Path(str(value)).stem}" for key, value in changes.items())
                for key in ("scene", "camera", "seed", "backend", "rig_retention"):
                    if key in changes:
                        case[key] = changes.pop(key)
                if changes:
                    extra = experiment_fields(case.get("overrides"), base=base)
                    case["overrides"] = {**extra, **changes}
            yield case


def _progress(output, rows):
    """Keep the outcome of expected protections separate from successful missions."""
    write_json(output / "batch.json", rows)
    columns = [
        "name",
        "record",
        "seed",
        "status",
        "expected",
        "outcome",
        "passed",
        "evidence_complete",
        "error",
    ]
    temp = output / ".results.tmp"
    with temp.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)
    temp.replace(output / "results.csv")
    write_json(
        output / "summary.json",
        {
            key: sum(row.get("outcome") == key for row in rows)
            for key in ("completed", "expected_failure", "unmet", "incomplete")
        },
    )


def _batch_plan(path):
    """Expand and check names before allocating a record or reserving a control session."""
    path = path.expanduser().resolve()
    plan = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(plan, dict) or not isinstance(plan.get("cases"), list) or not plan["cases"]:
        raise ValueError("批处理需要非空 cases 列表")
    cases = list(_expand(plan, base=path.parent))
    names = []
    for case in cases:
        name = case.get("name") if isinstance(case, dict) else None
        if (
            not isinstance(name, str)
            or not name
            or name.startswith(".")
            or name in {"batch.json", "plan.json", "results.csv", "summary.json", "batch.tmp", "plan.tmp", "summary.tmp"}
            or Path(name).name != name
        ):
            raise ValueError(f"无效实验名 {name}")
        names.append(name)
    if len(set(names)) != len(names):
        raise ValueError("批处理实验名须唯一")
    return path, plan, cases, names


def _batch(path, output, resume=False, *, preflight=False, jobs=None):
    """Expand a list of named experiments. Cases use exactly the ordinary run command."""
    path, plan, cases, names = _batch_plan(path)
    jobs = plan.get("jobs", 1) if jobs is None else jobs
    if type(jobs) is not int or jobs < 1:
        raise ValueError("批处理 jobs 必须是正整数")
    jobs = min(jobs, len(cases))
    if jobs > 1:
        print(f"并行回归 · 最多 {jobs} 个独立实例，共享宿主资源。正式验收请使用 --jobs 1 独占运行。", flush=True)
    if resume:
        if output is None or not (output / "plan.json").is_file():
            raise ValueError("续跑需用 --output 指定已有 plan.json 的目录")
        if json.loads((output / "plan.json").read_text()) != plan:
            raise ValueError("原批处理计划与当前配置不一致，请换用空目录")
    output = output or _destination()
    failures = []
    estimates = []
    completed = _completed(output, resume)
    reserved = _reserved(names, completed)
    for case in cases:
        if preflight:
            print(f"预检 · {case['name']}", flush=True)
        try:
            values, scene, fingerprint = _resolve(path, case)
            prior = completed.get(case["name"], {})
            folder = _case_folder(output, case["name"], prior, fingerprint, reserved)
            if not preflight and prior.get("passed"):
                continue
            spec = prepare(values.get("mode", "sample"), scene, values["camera"], values["experiment"],
                           values.get("seed", 42))
            if preflight:
                _report_preflight(spec, folder)
            if not prior.get("passed"):
                estimates.append(storage_estimate(spec, folder))
        except (TypeError, ValueError, OSError, RuntimeError, yaml.YAMLError) as exc:
            failures.append(f"{case['name']} · {exc}")
    if failures:
        raise ValueError("\n".join(failures))
    print(batch_storage_summary(estimates, jobs), flush=True)
    requests = writes(estimates)
    if preflight:
        storage_guard.claim(requests)
        return 0
    with storage_guard.reserve(requests):
        output.mkdir(parents=True, exist_ok=resume)
        with (output / ".batch.lock").open("a") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError("已有进程正在运行该批次") from exc
            return _cases(path, plan, cases, names, output, resume, jobs)


def _input_digest(scene, experiment, camera, calibration):
    """Keep optional rig defaults out of the pre-assembly batch identity."""
    if not experiment.get("camera_rig"):
        experiment = {k: v for k, v in experiment.items() if k not in ("camera_rig", "sensors", "rig_retention")}
    inputs = [scene, experiment, camera, calibration]
    return hashlib.sha256(json.dumps(inputs, sort_keys=True).encode()).hexdigest()


def _resolve(path, case):
    """Fingerprint resolved YAML inputs, including external camera and experiment files."""
    values = deepcopy(case)
    for key in ("scene", "camera"):
        if isinstance(values.get(key), str) and Path(values[key]).suffix:
            values[key] = str(path.parent / values[key])
    source = values.get("scene", "standard")
    if layers := values.get("replace"):
        source = load_scene(source)
        source.update(layers)
    fields = experiment_fields(values.get("experiment"), base=path.parent)
    overrides = experiment_fields(values.get("overrides"), base=path.parent)
    # A matrix-selected rig is an explicit comparison even when the backend changes too.
    clear_rig = "camera_rig" in overrides and overrides["camera_rig"] is None
    selected = overrides.pop("camera_rig", None)
    fields.update(overrides)
    if clear_rig:
        fields["camera_rig"] = None
    if "rig_retention" in values:
        fields["rig_retention"] = values["rig_retention"]
    elif "rig_retention" not in overrides and (overrides.get("inspection") is False or clear_rig):
        fields.pop("rig_retention", None)
    cfg = load_experiment(fields, backend=values.get("backend"), camera_rig=selected)
    camera = values.get("camera", "refresh")
    if cfg["video"]["backend"] == "none":
        camera = None
    elif not cfg["camera_rig"]:
        from .camera import load_camera

        camera = load_camera(camera)
    scene, physical, assumed = resolve_inputs(source, camera, cfg)
    values.update(experiment=cfg, camera=camera)
    fingerprint = _input_digest(scene, cfg, physical, assumed)
    return values, scene, fingerprint


def _previous_inputs(folder):
    """Verify legacy folders against what was actually flown, including lens distortion."""
    try:
        m = json.loads((folder / "manifest.json").read_text())
        sensor = folder / "sensor_calibration.yaml"
        calibration = yaml.safe_load(sensor.read_text()) if sensor.is_file() else m["calibration"]
        return _input_digest(m["scene"], m["experiment"], m["camera"], calibration)
    except (OSError, KeyError, ValueError, TypeError, yaml.YAMLError) as exc:
        raise ValueError(f"无法核实早期输入 {folder}，原记录已保留") from exc


def _completed(output, resume):
    if not resume or not (output / "batch.json").is_file():
        return {}
    return {r["name"]: r for r in json.loads((output / "batch.json").read_text())}


def _reserved(names, completed):
    """Reserve all planned names before any thread can claim a retry suffix."""
    reserved = set(names)
    for name, row in completed.items():
        previous = row.get("record", name)
        if previous != name:
            if previous in reserved:
                raise ValueError(f"重复的实验记录目录 {previous}")
            reserved.add(previous)
    return reserved


def _case_folder(output, name, prior, fingerprint, reserved):
    """Verify earlier inputs or allocate a fresh retry beside the original evidence."""
    previous = prior.get("record", name)
    if (Path(previous).name != previous or previous in ("", ".", "..")
            or (previous != name and not previous.startswith(name + ".attempt-"))
            or (output / previous).is_symlink()):
        raise ValueError("实验记录目录无效")
    folder = output / previous
    if prior.get("passed") and (prior.get("input_sha256") or _previous_inputs(folder)) != fingerprint:
        raise ValueError(f"{name} 引用的场景、镜头或配置不一致，保留记录，请使用新批次")
    if not prior.get("passed") and folder.exists():
        number = 2
        while f"{name}.attempt-{number}" in reserved or (output / f"{name}.attempt-{number}").exists():
            number += 1
        folder = output / f"{name}.attempt-{number}"
        if folder.is_symlink():
            raise ValueError(f"实验记录目录不能是符号链接 {folder}")
        reserved.add(folder.name)
        print(f"保留此前记录，续跑至 {folder.name}", flush=True)
    return folder


def _run_case(path, case, folder, batch):
    """Resolve each case independently. The parent alone publishes batch summaries."""
    error = fingerprint = None
    try:
        values, scene, fingerprint = _resolve(path, case)
        args = (values.get("mode", "sample"), scene, values["camera"], values["experiment"],
                folder, values.get("seed", 42))
        code = run_experiment(*args, batch=batch)
    except KeyboardInterrupt:
        code = 130
    except (TypeError, ValueError, OSError, RuntimeError, yaml.YAMLError) as exc:
        code, error = 1, str(exc)
    result = _case_result(case, folder, code)
    result["input_sha256"] = fingerprint
    if error:
        result["error"] = error
    return result


def _parallel(path, pending, jobs, collect):
    """Bound live experiments, drain each owned namespace and retain completed siblings on interrupt."""
    import signal
    import threading

    from .sitl.isolation import BatchWorkers

    todo = iter(pending)
    active = set()
    interrupts = []

    def interrupt(signum, _frame):
        # Never unwind submit() before its future is registered, or interrupt a progress write.
        interrupts.append(signum)

    with ExitStack() as stack, closing(BatchWorkers(jobs)) as batch, ThreadPoolExecutor(max_workers=jobs) as pool:
        timeout = None
        if threading.current_thread() is threading.main_thread():
            previous = signal.signal(signal.SIGINT, interrupt)
            stack.callback(signal.signal, signal.SIGINT, previous)
            timeout = 0.1  # Wake to service pending interrupts even if no instance has finished.
        while True:
            try:
                while not interrupts and len(active) < jobs and not batch.stopping.is_set():
                    item = next(todo, None)
                    if item is None:
                        break
                    active.add(pool.submit(_run_case, path, *item, batch))
                while interrupts:
                    interrupts.pop()
                    batch.stop()
                if not active:
                    return batch.stopping.is_set()
                for future in wait(active, timeout=timeout, return_when=FIRST_COMPLETED).done:
                    active.remove(future)
                    result = future.result()
                    collect(result)
                    if result["code"] == 130 and not batch.stopping.is_set():
                        batch.stop()
            except KeyboardInterrupt:
                batch.stop()
            except BaseException:
                if not batch.stopping.is_set():
                    batch.stop()
                # The executor's blocking shutdown cannot service a second Ctrl+C.
                # Drain without retrying a failed summary write or losing its error.
                while active and not interrupts:
                    active = wait(active, timeout=timeout).not_done
                if interrupts:
                    batch.stop()
                raise


def _cases(path, plan, cases, names, output, resume, jobs):
    """Reserve attempt paths and verify reused inputs before any concurrent dispatch."""
    completed = _completed(output, resume)
    snapshot = output / "plan.json"
    if not resume:
        write_json(snapshot, plan)
    pending = []
    commands = {}
    reserved = _reserved(names, completed)
    for case in cases:
        name = case["name"]
        prior = completed.get(name, {})
        fingerprint = _resolve(path, case)[2] if prior.get("passed") else None
        folder = _case_folder(output, name, prior, fingerprint, reserved)
        if prior.get("passed"):
            from .recording import sha256

            actual = _case_result(case, folder, prior.get("code"), recheck=True)
            actual["input_sha256"] = fingerprint
            if actual["passed"]:
                manifest = json.loads((folder / "manifest.json").read_text())
                if any(not Path(src).is_file() or sha256(src) != digest
                       for src, digest in manifest.get("assets", {}).items()):
                    raise ValueError(f"{name} 资产发生变更，保留记录，请使用新批次")
            if not actual["passed"]:
                raise ValueError(f"保留未完成或不一致记录 {folder}，请核实已通过的原始证据")
            for command in actual["evidence"].get("command_ids", []):
                if command in commands:
                    raise ValueError("批次包含重复的 03 UUID")
                commands[command] = name
            print(f"沿用已核验记录 · {name}", flush=True)
            completed[name] = actual
            continue
        pending.append((case, folder))

    def collect(result):
        name = result["name"]
        for command in result["evidence"].get("command_ids", []):
            if commands.setdefault(command, name) != name:
                result.update(passed=False, outcome="unmet", error="不同案例复用同一个 03 UUID")
        if not result["passed"]:
            print(f"{name} · 未满足计划要求 {result}", file=sys.stderr)
        # A second interrupt during a resumed run must retain later completed cases.
        completed[name] = result
        _progress(output, [completed[n] for n in names if n in completed])

    if pending and _parallel(path, pending, jobs, collect):
        return 130
    report = [completed[name] for name in names]
    _progress(output, report)
    return 0 if report and all(r["passed"] for r in report) else 1


def main(args=None):
    """Parse offline, workbench and isolated flight operations."""
    parser = argparse.ArgumentParser(description="下视视觉仿真 · 独立场景、直线闭环和历史评测")
    commands = parser.add_subparsers(dest="action", required=True)
    for name in ("run", "workbench", "from-log"):
        command = commands.add_parser(name)
        command.add_argument("--scene", default="tag13" if name == "from-log" else "standard")
        command.add_argument("--camera", default="refresh")
        if name == "from-log":
            command.add_argument("log", type=Path, help="只读本机 DataFlash .BIN")
            selection = command.add_mutually_exclusive_group()
            selection.add_argument("--list", action="store_true", help="列出航次，不生成画面")
            selection.add_argument("--all", action="store_true", help="分别生成全部航次的回放")
            selection.add_argument("--flight", type=int, default=1, help="航次编号，从 1 开始")
            selection.add_argument("--intervals", action="store_true",
                                   help="列出 ARM 航次与 EV 空中片段，可用 --output 写入新 JSON 文件")
            selection.add_argument("--segment", type=int, help="按独立的 EV 空中片段编号回放，从 1 开始")
        if name != "workbench":
            command.add_argument("--experiment")
            if name == "run":
                command.add_argument("--mode", choices=("sample", "sitl"), default="sample")
                command.add_argument("--preflight", action="store_true", help="仅核对有效配置、计划和资源，不启动")
                command.add_argument("--camera-rig", help="多相机配置文件或预设 01、03、04、04-ue、04-fixed")
                command.add_argument("--sensors", help="装配中的 all 或逗号分隔的实例 ID")
                command.add_argument("--rig-retention", choices=tuple(RIG_RETENTION), help="巡检录像期间的原片保留范围")
                command.add_argument("--backend", choices=("none", "egl", "ue"), help="隔离 SITL 的成像后端，none 关闭成像")
            command.add_argument("--rectify", action=argparse.BooleanOptionalAction,
                                 help="输出去畸变画面，--no-rectify 保留原始镜头畸变")
            command.add_argument("--residual-px", type=float, help="去畸变后角点残差，0 为理想针孔")
            command.add_argument("--output", type=Path)
            command.add_argument("--seed", type=int, default=42)
        else:
            command.add_argument("--record", type=Path)
    station = commands.add_parser("station", help="ground_station 隔离巡检 · 初始化后待命，手动执行")
    station.add_argument("--scene", default="fuyang")
    station.add_argument("--experiment", default="fuyang")
    station.add_argument("--seed", type=int, default=42)
    station.add_argument("--output", type=Path, default=LOCAL / "stations")
    station.add_argument("--watch", action=argparse.BooleanOptionalAction, default=True)
    commands.add_parser("watch", help="只读观察 ground_station 会话").add_argument("path", type=Path)
    batch = commands.add_parser("batch")
    batch.add_argument("plan", type=Path)
    batch.add_argument("--output", type=Path)
    batch.add_argument("--resume", action="store_true")
    batch.add_argument("--jobs", type=int, help="同时运行的实例上限，覆盖计划的 jobs，默认 1")
    batch.add_argument("--preflight", action="store_true", help="按实际矩阵逐例预检，不创建批次")
    for name in ("metrics", "export", "rviz", "truth-study", "replay"):
        command = commands.add_parser(name)
        command.add_argument("--record", type=Path, required=True)
        if name in ("export", "truth-study", "replay"):
            command.add_argument("--output", type=Path, required=True)
        if name == "rviz":
            command.add_argument("--cursor", type=Path)
    variant = commands.add_parser("variants")
    variant.add_argument("--scene", default="broken")
    variant.add_argument("--output", type=Path, required=True)
    variant.add_argument("--seed", nargs="+", type=int, default=[42])
    variant.add_argument("--coverage", type=float, default=0.5)
    variant.add_argument("--segment", type=int, default=0)
    variant.add_argument("--length", type=float, nargs=2, default=[0.15, 2.0])
    variant.add_argument("--gap", type=float, nargs=2, default=[0.1, 1.0])
    comparison = commands.add_parser("compare")
    comparison.add_argument("records", type=Path, nargs="+")
    comparison.add_argument("--output", type=Path, required=True)
    opt = parser.parse_args(args)
    if opt.action in ("run", "from-log"):
        experiment = load_experiment(opt.experiment, camera_rig=getattr(opt, "camera_rig", None),
                                     sensors=getattr(opt, "sensors", None), backend=getattr(opt, "backend", None),
                                     rig_retention=getattr(opt, "rig_retention", None))
        if opt.rectify is not None:
            experiment["video"]["rectify"] = opt.rectify
        if opt.residual_px is not None:
            experiment["video"]["residual_px"] = opt.residual_px
        if opt.action == "from-log":
            return _from_log(opt, experiment)
        if opt.preflight:
            spec = prepare(opt.mode, opt.scene, opt.camera, experiment, opt.seed)
            folder = output_directory(opt.output or _destination(), opt.mode, spec["experiment"])
            _report_preflight(spec, folder)
            check_storage(spec, folder)
            return 0
        return run_experiment(
            opt.mode, opt.scene, opt.camera, experiment, opt.output or _destination(), opt.seed
        )
    if opt.action == "station":
        from .station import run

        return run(opt.output, opt.scene, opt.experiment, opt.seed, opt.watch)
    if opt.action == "watch":
        from .station import watch

        return watch(opt.path)
    if opt.action == "batch":
        return _batch(opt.plan, opt.output, opt.resume, preflight=opt.preflight, jobs=opt.jobs)
    if opt.action == "workbench":
        from .workbench import run

        return run(opt.scene, opt.camera, opt.record)
    if opt.action == "variants":
        scene = load_scene(opt.scene)
        for seed in opt.seed:
            options = {
                "coverage": opt.coverage,
                "length_range": opt.length,
                "gap_range": opt.gap,
                "seed": seed,
                "segment": opt.segment,
            }
            scene["lines"] = generate_lines(scene, **options)
            scene["line_generation"] = options
            save_scene(scene, opt.output / f"{seed}.yaml")
        return 0
    if opt.action == "rviz":
        from .rviz import launch

        return launch(opt.record, opt.cursor)
    if opt.action == "compare":
        from .comparison import compare

        compare(opt.records, opt.output)
        return 0
    record = Recording(opt.record, metrics_only=opt.action in ("metrics", "export"))
    if opt.action == "metrics":
        print(json.dumps(evaluate(record), indent=2, ensure_ascii=False))
    elif opt.action == "export":
        export(record, opt.output)
    elif opt.action == "truth-study":
        from .sitl.study import study

        write_json(opt.output, study(record))
    elif opt.action == "replay":
        from .example import replay

        replay(record, opt.output)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (TypeError, ValueError, OSError, RuntimeError, yaml.YAMLError) as error:
        print(f"实验未完成 · {error}", file=sys.stderr)
        raise SystemExit(1)
