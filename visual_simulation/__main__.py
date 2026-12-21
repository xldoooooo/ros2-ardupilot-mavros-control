"""Research CLI. Headless commands import neither ROS nor UI libraries."""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

import yaml

from .experiment import load_experiment
from .metrics import evaluate, export
from .recording import ROOT, Recorder, Recording, write_json
from .scene import generate_lines, load_scene, save_scene

LOCAL = ROOT / "visual_simulation/local"


def run_experiment(mode, scene, camera, experiment, output, seed, *, flight=None, source=None):
    """Run the selected source and recompute metrics from exactly the stored observations."""
    from .camera import load_camera

    opts = load_experiment(experiment)
    physical = load_camera(camera)
    assumed = load_camera(opts["calibration"] or physical)
    if any(physical[k] != assumed[k] for k in ("width", "height")):
        raise ValueError("实际与算法标定分辨率应相同。请为对应图像尺寸设置算法标定。")
    folder = Path(output).expanduser().resolve()
    spec = {
        "path": str(folder),
        "scene": load_scene(scene),
        "camera": physical,
        "calibration": assumed,
        "experiment": opts,
        "seed": seed,
        "mode": mode,
    }
    if folder.exists() and any(folder.iterdir()):
        raise FileExistsError(f"实验目录非空，拒绝覆盖 {folder}")
    if seed < 0 or mode not in ("sample", "sitl", "flight"):
        raise ValueError("种子应为非负整数，模式需为 sample、flight 或 sitl")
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

                run(rec)
        except KeyboardInterrupt:
            rec.close("cancelled")
            return 130
        except Exception as exc:
            rec.close("failed", error=str(exc))
            raise
        rec.close("complete")
        code = 0
    else:
        from .sitl.isolation import launch

        code = launch(spec)
        if not (folder / "manifest.json").exists():
            return code or 1
    recording = Recording(folder)
    summary = evaluate(recording)
    write_json(folder / "metrics.json", summary)
    print(f"{summary['status']} · {summary['camera']['frames']} 帧 · {folder}", flush=True)
    return code


def _destination():
    return LOCAL / "runs" / datetime.now(timezone.utc).astimezone().strftime("%Y%m%d-%H%M%S-%f")


def _from_log(opt, experiment):
    """Select logged flights by one-based ARM interval, with no vehicle connection."""
    from .flight import read_flights
    from .recording import sha256

    path = opt.log.expanduser().resolve()
    if not opt.list:
        print(f"正在读取本机飞控日志 {path.name}", flush=True)
    flights = read_flights(path)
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
    if not 1 <= opt.flight <= len(flights):
        raise ValueError(f"航次编号须在 1～{len(flights)} 之间")
    digest = sha256(path)
    output = opt.output or _destination()
    if opt.all:
        output.mkdir(parents=True, exist_ok=False)
    done = 0
    for number, flight in enumerate(flights, 1):
        if not opt.all and number != opt.flight:
            continue
        if not flight.ekf:
            print(f"第 {number} 航次缺少主 EKF 数据，已跳过", file=sys.stderr)
            continue
        source = dict(file=str(path), sha256=digest, number=number, **flight.summary())
        folder = output / f"flight-{number:02d}" if opt.all else output
        code = run_experiment("flight", opt.scene, opt.camera, experiment, folder, opt.seed,
                              flight=flight, source=source)
        if code:
            return code
        done += 1
    return 0 if done else 1


def _case_result(case, folder, code):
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
    if metrics.is_file():
        summary = json.loads(metrics.read_text())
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
    else:
        ok = False
    mismatch = {k: v for k, v in case.get("check", {}).items() if evidence.get(k) != v}
    return {
        "name": case["name"],
        "code": code,
        "expected": expected,
        "status": actual.get("status"),
        "error": actual.get("error"),
        "evidence": evidence,
        "unmet": mismatch,
        "passed": ok and not mismatch,
    }


def _batch(path, output, resume=False):
    """Expand a list of named experiments. Cases use exactly the ordinary run command."""
    path = path.expanduser().resolve()
    plan = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(plan, dict) or not isinstance(plan.get("cases"), list) or not plan["cases"]:
        raise ValueError("批处理需要非空 cases 列表")
    names = []
    for case in plan["cases"]:
        name = case.get("name") if isinstance(case, dict) else None
        if not isinstance(name, str) or not name or name in {".", ".."} or Path(name).name != name:
            raise ValueError(f"无效实验名 {name}")
        names.append(name)
    if len(set(names)) != len(names):
        raise ValueError("批处理实验名须唯一")
    if resume and (output is None or not (output / "plan.json").is_file()):
        raise ValueError("续跑需用 --output 指定已有 plan.json 的目录")
    output = output or _destination()
    output.mkdir(parents=True, exist_ok=resume)
    completed = {}
    if resume and (output / "batch.json").is_file():
        completed = {r["name"]: r for r in json.loads((output / "batch.json").read_text())}
    snapshot = output / "plan.json"
    if snapshot.exists() and json.loads(snapshot.read_text()) != plan:
        raise ValueError("原批处理计划与当前配置不一致，请换用空目录")
    write_json(snapshot, plan)
    report = []
    for case in plan["cases"]:
        name = case["name"]
        if (output / name).exists():
            prior = completed.get(name, {})
            actual = _case_result(case, output / name, prior.get("code"))
            if not prior.get("passed") or not actual["passed"]:
                raise ValueError(f"保留未完成或不一致记录 {output / name}，请另存后续跑")
            print(f"沿用已核验记录 · {name}", flush=True)
            report.append(actual)
            continue
        values = {**plan.get("defaults", {}), **case}
        for key in ("scene", "camera", "experiment"):
            if isinstance(values.get(key), str) and Path(values[key]).suffix:
                values[key] = str(path.parent / values[key])
        try:
            scene = load_scene(values.get("scene", "standard"))
            for layer, data in values.get("replace", {}).items():
                scene[layer] = data
            if isinstance(values.get("experiment"), dict):
                profile = values["experiment"].get("calibration")
                if isinstance(profile, str) and Path(profile).suffix:
                    values["experiment"]["calibration"] = str((path.parent / profile).resolve())
            code = run_experiment(
                values.get("mode", "sample"),
                scene,
                values.get("camera", "refresh"),
                values.get("experiment"),
                output / name,
                values.get("seed", 42),
            )
        except (TypeError, ValueError, OSError, RuntimeError) as exc:
            print(f"{name} · {exc}", file=sys.stderr)
            code = 1
        result = _case_result(case, output / name, code)
        report.append(result)
        if not result["passed"]:
            print(f"{name} · 未满足计划要求 {result}", file=sys.stderr)
        # A second interrupt during a resumed run must retain later completed cases.
        completed[name] = result
        write_json(output / "batch.json", [completed[n] for n in names if n in completed])
        if code == 130:
            return 130
    write_json(output / "batch.json", report)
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
        if name != "workbench":
            command.add_argument("--experiment")
            if name == "run":
                command.add_argument("--mode", choices=("sample", "sitl"), default="sample")
            command.add_argument("--rectify", action=argparse.BooleanOptionalAction,
                                 help="输出去畸变画面，--no-rectify 保留原始镜头畸变")
            command.add_argument("--residual-px", type=float, help="去畸变后角点残差，0 为理想针孔")
            command.add_argument("--output", type=Path)
            command.add_argument("--seed", type=int, default=42)
        else:
            command.add_argument("--record", type=Path)
    batch = commands.add_parser("batch")
    batch.add_argument("plan", type=Path)
    batch.add_argument("--output", type=Path)
    batch.add_argument("--resume", action="store_true")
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
        experiment = load_experiment(opt.experiment)
        if opt.rectify is not None:
            experiment["video"]["rectify"] = opt.rectify
        if opt.residual_px is not None:
            experiment["video"]["residual_px"] = opt.residual_px
        if opt.action == "from-log":
            return _from_log(opt, experiment)
        return run_experiment(
            opt.mode, opt.scene, opt.camera, experiment, opt.output or _destination(), opt.seed
        )
    if opt.action == "batch":
        return _batch(opt.plan, opt.output, opt.resume)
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
    record = Recording(opt.record)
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
