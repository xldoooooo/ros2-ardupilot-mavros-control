"""Run or re-audit a three-process StrawberrySim assembly test on the packaged sample."""
import argparse
import copy
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import stat
import subprocess
import time
import uuid

from PIL import Image, ImageChops, ImageStat

PHASES = ("save", "reopen", "restored")
PAIR = ("down", "gimbal")
TRIPLE = ("down", "gimbal_left", "gimbal_right")
FOUR = TRIPLE + ("gimbal_right_01",)
LENSES = {
    "save": {"rig-01-grid": PAIR, "rig-03-grid": PAIR, "rig-04-grid": TRIPLE,
             "rig-04-rotated": TRIPLE, "rig-04-four": FOUR},
    "reopen": {"rig-04-grid": FOUR, "rig-04-restored-grid": TRIPLE},
    "restored": {"rig-04-grid": TRIPLE},
}
LABELS = {3: "hangar", 5: "assembly", 7: "grid", 13: "right-12deg", 16: "rotated", 19: "copy",
          22: "offset", 25: "save-as", 28: "apply", 30: "saved", 32: "four", 43: "restored", 45: "restored-grid"}
FLAGS = ("-Explore", "-ExploreDefaults", "-ExploreCheck", "-RigCheck", "-ForceRes", "-ExploreTiming")


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def text(path):
    return path.read_text(encoding="utf-8-sig").strip()


def write_json(path, value):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2)


def equal(actual, expected, name):
    if isinstance(expected, dict):
        require(isinstance(actual, dict) and actual.keys() == expected.keys(), f"{name}: keys differ")
        for key in expected:
            equal(actual[key], expected[key], f"{name}.{key}")
    elif isinstance(expected, list):
        require(isinstance(actual, list) and len(actual) == len(expected), f"{name}: array size differs")
        for i, item in enumerate(expected):
            equal(actual[i], item, f"{name}[{i}]")
    elif type(expected) in (float, int):
        require(type(actual) in (int, float) and math.isclose(actual, expected, rel_tol=1e-12, abs_tol=1e-12),
                f"{name}: {actual!r} != {expected!r}")
    else:
        require(type(actual) is type(expected) and actual == expected, f"{name}: {actual!r} != {expected!r}")


def compare(path, reference):
    equal(json.loads(text(path)), reference, str(path))


def reference_rigs(package):
    rigs = {}
    for aircraft in ("01", "03", "04"):
        model = json.loads(text(package / "data/rigs" / aircraft / "camera_rig.json"))
        for key in ("resolved", "rig_hash"):
            model.pop(key, None)
        require(model["aircraft_id"] == aircraft, "Unexpected preset aircraft")
        ids = tuple(lens["camera_id"] for lens in model["instances"])
        require(ids == (TRIPLE if aircraft == "04" else PAIR), "Unexpected preset lens order")
        rigs[aircraft] = model
    # These in-memory expectations are used only for equality checks. No preset
    # or active file is ever created, populated or rewritten by the runner.
    turn = rigs["turn"] = copy.deepcopy(rigs["04"])
    mounts = {m["mount_id"]: m for m in turn["mounts"]}
    require([c["mount_id"] for c in turn["instances"]] == ["belly", "gimbal2", "gimbal"], "04 mount map")
    mounts["gimbal"]["joint"]["home_rad"] = [math.radians(12), 0]
    fork = rigs["copy"] = copy.deepcopy(turn)
    twin = copy.deepcopy(fork["instances"][2])
    twin.update(camera_id=FOUR[-1], required=False, enabled=True)
    twin["outputs"].update(path="{camera_id}", preview=True, record=False, stream=False, ros=False)
    fork["instances"].append(twin)
    shifted = rigs["offset"] = copy.deepcopy(fork)
    shifted["instances"][3]["T_mount_camera"][0][3] = .035
    return rigs


def expected_steps(phase):
    if phase == "save":
        for aircraft in ("01", "03"):
            for step in (*range(9), 49, 50, 51):
                yield aircraft, step
    end = {"save": range(33), "reopen": (*range(9), *range(40, 46)), "restored": range(8)}
    for step in (*end[phase], 60):
        yield "04", step


def rows(path):
    with path.open("r", encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def validate_png(path, size):
    with Image.open(path) as image:
        require(image.format == "PNG" and image.size == size, f"Unexpected image format or size: {path}")
        require(any(lo != hi for lo, hi in image.convert("RGB").getextrema()), f"Blank image: {path}")


def mae(first, second):
    with Image.open(first) as a, Image.open(second) as b:
        diff = ImageChops.difference(a.convert("RGB"), b.convert("RGB"))
        return sum(ImageStat.Stat(diff).mean) / 3


def phase_output(root, phase):
    return root.with_name(root.name + "-" + phase)


def check_phase(root, phase, rigs):
    out = phase_output(root, phase)
    require(text(out / "render.rc") == "0" and text(out / "explore-check.txt") == "passed", f"{phase}: early exit")
    options = text(out / "options.txt").splitlines()
    for flag in (*FLAGS, "-RenderOffscreen", "-RigJourney=" + phase, "-RigJourneyRoot=" + root.as_posix()):
        require(options.count(flag) == 1, f"{phase}: missing or duplicated {flag}")
    paths = [Path(flag.split("=", 1)[1]) for flag in options if flag.startswith("-FarmOutput=")]
    require(paths == [out], f"{phase}: wrong output directory")
    log = rows(out / "journey.csv")
    require([(r["aircraft"], int(r["step"])) for r in log] == list(expected_steps(phase)), f"{phase}: bad UI sequence")
    pid = int(log[0]["pid"])
    require(pid > 0 and text(root / (phase + ".done")) == f"{root.name[6:]},{pid}", f"{phase}: wrong receipt")
    scheduler = out / "scheduling.txt"
    if scheduler.exists():
        require(text(scheduler).startswith(f"pid={pid} "), f"{phase}: PID differs from run.ps1")
    events = rows(out / "explore-events.csv")
    names = [e["event"] for e in events]
    require(names and names[0] == "app_open" and names[-1] == "close", f"{phase}: lifecycle did not close")
    require(names.count("hangar") == names.count("start") == (3 if phase == "save" else 1),
            f"{phase}: missing hangar selection")
    require(names.count("preview_on") == len(LENSES[phase]), f"{phase}: missing preview session")
    require(all(e["frame"] == "0" and float(e["source_s"]) == 0 for e in events if e["event"] == "preview_on"),
            f"{phase}: expected the held first sample")
    screens = {}
    for event in log:
        step = int(event["step"])
        aircraft = event["aircraft"]
        require(event["ok"] == "1" and event["phase"] == phase and int(event["pid"]) == pid, f"{phase}: failed {step}")
        if step not in LABELS:
            require(not event["ui"], f"{phase}: unexpected UI file")
            continue
        label = f"rig-{aircraft}-{LABELS[step]}"
        require(event["ui"] == label + ".png", f"{phase}: UI file mismatch at {step}")
        validate_png(out / event["ui"], (1920, 1080))
        screens[label] = digest(out / event["ui"])
        if step in (3, 5, 13, 19, 22, 30, 43):
            key = {13: "turn", 19: "copy", 22: "offset", 30: "offset", 43: "04"}.get(
                step, "offset" if phase == "reopen" else aircraft)
            compare(out / (label + ".json"), rigs[key])
    feed_rows = rows(out / "lenses.csv")
    expected = [(batch, camera) for batch, ids in LENSES[phase].items() for camera in ids]
    require([(r["batch"], r["camera_id"]) for r in feed_rows] == expected, f"{phase}: missing or reordered snapshots")
    images, names, errors = {}, {}, {}
    for row in feed_rows:
        batch, camera = row["batch"], row["camera_id"]
        require(row["frame"] == "0" and float(row["source_s"]) == 0, f"{batch}: no common held sample")
        require(re.fullmatch(rf"lens-{camera}-000000-[A-Fa-f0-9]{{12}}\.png", row["file"]), f"{batch}: snapshot ID")
        size = (1920, 1200 if camera == "down" else 1080)
        require((int(row["width"]), int(row["height"])) == size, f"{batch}: output size {camera}")
        path = root / "Rigs/Snapshots" / row["file"]
        validate_png(path, size)
        images[batch, camera] = path
        names[path.name] = digest(path)
    require(len(names) == len(expected), f"{phase}: reused snapshot")
    for batch, ids in LENSES[phase].items():
        if len(ids) >= 3:
            d = mae(images[batch, TRIPLE[1]], images[batch, TRIPLE[2]])
            require(d > 0, f"{batch}: left and right are identical")
            errors[batch + "/left-v-right"] = d
        if len(ids) == 4:
            d = mae(images[batch, TRIPLE[2]], images[batch, FOUR[3]])
            require(d > 0, f"{batch}: offset copy is identical to right")
            errors[batch + "/right-v-copy"] = d
    if phase == "save":
        change = [mae(images["rig-04-grid", c], images["rig-04-rotated", c]) for c in TRIPLE]
        require(change[2] > max(change[:2]), "Turning the right gimbal did not primarily change that view")
        errors["right-turn/down-left-right"] = change
    return {"pid": pid, "screens": screens, "images": names, "rgb_mae_8bit": errors}


def ensure_private(root):
    require(re.fullmatch(r"rigui-[a-f0-9]{32}", root.name), f"Invalid session directory: {root}")
    for entry in (root, *root.rglob("*")):
        flags = getattr(entry.lstat(), "st_file_attributes", 0)
        require(not entry.is_symlink() and not flags & stat.FILE_ATTRIBUTE_REPARSE_POINT,
                f"Unexpected link inside test workspace: {entry}")
    require(text(root / "identity.txt") == "StrawberrySim-RigJourney-v1/" + root.name[6:], "Session identity mismatch")


def fingerprints(package):
    binary = package / "StrawberrySim/Binaries/Win64/StrawberrySim.exe"
    if not binary.is_file():
        binary = binary.with_name("StrawberrySim-Win64-Shipping.exe")
    assets = [binary, package / "samples/demo.jsonl", package / "samples/demo.bin",
              package / "data/fuyang/sample/scene.json"]
    assets.extend(package / "data/rigs" / model / "camera_rig.json" for model in ("01", "03", "04"))
    return {path.relative_to(package).as_posix(): digest(path) for path in assets}


def state(root):
    return {path.name: {"sha256": digest(path), "mtime_ns": path.stat().st_mtime_ns}
            for path in sorted((root / "Rigs").glob("*.json"))}


def launch(root, phase, game, script, projection):
    out = phase_output(root, phase)
    require(not out.exists() and not out.is_symlink(), f"Refusing to reuse {out}")
    ensure_private(root)
    options = [*FLAGS, "-RigJourney=" + phase, "-RigJourneyRoot=" + root.as_posix()]
    if projection:
        options.append("-PreviewProjection=" + projection.as_posix())
    env = dict(os.environ, JOURNEY_ROOT=str(root.parent), JOURNEY_SCRIPT=str(script), JOURNEY_NAME=out.name,
               JOURNEY_GAME=game, JOURNEY_FLAGS=json.dumps(options))
    # One PowerShell process per run, each waiting on its actual UE child.
    # No paths or user-controlled values are interpolated into executable text.
    command = """$ErrorActionPreference='Stop'
    [string[]]$flags = ConvertFrom-Json -InputObject $env:JOURNEY_FLAGS
    & $env:JOURNEY_SCRIPT -Runs $env:JOURNEY_ROOT -Name $env:JOURNEY_NAME -Game $env:JOURNEY_GAME -Options $flags
    """
    host = shutil.which("pwsh") or shutil.which("powershell.exe")
    require(host is not None, "PowerShell is unavailable")
    print(f"{phase}: {out}", flush=True)
    before, begin = state(root), time.time_ns()
    result = subprocess.run([host, "-NoProfile", "-NonInteractive", "-Command", command], env=env,
                            creationflags=subprocess.CREATE_NO_WINDOW, check=False)
    end = time.time_ns()
    require(result.returncode == 0, f"{phase}: run.ps1 returned {result.returncode}")
    ensure_private(root)
    require((out / "journey.csv").is_file() and (root / (phase + ".done")).is_file(),
            f"{phase}: missing journey trace or receipt. Check the package includes FarmRigJourney.cpp.")
    # Archive the game's real active files while the process is stopped. Never
    # copy anything into Rigs, including during either later startup.
    with (root / "Rigs/active-04.json").open("rb") as src, (out / "active-at-exit.json").open("xb") as dest:
        shutil.copyfileobj(src, dest)
    write_json(out / "execution.json", {"start_ns": begin, "end_ns": end, "before": before, "after": state(root)})


def verify_exit(root, phase, rigs, previous):
    out = phase_output(root, phase)
    stamp = json.loads(text(out / "execution.json"))
    require(stamp["start_ns"] >= previous["end_ns"] and stamp["end_ns"] > stamp["start_ns"], "Overlapping runs")
    require(stamp["before"] == previous["after"], f"{phase}: user folder changed between processes")
    require(set(stamp["after"]) == {"active-04.json", "shifted-04.json"}, f"{phase}: unexpected saved rigs")
    active, backup = stamp["after"]["active-04.json"], stamp["after"]["shifted-04.json"]
    require(active["sha256"] == digest(out / "active-at-exit.json"), "Active archive mismatch")
    require(backup["sha256"] == digest(root / "Rigs/shifted-04.json"), "Named copy changed")
    compare(out / "active-at-exit.json", rigs["offset" if phase == "save" else "04"])
    compare(root / "Rigs/shifted-04.json", rigs["offset"])
    if phase == "save":
        require(active["sha256"] == backup["sha256"], "Save As and Apply differ")
    else:
        require(backup == previous["after"]["shifted-04.json"], "Named copy rewritten")
        if phase == "restored":
            require(stamp["before"] == stamp["after"], "Clean restart rewrote profile")
    return stamp


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs", required=True, type=Path, help="absolute Task9 batch root used with run.ps1")
    parser.add_argument("--game", required=True, help="packaged Windows run name")
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--run", action="store_true", help="start three serial offscreen game processes")
    action.add_argument("--audit", metavar="SESSION", help="recheck an existing rigui-... name, read only")
    parser.add_argument("--projection", type=Path, help="optional matching projection.json for rig import checks")
    args = parser.parse_args()
    require(args.runs.is_absolute() and args.runs.is_dir(), "Use an existing absolute --runs directory")
    require(re.fullmatch(r"[A-Za-z0-9_-]+", args.game), "Invalid game name")
    runs = args.runs.resolve()
    package = runs / "dist" / args.game / "Windows"
    sealed = fingerprints(package)
    rigs = reference_rigs(package)
    run_script = Path(__file__).resolve().parent / "StrawberrySim/Source/run.ps1"
    projection = args.projection.resolve(strict=True) if args.projection else None
    if args.run:
        require(os.name == "nt" and run_script.is_file(), "Run from visual_simulation/ue on Windows")
        require(not any(c.isspace() for c in str(runs) + str(projection)), "Use paths without spaces for run.ps1")
        token = uuid.uuid4().hex
        root = runs / ("rigui-" + token)
        root.mkdir()
        print(f"Session: {root}", flush=True)
        with (root / "identity.txt").open("x", encoding="ascii") as stream:
            stream.write("StrawberrySim-RigJourney-v1/" + token)
        write_json(root / "inputs.json", {"game": args.game, "files": sealed,
                   "projection": digest(projection) if projection else None})
    else:
        require(re.fullmatch(r"rigui-[a-f0-9]{32}", args.audit), "Use just the session name")
        root = runs / args.audit
    ensure_private(root)
    inputs = json.loads(text(root / "inputs.json"))
    require(inputs["game"] == args.game and inputs["files"] == sealed, "Packaged inputs differ")
    if projection:
        require(inputs["projection"] == digest(projection), "Projection file differs")
    report, pids, files = {}, set(), set()
    previous = {"end_ns": 0, "after": {}}
    for phase in PHASES:
        if args.run:
            launch(root, phase, args.game, run_script, projection)
        report[phase] = check_phase(root, phase, rigs)
        previous = verify_exit(root, phase, rigs, previous)
        pid = report[phase]["pid"]
        require(pid not in pids, f"Repeated PID {pid}")
        pids.add(pid)
        files.update(report[phase]["images"])
        print(f"{phase}: PID {pid}, {len(report[phase]['screens'])} UI images, {len(report[phase]['images'])} snapshots")
    require(state(root) == previous["after"], "Unexpected final profile state")
    require(len(files) == 24 and files == {p.name for p in (root / "Rigs/Snapshots").glob("*.png")},
            "Snapshot inventory mismatch")
    require(fingerprints(package) == sealed, "Packaged inputs changed during checks")
    if args.run:
        write_json(root / "evidence.json", report)
    else:
        equal(report, json.loads(text(root / "evidence.json")), "Re-audited evidence")
    print("Passed three-process offscreen UI check. Held sample only. No Tag, desktop input or real-time claim.")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, TypeError) as error:
        raise SystemExit(f"rig_journey: {error}") from None
