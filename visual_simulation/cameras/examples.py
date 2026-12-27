"""Portable 60 Hz optical reference and explicit negative camera-rig fixtures.

The local point targets and empty plant stream are for projection checks.
They do not represent a flight or a rendering of the existing factory.
"""

import json
import math
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

from ..recording import write_json
from ..scene import tag_corners
from .exposure import NS, ExposureClock
from .schema import cameras, editable_rig, load_rig, save_rig

# Ten seconds, left-closed and right-open. Include a complete reversal and a
# separate right-only command with body, ground print and other lenses held fixed.
SOURCE_HZ = 60
PHASES = ("still", "roll", "pitch", "turn", "right_only")


def _source(frame):
    t = frame / SOURCE_HZ
    phase = PHASES[int(t // 2)]
    pulse = math.sin(math.pi * (t % 2) / 2) ** 2
    pose = [-.1, 0, 1.25, 0., 0., 0.]
    commands = {}
    if phase == "roll":
        pose[3] = .10 * pulse
    if phase == "pitch":
        pose[4] = -.12 * pulse
    if phase == "turn":
        pose[5] = math.pi * pulse
    if phase == "right_only":
        commands = {"gimbal": [.20 * pulse, 0.]}
    return {"frame": frame, "t": t, "plant_source_s": t, "scene": "fuyang", "pose": pose, "commands": commands,
            "phase": phase, "rpm": [0] * 4, "phase_rad": [0] * 4, "count": 0, "offset_bytes": 0}


def _points():
    tag = {"id": 0, "x": -.05, "y": 0., "size": .15}
    points = {"tag0": tag_corners(tag).tolist()}
    for name, sign, x, z in (("left17", 1, -.075, 1.335), ("right38", -1, -.158, 1.392)):
        points[name] = [[x + sign*u, sign*.448, z + v]
                        for u, v in ((-.03, .025), (.03, .025), (.03, -.025), (-.03, -.025))]
    return points


def project(camera, world_camera, xyz):
    """Project known ENU points onto the delivered pixel grid, preserving invisible corners."""
    matrix = np.asarray(world_camera, float)
    local = (np.asarray(xyz, float) - matrix[:3, 3]) @ matrix[:3, :3]
    uv = cv2.projectPoints(local, np.zeros(3), np.zeros(3), np.asarray(camera["K"], float),
                           np.asarray(camera["D"], float))[0].reshape(-1, 2)
    return [[u, v] if z > 0 and 0 <= u < camera["width"] and 0 <= v < camera["height"] else None
            for (u, v), z in zip(uv, local[:, 2], strict=True)]


def _invalid(root):
    """Publish complete inputs that must fail validation, without stale hash shortcuts."""
    folder = root / "invalid"
    folder.mkdir()
    failures = {}
    for case in ("duplicate", "parent", "cycle", "resolution", "legacy", "required"):
        model = editable_rig()
        if case == "duplicate":
            model["instances"][-1]["camera_id"] = "down"
        if case == "parent":
            model["mounts"][0]["parent_id"] = "missing"
        if case == "cycle":
            model["mounts"][0]["parent_id"] = "gimbal2"
            model["mounts"][1]["parent_id"] = "belly"
        if case == "resolution":
            model["instances"][0]["algorithm"] = {"height": 1080}
        if case == "legacy":
            model.update(protocol_version=1, sensors="both")
        if case == "required":
            model["instances"][1]["enabled"] = False
        path = folder / (case + ".json")
        write_json(path, model)
        try:
            cameras(path)
        except ValueError as error:
            failures[case] = str(error)
        else:
            raise RuntimeError(f"错误样例未被拒绝 {case}")
    return failures


def _write_row(stream, row):
    stream.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")


def generate_examples(folder):
    """Build independently readable snapshots, source poses, projections and both schedules."""
    from ..camera_rig import CameraRig

    root = Path(folder)
    root.mkdir(parents=True, exist_ok=True)
    if any(root.iterdir()):
        raise FileExistsError(f"请提供新目录以免覆盖已有样例 {root}")
    summary = {"invalid": _invalid(root), "rigs": {}}
    for key in ("01", "03", "04", "04-ue", "04-fixed", "04-mixed"):
        (root / key).mkdir()
        rig = editable_rig("04" if key == "04-mixed" else key)
        if key == "04-mixed":
            rig["rig_id"] = "inspection-04-mixed"
            down = next(row for row in rig["instances"] if row["camera_id"] == "down")
            down["fps"] = 60
        frozen = save_rig(rig, root / key / "camera_rig.json")
        summary["rigs"][key] = frozen["rig_hash"]
    points = _points()
    cases = []
    (root / "source.bin").touch()
    rig = CameraRig(root / "04/camera_rig.json")
    settings = rig.cameras
    data = []
    with (root / "source.jsonl").open("x", encoding="utf-8") as stream:
        for frame in range(10 * SOURCE_HZ):
            state = _source(frame)
            poses = rig.poses(state["pose"], state["t"], state["commands"])
            state["gimbals"] = rig.gimbals
            _write_row(stream, state)
            data.append((state, poses))
            if frame % (2 * SOURCE_HZ) == SOURCE_HZ:
                pixels = {name: {target: project(settings[name], transform, xyz)
                                 for target, xyz in points.items()} for name, transform in poses.items()}
                cases.append({"state": state, "pixels": pixels, "T_world_camera": {
                    name: matrix.tolist() for name, matrix in poses.items()}})
    write_json(root / "projection.json", {"rig_hash": rig.rig_hash, "points_enu_m": points, "cases": cases})
    for key, expected in (("04", 300), ("04-mixed", 600)):
        snapshot = load_rig(root / key / "camera_rig.json")
        clock = ExposureClock({c["camera_id"]: c for c in snapshot["resolved"]})
        counts = Counter()
        with (root / key / "schedule.jsonl").open("x", encoding="utf-8") as stream:
            for state, poses in data:
                source_ns = round(state["t"] * NS)
                for event in clock.due(source_ns):
                    name = event["camera_id"]
                    counts[name] += 1
                    event.update(frame=state["frame"], source_ns=source_ns, T_world_camera=poses[name].tolist())
                    if event["exposure_ns"] != source_ns:
                        raise RuntimeError(f"曝光未命中 60 Hz 状态 {event}")
                    _write_row(stream, event)
        if counts != {"down": expected, "gimbal_left": 300, "gimbal_right": 300}:
            raise RuntimeError(f"{key} 曝光计数不符 {counts}")
        summary[key] = counts
    write_json(root / "summary.json", summary)
    return summary
