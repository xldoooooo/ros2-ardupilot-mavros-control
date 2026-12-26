"""Recheck an archived short UE replay against its legacy guide rails.

This offline diagnostic reads recorded poses only. Primary five-sphere alerts
survive the independent, conservative triangle and spinning-rotor checks.
"""

import argparse
import json
import math
from collections import defaultdict
from pathlib import Path

import numpy as np

from ..recording import sha256
from ..scanner import _bounds_block, _minimum, clearance
from ..scene import load_scene
from . import checked_asset, labelled_sections, signature
from .propeller import HEIGHT_M, MOTORS, TIP


def inspect_rails(world, rows):
    """Use continuous pose chords, including the sampled landing and launch."""
    rails = [box for box in world["boxes"] if box["kind"] in ("rail", "return")]
    if world.get("layout") or not rails or len(rows) < 2:
        raise ValueError("需要含导轨的旧单廊和至少两帧原始位姿")
    t = np.array([row["t"] for row in rows], dtype=float)
    pose = np.array([row["pose"] for row in rows], dtype=float)
    if (pose.shape != (len(t), 6) or not np.isfinite(pose).all() or not np.isfinite(t).all()
            or (np.diff(t) < 0).any()):
        raise ValueError("回放需要连续有序的有限六自由度位姿")
    body = world["body"]
    primary = clearance(rows, world["boxes"], body)
    nearest = rows[int(np.abs(t - primary["t"]).argmin())]
    location = {k: nearest[k] for k in ("frame", "t", "plant_source_s", "pose") if k in nearest}
    fcu = [_minimum(pose[:, :3], b, body["body_radius_m"], t) for b in rails]
    aircraft = checked_asset(world, "aircraft")
    groups = defaultdict(list)
    for name, section in labelled_sections(aircraft):
        groups["rotors" if name.startswith("rotor") else name].append(section)
    tip = math.hypot(TIP[0] * body["rotor_radius_m"], TIP[2])
    extent = np.array([tip, tip, TIP[3]])
    for sx, sy, _ in MOTORS:
        center = np.array([sx * body["hub_xy_m"], sy * body["hub_xy_m"], HEIGHT_M])
        groups["tip"].append((center - extent, center + extent))
    checks = {}
    for name, sections in groups.items():
        details, _ = _bounds_block(rows, rails, sections)
        checks[name] = {"sections": len(sections), "checks": details,
                            "nearest": min(details, key=lambda d: d["lower_bound_m"])}
    return {"hall_hash": signature(world, "hall"), "aircraft_sha256": sha256(aircraft),
                "primary": primary, "nearest_pose": location, "fcu": fcu, "tip_radius_m": tip, "sections": checks,
                "max_interval_s": float(np.diff(t).max()), "separated": all(g["nearest"]["separated"] for g in checks.values())}


def main():
    """Write evidence to a new file. Never modify an archive in place."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", default="strawberry_fuyang")
    parser.add_argument("--replay", type=Path, required=True, help="旧单廊 flight.jsonl")
    parser.add_argument("--output", type=Path, required=True, help="新建核查结果 JSON")
    args = parser.parse_args()
    with args.replay.open(encoding="utf-8") as stream:
        rows = [json.loads(line) for line in stream]
    result = inspect_rails(load_scene(args.scene)["world"], rows)
    result["source_sha256"] = sha256(args.replay)
    args.output.parent.mkdir(exist_ok=True, parents=True)
    with args.output.open("x", encoding="utf-8") as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write("\n")
    print(args.output, result["primary"]["clearance_m"], "m", "collision", result["primary"]["collision"])


if __name__ == "__main__":
    main()
