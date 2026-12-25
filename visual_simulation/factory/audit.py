"""Audit synchronized plant and motor states using actual exposures, without ROS or a GPU."""

import argparse
import json
from collections import Counter
from pathlib import Path

import numpy as np

from ..recording import sha256, write_json
from ..scene import load_scene
from .contact import Survey
from .rig import Motion, Rig


def audit(record, output):
    """Replay every recorded drive row. Compare both cameras to the canonical state."""
    world = load_scene(record / "scene.yaml")["world"]
    manifest = json.loads((record / "manifest.json").read_text())
    if sha256(world["asset"]) != manifest["assets"].get(world["asset"]):
        raise ValueError("记录的 GLB 与当前场景不一致")
    rig = Rig(world["asset"], world["origin"])
    observer = Motion(world, rig)
    survey = Survey(world, rig)
    inputs, frames = [], []
    with (record / "timeline.jsonl").open("rb") as stream:
        for line in stream:
            if line.startswith(b'{"stream":"drive",'):
                inputs.append(json.loads(line))
            elif line.startswith(b'{"stream":"frames",'):
                frames.append(json.loads(line))
    with (record / "media/gimbal.jsonl").open("rb") as stream:
        side = [json.loads(line) for line in stream]
    if not inputs or not frames or not side:
        raise ValueError("缺少双路或驱动记录")
    # Compare by source stamp, since the two real exposure grids have different epochs.
    states = {}
    for row in inputs:
        observer.advance(row)
        states[row["source_s"]] = observer.diagnostics()
    # Reuse the estimator's airborne threshold, only as an audit slice.
    airborne = [states[r["source_s"]] for r in inputs if r["pose"][2] > world.get("ground_z", 0) + 0.20]
    result = {
        "inputs": len(inputs),
        "source_counts": dict(Counter(s["motor_source"] for s in states.values())),
        "airborne_counts": dict(Counter(s["motor_source"] for s in airborne)),
        "airborne_stops": sum(not any(s["rpm"]) for s in airborne),
        "asset": sha256(world["asset"]),
    }
    for name, series in (("down", frames), ("gimbal", side)):
        samples = [states[r["plant_source_s"]] for r in series]
        delta = {
            field: float(
                np.max(np.abs(np.asarray([r[field] for r in series]) - np.asarray([s[field] for s in samples])))
            )
            for field in ("phase_rad", "rpm", "max_bend_m")
        }
        age = [(r["source_s"] - r["plant_source_s"]) * 1000 for r in series]
        result[name] = {
            "count": len(series),
            "max_abs": delta,
            "age_ms": np.percentile(age, [0, 50, 95, 100]).tolist(),
        }
    result["probes"] = []
    # A new player first seeks to the largest motion, then goes backward and forward.
    peak = max(frames, key=lambda r: r["max_bend_m"])["plant_source_s"]
    observer = Motion(world, rig)
    for stamp in [peak, inputs[0]["source_s"], side[len(side) // 2]["plant_source_s"], peak]:
        row = next(i for i in inputs if i["source_s"] == stamp)
        observer.seek(inputs, row["t"])
        result["probes"].append(
            dict(
                t=row["t"],
                source_s=stamp,
                pose=row["pose"],
                replay_match=observer.diagnostics() == states[stamp],
                **survey.clearance(row["pose"], observer.pack(), row["t"]),
            )
        )
    write_json(output, result)
    print(output, result["down"], result["gimbal"])
    if any(max(result[n]["max_abs"].values()) or result[n]["age_ms"][0] < 0 for n in ("down", "gimbal")):
        raise ValueError("曝光记录与源驱动重放不一致")
    if not all(item["replay_match"] for item in result["probes"]):
        raise ValueError("随机跳转与顺序重放不一致")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("record", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    audit(args.record, args.output)
