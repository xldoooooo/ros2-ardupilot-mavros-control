"""Generate small, explicit SITL experiments for the normal batch runner.

Write the YAML once, retain it with the batch and reuse it to resume.
"""

import argparse
from copy import deepcopy
from pathlib import Path

import yaml

from .search.plan import case, extra

ROOT = Path(__file__).parent


def _plan(path):
    return yaml.safe_load((ROOT / path).read_text())


def cameras():
    """Dual-camera tests keep the delivery contract at both source rates."""
    short = _plan("inspection_media/factory-short.yaml")["cases"][0]
    for backend in ("egl", "opencv"):
        row = deepcopy(short)
        row["name"] = f"{backend}-60"
        row["scene"] = "factory" if backend == "egl" else "fuyang"
        row["experiment"].update(gimbal_fps=60, video={"fps": 60})
        if backend == "egl":
            row["experiment"]["video"].update(
                backend=backend, rectify=True, residual_px=0
            )
        yield row
    for location in ("jiande", "fuyang"):
        row = deepcopy(short)
        scene = f"strawberry_{location}"
        row.update(name=scene, scene=scene)
        row["check"]["collision"] = False
        yield row
    full = _plan("inspection_media/dual30.yaml")["cases"][0]
    full.update(name="factory-full", scene="factory")
    full["experiment"]["video"].update(backend="egl", rectify=True, residual_px=0)
    full["check"]["collision"] = False
    yield full
    stress = deepcopy(full)
    stress["name"] = "factory-60"
    stress["experiment"]["gimbal_fps"] = stress["experiment"]["video"]["fps"] = 60
    yield stress
    crop = deepcopy(full)
    crop.update(name="fuyang-crop-full", scene="strawberry_fuyang")
    yield crop
    light = deepcopy(crop)
    light["name"] = "fuyang-light"
    light["experiment"]["video"]["backend"] = "opencv"
    yield light
    crop60 = deepcopy(crop)
    crop60["name"] = "fuyang-crop-60"
    crop60["experiment"]["gimbal_fps"] = crop60["experiment"]["video"]["fps"] = 60
    yield crop60


def boundary():
    """Compare the same noise realization with and without forward search."""
    for permille in (-40, 0, 40, 80, 120):
        for mode in ("off", "continuous"):
            row = case(f"drift-{permille:+d}-{mode}", permille / 1000, mode=mode)
            row["experiment"]["odin"]["noise"] = [0.002, 0.002, 0.03]
            if mode == "off" and permille in (-40, 80, 120):
                row.update(
                    expect="failed",
                    reason="未识别到预期 Tag 1",
                    check={"jobs": 1, "applied": 0, "fused": 0, "released": 1},
                )
            row["check"]["landed"] = True
            yield row


def limits():
    """Continue beyond the initial search bracket. Keep the original success gate."""
    for permille in (-80, -100, -120, 140, 160, 200):
        row = case(f"drift-{permille:+d}-continuous", permille / 1000)
        row["experiment"]["odin"]["noise"] = [0.002, 0.002, 0.03]
        row["check"]["landed"] = True
        yield row


def sensors():
    """Small independent perturbations, followed by two coupled faults."""
    variants = {
        "reference": {},
        "bias-left": {"odin": {"bias": [0, 0.12, 0]}},
        "bias-right": {"odin": {"bias": [0, -0.12, 0]}},
        "yaw": {"odin": {"bias": [0, 0, 1.2]}},
        "slow": {"cruise_m_s": 0.6},
        "jump": {"odin": {"jumps": [[24, 0, 0.08, 0]]}},
        "freeze": {
            "disturbances": [
                {"event": "submitted", "action": "odin_freeze", "duration_s": 0.25}
            ]
        },
        "outage": {
            "disturbances": [{"at_s": 24, "action": "odin_outage", "duration_s": 0.045}]
        },
        "delay-odom": {"odin": {"delay_s": 0.035}},
        "delay-camera": {"video": {"fps": 15, "delay_s": 0.08}},
        "drop-camera": {"video": {"fps": 15, "drop": 0.3}},
        "hide": {
            "disturbances": [{"waypoint": 2, "action": "hide_tags", "duration_s": 12}]
        },
        "gust": {"shove": [1.25, 0.25, 0.08]},
        "skew": {"video": {"fps": 15, "delay_s": 0.40, "clock_offset_s": 0.35}},
        "combined": {
            "video": {"fps": 15, "delay_s": 0.08, "drop": 0.15},
            "odin": {"delay_s": 0.025, "bias": [0, -0.1, 0.5]},
        },
    }
    for name, config in variants.items():
        row = case(name, 0, mode="off", **config)
        row["check"]["landed"] = True
        if actions := config.get("disturbances"):
            row["check"]["actions"] = [a["action"] for a in actions]
        yield row
    for name, height, distance in (("high", 1.5, 5.06), ("short", 0.9, 2.5)):
        row = case(name, 0, mode="off")
        for point in row["replace"]["waypoints"]:
            point["z"] = height
        row["replace"]["waypoints"][-1]["x"] = row["replace"]["tags"][0]["x"] = distance
        row["check"]["landed"] = True
        yield row
    for row in extra():
        if row["name"] in (
            "reacquire",
            "gap",
            "occluded",
            "wrong",
            "window",
            "window-ok",
        ):
            row["check"]["landed"] = True
            if row["name"] in ("gap", "reacquire"):
                row["check"]["line_reacquired"] = True
            yield row


def obstacles():
    """Separate a thin pole, two parallel posts, and a lateral crossing."""
    template = _plan("experiments/avoidance.yaml")["cases"][1]
    for name, width, offset in (
        ("pole", 0.36, 0),
        ("thin", 0.08, 0),
        ("edge", 0.12, 0.33),
        ("pair", 0.12, 0.52),
        ("cart", 0.36, -1.2),
    ):
        row = deepcopy(template)
        row.update(name=name, scene="aisle")
        boxes = row["replace"]["world"]["boxes"]
        pole = boxes[-1]
        pole.update(center=[2.5, offset, 1.5], size=[width, width, 3])
        if name == "pair":
            boxes.append(dict(pole, id="other", center=[2.5, -offset, 1.5]))
        if name == "cart":
            pole.update(active_s=[21, 29], velocity_m_s=[0, 0.36, 0])
        yield row


def crossing():
    """Bracket the observed right rear rotor overlap at 0.36 m/s."""
    cart = next(row for row in obstacles() if row["name"] == "cart")
    for speed in (0.30, 0.36, 0.42):
        row = deepcopy(cart)
        row["name"] = f"crossing-{round(speed * 100)}"
        row["replace"]["world"]["boxes"][-1]["velocity_m_s"][1] = speed
        yield row


def occlusion():
    """A successful transfer must fail visual acceptance when a moving screen covers plate 1."""
    row = _plan("inspection_media/factory-short.yaml")["cases"][0]
    world = _plan("scenes/factory.yaml")["world"]
    world["asset"] = str((ROOT / "factory/hall.glb").resolve())
    world["boxes"].append(
        {
            "id": "screen",
            "kind": "obstacle",
            "center": [-1.2, 1, 1.25],
            "size": [2, 0.1, 1],
            "active_s": [15, 38],
            "velocity_m_s": [0.105, 0, 0],
        }
    )
    row.update(name="covered-plate", scene="factory")
    row["replace"]["world"] = world
    yield row


GROUPS = (cameras, boundary, limits, sensors, obstacles, crossing, occlusion)


def plan(groups, seeds, only=None):
    """Return an ordinary plan with one consistent seed axis for each selected case."""
    rows = [row for group in GROUPS if group.__name__ in groups for row in group()]
    if only:
        rows = [row for row in rows if row["name"] in only]
        if unknown := set(only) - {row["name"] for row in rows}:
            raise ValueError(f"未找到实验 {sorted(unknown)}")
    data = {
        "defaults": {
            "mode": "sitl",
            "scene": "tag13",
            "camera": "refresh",
            "seed": seeds[0],
        },
        "cases": rows,
    }
    if len(seeds) > 1:
        data["matrix"] = {"seed": seeds}
    return data


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("groups", choices=[g.__name__ for g in GROUPS], nargs="+")
    parser.add_argument("--seeds", nargs="+", type=int, default=[42])
    parser.add_argument("--only", nargs="+")
    args = parser.parse_args()
    print(
        yaml.safe_dump(
            plan(args.groups, args.seeds, args.only),
            sort_keys=False,
            allow_unicode=True,
        ),
        end="",
    )
