"""Reproducible ENU rotor/plant comparisons with synthetic or actual exported organs.
Every case uses a fresh solver and synthetic inputs. No SITL, Qt or GPU is needed.
"""

import argparse
import csv
import hashlib
import json
import math
from dataclasses import asdict
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np
import yaml

from ..scene import load_scene
from .dynamics import HZ, Dynamics, Physics

# Same launch window and observation stations throughout. Offsets in ENU m.
CASES = {
    "still": {"gain": 0.0},
    "hover": {},
    "low": {"dz": -0.14},
    "high": {"dz": 0.18},
    "near": {"dy": 0.085},
    "far": {"dy": -0.085},
    "slow": {"speed": 0.8},
    "fast": {"speed": 1.6},
    "weak": {"thrust_scale": 0.65},
    "strong": {"thrust_scale": 1.35},
    "stiff": {"stiffness": 1.8},
    "ambient": {"ambient_m_s": [0.15, 0.45, -0.2]},
    "fans": {"fan_m_s": 1.8},
    "pwm": {"pwm": True},
}

# First three are upstream, central and downstream leaf tips. Fourth is a distant control.
COLUMNS = (
    "t_s", "rpm_1", "phase_1_rad", "thrust_1_N", "wind_x", "wind_y", "wind_z", "wind_m_s",
    "load_mN", "tip_x_mm", "tip_y_mm", "tip_z_mm", "tip_mm", "twist_deg", "fruit_deg",
    "upstream_mm", "downstream_mm", "remote_mm", "max_tip_mm", "step_ms",
)
DURATION = 8  # seconds, including free decay


def stations(world, full):
    """Locate repeatable stations at the third tier, or choose nearest actual GLB tips."""
    crop = world["crop"]
    y = crop["aisle_width_m"] / 2 - 0.042
    z = crop["first_lip_m"] + min(crop["levels"] - 1, 2) * crop["pitch_m"] + 0.14
    x = crop["start_x_m"] + 3.75 * (crop["length_m"] / crop["bays"])
    probes = [
        ["leaf", [a, y + 0.17, z - 0.15], [a, y, z], [0.14, -0.28, 0.91], 0.010]
        for a in (x - 0.9, x, x + 0.9, x + 7)
    ]
    probes.append(["fruit", [x, y + 0.059, z - 0.07], [x, y, z - 0.17], [0, -1, 0], 0.0012])
    if not full:
        return probes, list(range(len(probes)))

    from . import checked_asset
    from .rig import Rig

    organs = Rig(checked_asset(world, "hall"), world.get("origin", (0, 0, 0))).organs
    tips = np.array([o[2] for o in organs])
    kinds = np.array([o[0] for o in organs])
    selected = []
    for kind, _, target, *_ in probes:
        candidates = np.flatnonzero(kinds == kind)
        selected.append(int(candidates[np.linalg.norm(tips[candidates] - target, axis=1).argmin()]))
    return organs, selected


def source(t, center, hover_rpm, speed=0.0, dy=0.0, dz=0.0, gain=1.0, pwm=False):
    """Start at 0.5 s, accelerate to 1.5 s, pass at 3 s and decelerate from 4.5 to 5 s."""
    x, _, z = center
    pose = [x - 0.16 + speed * (t - 3), dy, z + 0.19 + dz, 0, 0, 0]
    fraction = max(0.0, min(1.0, t - 0.5, (5.0 - t) * 2))
    amplitude = gain * (1 - math.cos(fraction * math.pi)) / 2
    drive = {"outputs": [1000 + 600 * amplitude] * 4} if pwm else {"rpm": [hover_rpm * amplitude] * 4}
    return pose, drive


def experiment(world, organs, selected, options, hz=HZ):
    """Sample the same positions throughout one case, with no image interpolation."""
    up, leaf, down, far, fruit = selected
    center = np.array(organs[leaf][2])
    rest = np.subtract(organs[fruit][2], organs[fruit][1])
    config = world.get("dynamics", {}) | {k: v for k, v in options.items() if k in Physics.__dataclass_fields__}
    trajectory = {k: v for k, v in options.items() if k not in config}
    model = Dynamics(dict(world, dynamics=config), organs)
    samples = []
    for tick in range(DURATION * hz + 1):
        t = tick / hz
        pose, drive = source(t, center, model.params.hover_rpm, **trajectory)
        before = perf_counter()
        model.advance(t, pose, **drive)
        elapsed = (perf_counter() - before) * 1000
        shift = model.displacement
        swing = rest + shift[fruit]
        angle = math.degrees(math.atan2(np.linalg.norm(np.cross(rest, swing)), rest @ swing))
        lengths = np.linalg.norm(shift, axis=1) * 1000
        v = model.wind[leaf]
        samples.append((
            t, model.rpm[0], model.phase[0], model.thrust[0], *v, np.linalg.norm(v),
            np.linalg.norm(model.force[leaf]) * 1000, *(shift[leaf] * 1000), lengths[leaf],
            math.degrees(model.twist[leaf]), angle, lengths[up], lengths[down], lengths[far], lengths.max(), elapsed,
        ))
    return np.array(samples)


def decay(series):
    """Positive peaks of the dominant signed component after spin-down, without interpolation."""
    x = series["t_s"]
    i = x >= 5.2
    data = np.array([series[f"tip_{k}_mm"][i] for k in "xyz"])
    y = data[np.max(np.abs(data), axis=1).argmax()]
    peaks = np.flatnonzero((y[1:-1] > y[:-2]) & (y[1:-1] >= y[2:]) & (y[1:-1] > 0.001)) + 1
    if len(peaks) < 3:
        return None, None
    ts = x[i][peaks]
    slope = np.polyfit(ts, np.log(y[peaks]), 1)[0]
    return 1 / np.diff(ts).mean(), -1 / slope if slope < 0 else None


def summary(samples, background):
    values = dict(zip(COLUMNS, samples.T, strict=True))
    freq, tau = (None, None) if background else decay(values)
    peaks = {f"peak_{key}": values[key].max() for key in (
        "wind_m_s", "load_mN", "tip_mm", "fruit_deg", "remote_mm", "max_tip_mm",
    )}
    times = {f"{key}_peak_s": values["t_s"][values[key].argmax()] for key in (
        "upstream_mm", "tip_mm", "downstream_mm",
    )}
    return dict(
        **peaks, **times, free_hz=freq, decay_time_s=tau, final_mm=values["tip_mm"][-1],
        step_ms_median_p95_max=np.percentile(values["step_ms"], [50, 95, 100]).tolist(),
    )


def plot(path, curves):
    """Produce an offline comparison using physical axes; exact samples are in each CSV."""
    plots = (
        ("Plant wind   m/s", ["hover", "near", "far", "high", "low"], "wind_m_s"),
        ("Leaf tip   mm", ["hover", "stiff", "weak", "strong"], "tip_mm"),
        ("Fruit swing   deg", ["hover", "near", "far", "ambient"], "fruit_deg"),
        ("Transit   mm", ["slow", "fast", "still"], "tip_mm"),
    )
    ink, grid = (64, 49, 36), (229, 227, 217)
    colors = [(104, 116, 15), (77, 70, 208), (199, 98, 52), (176, 74, 159), (31, 157, 235)]
    image = np.full((1060, 1460, 3), 255, np.uint8)

    def label(x, y, text, color=ink, size=0.6):
        cv2.putText(image, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, color, 1, cv2.LINE_AA)

    for row, (title, kinds, key) in enumerate(plots):
        base = 235 + row * 260
        label(96, base - 192, title, size=0.8)
        values = np.array([curves[k][:, COLUMNS.index(key)] for k in kinds])
        top = max(1, math.ceil(values.max()))
        for j in range(5):
            y = base - 42 * j
            cv2.line(image, (96, y), (1376, y), grid)
            label(15, y + 6, f"{j * top / 4:g}")
        for j in range(DURATION + 1):
            x = 96 + 160 * j
            cv2.line(image, (x, base), (x, base - 168), grid)
            if row == len(plots) - 1:
                label(x - 6, base + 25, f"{j}s")
        for j, (kind, y) in enumerate(zip(kinds, values)):
            xy = np.column_stack((96 + curves[kind][:, 0] * 160, base - y * (168 / top)))
            cv2.polylines(image, [np.rint(xy).astype(np.int32)], False, colors[j], 2, cv2.LINE_AA)
            label(598 + 155 * j, base - 195, kind, colors[j])
    if not cv2.imwrite(str(path), image):
        raise OSError(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--scene", default="strawberry_fuyang")
    parser.add_argument("--rig", action="store_true", help="使用导出 GLB 的全部真实绑定点和最近的四叶一果")
    args = parser.parse_args()
    world = load_scene(args.scene)["world"]
    organs, selected = stations(world, args.rig)
    args.output.mkdir(parents=True, exist_ok=False)
    manifest = {
        "scene": args.scene, "rig": args.rig, "crop": world["crop"], "hz": HZ, "duration_s": DURATION,
        "defaults": asdict(Physics(**world.get("dynamics", {}))), "count": len(organs), "stations": selected,
        "probes": [[k, list(root), list(tip), list(n), area] for k, root, tip, n, area in (organs[i] for i in selected)],
        "cases": CASES,
    }
    if args.rig:
        manifest["glb_sha256"] = hashlib.sha256(Path(world["asset"]).read_bytes()).hexdigest()
    (args.output / "setup.yaml").write_text(yaml.safe_dump(json.loads(json.dumps(manifest)), sort_keys=False))
    curves, results = {}, {}
    for name, options in CASES.items():
        data = curves[name] = experiment(world, organs, selected, options)
        if not np.isfinite(data).all():
            raise FloatingPointError(name)
        with (args.output / f"{name}.csv").open("w", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(COLUMNS)
            writer.writerows(data)
        results[name] = summary(data, name in ("ambient", "fans"))
    (args.output / "summary.json").write_text(json.dumps(results, indent=2, allow_nan=False))
    plot(args.output / "curves.png", curves)
    print(f"{len(CASES)} 组，{len(organs)} 个器官，{args.output}")


if __name__ == "__main__":
    main()
