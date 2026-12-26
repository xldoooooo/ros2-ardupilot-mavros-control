"""Fixed-pose optical, ray, registered cloud and clearance checks for an exported aisle."""

import argparse
import math
import os
from pathlib import Path

import cv2
import numpy as np

from ..camera import camera_transform
from ..egl import Factory
from ..recording import sha256, write_json
from ..scanner import scan
from .contact import Survey


def demonstration(world, t):
    """Synthetic drive in seconds. Ramp up, hover, cross an instrumented plant and stop."""
    cfg = world["crop"]
    x = cfg["start_x_m"] + 3.75 * cfg["length_m"] / cfg["bays"]
    z = cfg["first_lip_m"] + min(cfg["levels"] - 1, 2) * cfg["pitch_m"]
    start, travel, y, dz = x - 0.16, 2.8, 0.083, 0.40
    if world.get("layout"):
        from ..layout import aisle_specs

        lane = aisle_specs(world["layout"])[0]
        length = lane["end_x_m"] - lane["start_x_m"]
        travel = min(travel, length * .75)
        start = min(start, lane["start_x_m"] + (length - travel) / 2)
        y = lane["center_y_m"]
        dz = min(dz, cfg["pitch_m"] * .70)
    # Zero slope at both ends of a 2.8 m pass. No lateral step when the motors stop.
    u = np.clip((t - 4.0) / 2.6, 0, 1)
    pos = start + travel * u * u * (3 - 2 * u)
    amplitude = 0.5 - 0.5 * math.cos(math.pi * max(0.0, min(1.0, (t - 0.5) / 1.4, (8 - t) / 1.1)))
    rpm = world.get("dynamics", {}).get("hover_rpm", 6000)
    pose = [float(pos), y, z + dz, 0.0, float(0.035 * math.sin(2 * math.pi * u)), 0.0]
    return {"t": t, "pose": pose, "rpm": [amplitude * rpm * f for f in (1.002, 0.993, 1.007, 0.998)]}


def _cloud(survey, pose, data, t, mount, ray):
    """Synthetic probe at the optical centre. Estimate is offset by 12 cm for registration."""
    estimate = np.asarray(pose, dtype=float).copy()
    estimate[0] += 0.12
    body, _ = camera_transform(pose, np.eye(4))
    probe = {"offset": mount[:3, 3], "rpy_deg": [0, 0, 0], "range_m": 5.0, "noise_m": 0.0}
    cloud = scan(pose, estimate, (ray @ body)[None], survey.boxes(t, data), probe, np.random.default_rng(42))
    return cloud.tolist()


def check(scene, destination):
    """Compare actual pixels. No debug drawing or observer mesh reaches either exposure."""
    if os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY"):
        raise ValueError("独立 EGL 核验请移除 DISPLAY 与 WAYLAND_DISPLAY")
    destination.mkdir(parents=True, exist_ok=False)
    camera = Factory(scene)
    rig, motion, world = camera.rig, camera.motion, camera.world
    probe = demonstration(world, 0)
    pose = probe["pose"]
    survey = Survey(world, rig)
    result = {
        "scene": scene,
        "pose": pose,
        "crop": world["crop"],
        "renderer": camera.renderer,
        "asset": sha256(world["asset"]),
        "count": len(rig.organs),
    }
    frames, buffers = {}, {}
    previous = -1
    for name, tick in (("still", 0), ("hover", 192), ("recovered", 660)):
        for i in range(previous + 1, tick + 1):
            motion.advance(demonstration(world, i / 60))
        previous = tick
        # The rig moves past the instrumented point. Keep both probes fixed as it leaves.
        data = buffers[name] = motion.pack().copy()
        row = result[name] = dict(motion.diagnostics(), **survey.clearance(pose, data, tick / 60))
        for lens in ("down", "gimbal"):
            camera.inputs = []
            image = frames[name, lens] = camera.capture(lens, pose, tick / 60)[0]
            if not cv2.imwrite(str(destination / f"{name}-{lens}.png"), image) or not np.ptp(image):
                raise ValueError("传感器原图无效")
            change = cv2.absdiff(image, frames["still", lens])
            row[lens] = {"pixels": int(np.any(change, axis=2).sum()), "mean_abs": float(change.mean())}
        if name == "hover":
            np.savez_compressed(
                destination / "wind.npz",
                **{
                    "wind_" + p.name: data[p.begin : p.begin + p.count]
                    for p in rig.parts
                    if p.count and data[p.begin : p.begin + p.count].any()
                },
            )
            write_json(destination / "motors.json", {"phase_rad": row["phase_rad"], "rpm": row["rpm"]})
    mount, k, _, _ = camera.optics("gimbal", pose)
    axes, origin = camera_transform(pose, mount)
    delta = cv2.absdiff(frames["still", "gimbal"], frames["hover", "gimbal"]).astype(int).sum(axis=2)
    if not delta.max():
        raise ValueError("同姿态受风后云台像素未变化")
    # Sample a changed edge, recording its exact pixel for independent projection checks.
    y, x = np.unravel_index(delta.argmax(), delta.shape)
    ray = axes @ np.linalg.solve(k, [x, y, 1.0])
    ray /= np.linalg.norm(ray)
    result["probe"] = {"pixel": [int(x), int(y)], "origin": origin.tolist(), "direction": ray.tolist()}
    for name, data in buffers.items():
        result[name]["first"] = survey.ray(origin, ray, data)
        result[name]["cloud_enu_m"] = _cloud(survey, pose, data, result[name]["plant_source_s"], mount, ray)
    write_json(destination / "check.json", result)
    print(destination, result["hover"]["gimbal"], result["still"]["first"], result["hover"]["first"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", default="strawberry_fuyang")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    check(args.scene, args.output)
