"""Compose optical poses and per-instance exposures from a frozen camera assembly.

World axes are ENU, body axes FLU and camera axes right/down/forward.
Only the UE boundary converts handedness and units.
"""

import argparse
import json
import math
from copy import deepcopy
from pathlib import Path

import numpy as np

from .camera import camera_transform
from .cameras.exposure import ExposureClock, delivery, optical_rate, readout
from .cameras.schema import cameras, editable_rig, load_rig, save_rig, select, transform

__all__ = ["CameraRig", "ExposureClock", "cameras", "delivery", "editable_rig", "load_rig", "readout", "save_rig"]


def _rpy(matrix):
    """Decompose the FLU rotation for recorded joint telemetry, in radians."""
    return [math.atan2(matrix[2, 1], matrix[2, 2]), math.atan2(-matrix[2, 0], math.hypot(*matrix[2, 1:3])),
            math.atan2(matrix[1, 0], matrix[0, 0])]


def _angles(joint, base, command, current, dt):
    """Limit body-axis compensation and setpoints independently for each gimbal."""
    target = np.asarray(command, dtype=float)
    if target.shape != (2,) or not np.isfinite(target).all():
        raise ValueError("云台指令需为 [roll, pitch] 弧度")
    limits = joint["limits_rad"]
    low, high = (limits[0][0], limits[1][0]), (limits[0][1], limits[1][1])
    if joint["mode"] == "stabilized":
        # Apply the original leveller gain after clipping the sensed tilt.
        target = target + joint["stabilization"] * np.clip(np.negative(_rpy(base)[:2]), low, high)
    target = np.clip(target, low, high)
    if current is None:
        return target
    if dt == 0:
        return current
    change = target - current
    if joint["response_s"]:
        change *= -math.expm1(-dt / joint["response_s"])
    if joint["max_rate_rad_s"]:
        bound = joint["max_rate_rad_s"] * dt
        change = np.clip(change, -bound, bound)
    return current + change


class CameraRig:
    """A detached flight snapshot. A joint is solved once, even with multiple children."""

    def __init__(self, rig="04", sensors="all"):
        self._rig = load_rig(rig)
        self.rig_hash = self._rig["rig_hash"]
        self._cameras = select(self._rig, sensors)
        self._lenses = {key: (c["mount_id"], np.array(c["T_mount_camera"], float))
                        for key, c in self._cameras.items()}
        self._rolling = [name for name, c in self._cameras.items() if c["effects"]["rolling_shutter_s"]]
        self._mounts = {}
        active = {mount for mount, _ in self._lenses.values()}
        for row in reversed(self._rig["mounts"]):
            if row["mount_id"] in active:
                active.add(row["parent_id"])
        self._external = active.intersection(self._rig.get("scene_parents", []))
        for row in self._rig["mounts"]:
            if row["mount_id"] in active:
                offset = np.asarray(row["T_parent_mount"], float) @ row.get("T_install_error", np.eye(4))
                self._mounts[row["mount_id"]] = (row["parent_id"], offset, row.get("joint"))
        self._joints = {row["mount_id"] for row in self._rig["mounts"] if "joint" in row}
        self.reset()

    @property
    def snapshot(self):
        """A writable copy for persistence, isolated from the runtime kinematics."""
        return deepcopy(self._rig)

    @property
    def cameras(self):
        """Return detached settings to a consumer at startup, never the live snapshot."""
        return deepcopy(self._cameras)

    def reset(self):
        self._last = None
        self._angles = {}
        self._commands = {}
        self._history = {}
        self.gimbals = {}
        self.unavailable = {}
        self.rates = {}

    def checkpoint(self):
        """Save joint history beside a physics checkpoint before seeking a replay."""
        return (self.rig_hash, set(self._lenses), self._last, deepcopy(self._angles),
                deepcopy(self._commands), deepcopy(self.gimbals), self.unavailable.copy(),
                deepcopy(self._history), deepcopy(self.rates))

    def restore(self, checkpoint):
        """Restore only a checkpoint from this assembly and selection."""
        digest, selection, last, angles, commands, gimbals, unavailable, history, rates = checkpoint
        if digest != self.rig_hash or selection != self._lenses.keys():
            raise ValueError("云台检查点与当前装配或选择不符")
        self._last, self._angles, self.gimbals = last, deepcopy(angles), deepcopy(gimbals)
        self._commands = deepcopy(commands)
        self.unavailable = unavailable.copy()
        self._history, self.rates = deepcopy(history), deepcopy(rates)

    def poses(self, pose, t=0., commands=None, parents=None, *, allow_missing=False):
        """Return ENU-from-optical transforms. With allow_missing, inspect unavailable by ID."""
        return self._solve(pose, t, commands, parents, allow_missing, advance=True)

    def body_poses(self, gimbals=None):
        """Reconstruct body-from-optical transforms from joint telemetry without integrating.
        Non-body mounts are omitted. Missing samples use the neutral mechanical rotation.
        """
        if gimbals is None:
            gimbals = self.gimbals
        if not isinstance(gimbals, dict):
            raise TypeError("云台实录须按挂载 ID 给出")
        body = {"body": np.eye(4)}
        for name, (parent, offset, joint) in self._mounts.items():
            if parent not in body:
                continue
            base = body[parent] @ offset
            if joint and name in gimbals:
                angles = np.asarray(gimbals[name], dtype=float)
                if angles.shape != (3,) or not np.isfinite(angles).all():
                    raise ValueError(f"云台 {name} 实录需要三个有限的 ZYX 欧拉角 [roll, pitch, yaw]")
                # Telemetry is the actual ZYX orientation, not the controller's two-axis command.
                rotation, _ = camera_transform([0., 0., 0., *angles], body["body"])
                base[:3, :3] = base[:3, :3] @ rotation
            body[name] = base
        return self._optical(body)

    def _optical(self, transforms):
        return {name: transforms[mount] @ optical for name, (mount, optical) in self._lenses.items()
                if mount in transforms}

    def _readout_rates(self, poses, dt, advance):
        """Use consecutive drive samples, even after a camera has had no subscribers."""
        history, rates = {}, {}
        for name in self._rolling:
            if name not in poses:
                continue
            rotation = poses[name][:3, :3]
            if name in self._history:
                last, rate = self._history[name]
                rates[name] = optical_rate(last, rotation, dt) if dt else rate.copy()
            else:
                rates[name] = np.zeros(3)
            if advance:
                history[name] = (rotation.copy(), rates[name].copy())
        if advance:
            self._history = history
        self.rates = rates

    def exposed_poses(self, pose, source_s, drive, parents=None, *, allow_missing=False):
        """Consume every drive tick. An off-tick exposure must not change the next joint state."""
        latest = None
        for row in drive:
            stamp = row.get("source_s", row.get("t"))
            if (stamp is None or stamp > source_s or row.get("pose") is None
                    or not row.get("valid", True)):
                raise ValueError("云台物理源缺少有效位姿、源时间或晚于本次曝光")
            latest = self.poses(row["pose"], stamp, row.get("commands"), row.get("parents", parents),
                                allow_missing=allow_missing)
        if latest is not None and self._last == source_s:
            return latest
        return self._solve(pose, source_s, self._commands, parents, allow_missing, advance=False)

    def _solve(self, pose, t, commands, parents, allow_missing, *, advance):
        """Resolve the mount graph in parent-first order, optionally committing drive history."""
        if not math.isfinite(t) or (self._last is not None and t < self._last):
            raise ValueError("云台时钟非法或倒退，请恢复检查点后按源记录重算")
        commands, parents = commands or {}, parents or {}
        if commands.keys() - self._joints:
            raise ValueError(f"云台指令指向未知挂载 {commands.keys() - self._joints}")
        dt = 0. if self._last is None else t - self._last
        identity = np.eye(4)
        body = identity.copy()
        body[:3, :3], body[:3, 3] = camera_transform(pose, identity)
        world = {"body": body, "world": identity}
        missing = {}
        for name in self._external:
            if name not in parents:
                missing[name] = f"缺少运动父级状态 {name}"
                continue
            try:
                world[name] = transform(parents[name], name)
            except (ValueError, TypeError) as exc:
                missing[name] = f"运动父级状态无效 {name} {exc}"
        if missing and not allow_missing:
            raise ValueError("、".join(missing.values()))
        joints, gimbals, rotations = self._angles.copy(), {}, {}
        for name, (parent, offset, joint) in self._mounts.items():
            if parent in missing:
                missing[name] = missing[parent]
                continue
            base = world[parent] @ offset
            if joint:
                command = commands.get(name, joint.get("home_rad", (0., 0.)))
                joints[name] = _angles(joint, base, command, self._angles.get(name), dt)
                # Symmetric mounts often solve to identical angles. Share only this tick's rotation.
                key = joints[name].tobytes()
                if key not in rotations:
                    # Rx(roll) Ry(pitch) is the inverse of legacy Ry(pitch) Rx(roll).
                    roll, pitch = joints[name]
                    rotation = camera_transform([0, 0, 0, -roll, -pitch, 0], identity)[0].T
                    rotations[key] = rotation, _rpy(rotation)
                rotation, telemetry = rotations[key]
                base[:3, :3] = base[:3, :3] @ rotation
                gimbals[name] = telemetry.copy()
            world[name] = base
        poses = self._optical(world)
        if self._rolling:
            self._readout_rates(poses, dt, advance)
        if advance:
            self._last, self._angles = t, joints
            self._commands = deepcopy(commands) if commands else {}
        self.gimbals = gimbals
        self.unavailable = {k: missing[m] for k, (m, _) in self._lenses.items() if m in missing}
        return poses


def main():
    """Validate or freeze a portable camera rig without starting UE, ROS or SITL."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("rig", nargs="?", default="04", help="01、03、04、04-ue、04-fixed 或 camera_rig.json 路径")
    parser.add_argument("--save", type=Path, help="另存带 resolved 与 rig_hash 的冻结配置")
    parser.add_argument("--sensors", default="all", help="all 或逗号分隔的相机 ID")
    parser.add_argument("--examples", type=Path, help="在新目录生成全部预设、错误样例、投影对照和 10 秒曝光表")
    args = parser.parse_args()
    try:
        rig = load_rig(args.rig)
        selected = select(rig, args.sensors)
        if args.save:
            save_rig(rig, args.save)
        summary = {"rig_id": rig["rig_id"], "rig_hash": rig["rig_hash"],
                   "cameras": {k: [v["width"], v["height"], v["fps"]] for k, v in selected.items()},
                   "exposure_us": {k: v["exposure_us"] for k, v in selected.items()}}
        if args.examples:
            from .cameras.examples import generate_examples

            summary["examples"] = generate_examples(args.examples)
        print(json.dumps(summary, ensure_ascii=False))
    except (OSError, ValueError, TypeError, KeyError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
