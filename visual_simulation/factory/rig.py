"""Shared plant binding and causal playback for the GPU cameras and the observer.

Vertices are stored once per prototype. Each instance has a separate offset
into a compact table of ENU tip displacement (m) and twist (rad).
"""

import json
from bisect import bisect_right
from dataclasses import dataclass
from operator import itemgetter

import numpy as np

from . import mesh_buffers

LUT_WIDTH = 256  # RGBA32F texels per row, also used in both vertex shaders.
SURFACES = ("Paint", "Alloy", "Lamp", "Canopy", "Berry")
CACHE_BYTES = 128 << 20  # Limit reverse-seek checkpoints on a complete factory mission.


def brackets(world):
    """Extend the backs of the removable inspection plates to the tray rail."""
    crop = world["crop"]
    racks = {r["id"]: r for r in world.get("layout", {}).get("racks", [])}
    for plate in world.get("targets", []):
        x, y, z = plate["center"]
        if racks:
            row = racks[plate["rack_id"]]
            sign = plate["normal_y"]
            support = row["y"] + sign * (row["depth_m"] / 2 - 0.08)
            shelf = row["first_lip_m"] + (plate["level"] - 1) * row["pitch_m"] - 0.055
            yield [x, y - sign * 0.006, (shelf + z) * 0.5], [0.011, 0.007, abs(z - shelf) + 0.006]
            yield [x, (support + y) * 0.5, shelf], [0.011, abs(support - y), 0.006]
            continue
        support = crop["aisle_width_m"] / 2 + 0.08
        lip = crop["first_lip_m"]
        shelf = lip + round((z - lip) / crop["pitch_m"]) * crop["pitch_m"] - 0.055
        if 0 < y < support:
            yield [x, y + 0.006, (shelf + z) * 0.5], [0.011, 0.007, abs(z - shelf) + 0.006]
            yield [x, (support + y) * 0.5, shelf], [0.011, support - y, 0.006]


def suspension(pose, world):
    """A limited two-axis leveller. Preserve the FLU optical centre and heading."""
    from ..camera import camera_transform

    r, p = np.clip(pose[3:5], -np.pi / 6, np.pi / 6)
    gain = world.get("stabilization", 0.9)
    axes = camera_transform([0, 0, 0, r * gain, p * gain, 0], np.eye(4))[0]
    return axes.T


def enu(points):
    return np.asarray(points, dtype="f4")[..., [0, 2, 1]] * np.float32([1, -1, 1])


@dataclass
class Part:
    name: str
    mesh: int
    center: np.ndarray
    begin: int
    count: int


class Rig:
    """Decode one textured GLB, retaining local pivots and shared indexed geometry."""

    def __init__(self, path, origin=(0, 0, 0)):
        meta, view, read = mesh_buffers(path)
        if len(meta["images"]) != 1:
            raise ValueError("动态工厂需要单一嵌入图集")
        self.atlas = bytes(view(meta["images"][0]["bufferView"]))
        self.parts, self.organs, self.meshes = [], [], []
        bindings = []
        for mesh in meta["meshes"]:
            organs = json.loads(mesh.get("extras", {}).get("organs", "[]"))
            bindings.append(organs)
            chunks, faces, offset = [], [], 0
            for primitive in mesh["primitives"]:
                attrs = primitive["attributes"]
                material = meta["materials"][primitive["material"]]
                surface = SURFACES.index(material["name"].split(".")[0])
                xyz = enu(read(attrs["POSITION"]))
                normal = enu(read(attrs["NORMAL"]))
                vertices = np.zeros((len(xyz), 14), dtype="f4")
                vertices[:, :3], vertices[:, 3:6] = xyz, normal
                vertices[:, 6:8] = read(attrs["TEXCOORD_0"])
                vertices[:, 13] = surface
                if organs:
                    joint, weight = read(attrs["TEXCOORD_1"]).T
                    idx = joint.astype(int)
                    if (
                        not np.all(idx == joint)
                        or idx.min() < 0
                        or idx.max() >= len(organs)
                        or not np.all((weight >= 0) & (weight <= 1))
                    ):
                        raise ValueError("植株绑定序号或权重越界")
                    vertices[:, 8:10] = np.column_stack((joint, weight))
                    roots = np.float32([o[1] for o in organs])
                    axis = np.float32([o[2] for o in organs]) - roots
                    axis /= np.maximum(np.linalg.norm(axis, axis=1, keepdims=True), 1e-8)
                    # First-order torsion about the petiole, evaluated in the rest pose.
                    vertices[:, 10:13] = np.cross(axis[idx], xyz - roots[idx])
                indices = read(primitive["indices"]).ravel().astype("u4")
                if indices.max() >= len(xyz) or primitive.get("mode", 4) != 4:
                    raise ValueError("GLB 三角形索引无效")
                faces.append(indices + offset)
                chunks.append(vertices)
                offset += len(vertices)
            self.meshes.append((np.vstack(chunks), np.concatenate(faces)))
        for node in meta["nodes"]:
            if node.keys() & {"rotation", "scale", "matrix", "children"}:
                raise ValueError("GLB 绑定只允许平移")
            center = enu(node.get("translation", (0, 0, 0))) + np.float32(origin)
            idx = node["mesh"]
            self.parts.append(Part(node["name"], idx, center, len(self.organs), len(bindings[idx])))
            for kind, root, tip, normal, area in bindings[idx]:
                self.organs.append((kind, np.add(root, center), np.add(tip, center), normal, area))

    def deformed(self, part, motion):
        """CPU reference for ray and contact checks. Same weights as both shaders."""
        v, faces = self.meshes[part.mesh]
        xyz = v[:, :3] + part.center
        if part.count:
            change = motion[v[:, 8].astype(int) + part.begin]
            xyz += v[:, 9:10] * (change[:, :3] + v[:, 10:13] * change[:, 3:4])
        return xyz, faces.reshape(-1, 3)


class Motion:
    """Advance by FDM input, never by render interval. Cache sparse states for seeking."""

    def __init__(self, world, rig, *, camera_rig=None):
        from .dynamics import Dynamics

        self.camera_rig = camera_rig
        self.plants = Dynamics(world, rig.organs, rig.parts)
        self.buffer = np.zeros(((len(rig.organs) + LUT_WIDTH - 1) // LUT_WIDTH * LUT_WIDTH, 4), "f4")
        self._ids = np.empty(len(rig.organs), np.int32)
        self.active_indices = self._ids[:0]
        self._sparse = None
        self._peak = np.zeros(1, "f4")
        self._packed = None
        self.clock = 0.0
        self.rows = None
        self.cache = {0: (self.plants.checkpoint(), self.clock, self._camera_state())}
        self._stride, self._bytes = 300, 0
        self.index = 0

    def pack(self, *, sparse=False):
        """Only clear the dense EGL table when its pixels are actually requested."""
        if sparse and self._sparse is None:
            self._sparse = np.empty((len(self._ids), 5), "f4")
        target = self._sparse if sparse else self.buffer
        if self._packed is not target:
            count = self.plants.pack(target, self._ids, self._peak, sparse=sparse)
            self.active_indices = self._ids[:count]
            self._packed = target
        return target[:len(self.active_indices)] if sparse else target

    def advance(self, row):
        self._packed = None
        self.clock = row.get("source_s", row["t"])
        if not row.get("valid", True) or row.get("pose") is None:
            self.plants.reset()
            if self.camera_rig:
                self.camera_rig.reset()
            return
        if self.camera_rig:
            previous = self.plants.t
            if previous is not None and not 0 <= self.clock - previous <= self.plants.params.reset_gap_s:
                self.camera_rig.reset()
            self.camera_rig.poses(row["pose"], self.clock, row.get("commands"), row.get("parents"),
                                  allow_missing=True)
        self.plants.advance(
            self.clock, row["pose"], rpm=row.get("rpm"), outputs=row.get("outputs"), armed=row.get("armed")
        )

    def _camera_state(self):
        return self.camera_rig.checkpoint() if self.camera_rig else None

    def seek(self, rows, t):
        """Replay recorded source samples even when the display skipped frames."""
        end = bisect_right(rows, t, key=itemgetter("t"))
        if rows is not self.rows:
            self.cache = {0: self.cache[0]}
            self._stride, self._bytes = 300, 0
            self.rows, self.index = rows, -1
        if self.index == end:
            return
        start = max(i for i in self.cache if i <= end)
        if self.index > end or self.index < start:
            state, self.clock, camera = self.cache[start]
            self.plants.restore(state)
            if self.camera_rig:
                self.camera_rig.restore(camera)
            self._packed = None
            self.index = start
        while self.index < end:
            self.advance(rows[self.index])
            self.index += 1
            if self.index % self._stride == 0 and self.index not in self.cache:
                snapshot = self.plants.checkpoint()
                self.cache[self.index] = snapshot, self.clock, self._camera_state()
                self._bytes += self._size(snapshot)
                # Keep coverage of the whole mission. Only checkpoint spacing
                # changes, every seek still integrates every intervening row.
                while self._bytes > CACHE_BYTES:
                    self._stride *= 2
                    for i in list(self.cache):
                        if i % self._stride:
                            self._bytes -= self._size(self.cache.pop(i)[0])

    @staticmethod
    def _size(snapshot):
        return sum(x.nbytes for x in snapshot if isinstance(x, np.ndarray))

    def diagnostics(self):
        p = self.plants
        if self._packed is None:
            self.pack()
        return {
            "motor_source": p.source,
            "rpm": np.asarray(p.rpm).tolist(),
            "phase_rad": np.asarray(p.phase).tolist(),
            "plant_source_s": self.clock,
            "max_bend_m": float(self._peak[0]),
        }
