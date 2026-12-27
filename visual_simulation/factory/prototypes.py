"""Assemble a native hall from the project's original indexed factory meshes.
Each repeated assembly keeps local ENU vertices, UVs, normals and joint weights.
Physical bounds, organ locations and the glTF share exactly the same fit.
"""

import json
import math
import struct
from pathlib import Path

import numpy as np

from . import fixed_boxes, glb_header, signature
from .rig import SURFACES, Rig

CROWNS = 8  # The archived two-metre growth templates each contain eight plants.
BAYS = 16  # Structural drawings in the original 32 m GLBs use two-metre bays.


def _gltf(p):
    return (p[..., [0, 2, 1]] * [1, 1, -1]).astype("<f4")


def _subset(v, f, mask):
    """Compact all complete triangles selected by a face mask."""
    used, dense = np.unique(f[mask], return_inverse=True)
    return v[used], dense.astype("<u4").reshape(-1, 3)


def _repeat_bays(v, f, bays, mesh_version):
    """Retain single long tray members and repeat clips, lamps and hoses per bay."""
    if bays == BAYS:
        return v, f
    x = v[f, 0]
    width = np.ptp(x, axis=1)
    long = width > 2.001
    if mesh_version >= 2:
        # Blender cuts continuous longitudinal faces for UV tiling, independently
        # of the bay pitch. Include each such strip and both end caps just once.
        ends = (np.abs(x) >= BAYS - 1e-5).any(axis=1)
        long |= ends
        for span in np.unique(width[ends & (width > 1e-5)]):
            long |= np.isclose(width, span, rtol=0, atol=1e-5)
    local = np.clip(((x.mean(axis=1) + BAYS) * .5).astype(int), 0, BAYS - 1)
    points, faces = [], []
    offset = 0
    for i in range(-1, bays):
        # Keep the two physical end caps and tile only the interior units.
        source = 0 if i == 0 else BAYS - 1 if i == bays - 1 else (i - 1) % (BAYS - 2) + 1
        block, ix = _subset(v, f, long if i < 0 else ~long & (local == source))
        if i < 0:
            block[:, 0] *= bays / BAYS
        else:
            block[:, 0] += 2 * (i - source) + BAYS - bays
        points.append(block)
        faces.append(ix + offset)
        offset += len(block)
    return np.vstack(points), np.vstack(faces)


def _repeat_tiers(v, f, kind, tier):
    """Keep the frame, feet and end caps. Install one fan or gusset set per tier."""
    lip, pitch, levels = tier
    if tier == (.235, .5, 6):
        return v, f
    # Local datums in grow.blower and grow.post. The source is 3.20 m high.
    source = v[:, 2] + 1.6
    top = lip + levels * pitch - .035
    z = source[f]
    low = .15 if kind == "blower" else .08
    middle = z.mean(axis=1)
    stations = (np.ptp(z, axis=1) < .50) & (middle > low) & (middle < low + 3)
    frame, faces = _subset(v, f, ~stations)
    frame[:, 2] = np.interp(frame[:, 2] + 1.6, [0, .12, 3.15, 3.20], [0, .12, top - .05, top])
    template, ix = _subset(v, f, stations & (middle < low + .5))
    template[:, 2] += 1.6 + lip - .235
    points, triangles = [frame], [faces]
    for i in range(levels):
        block = template.copy()
        block[:, 2] += i * pitch
        points.append(block)
        triangles.append(ix + len(frame) + i * len(block))
    return np.vstack(points), np.vstack(triangles)


def _partial_bed(v, f, organs, count):
    """Trim a final patch at complete crown boundaries, keeping the low fruit anchor."""
    if count == CROWNS:
        return v, f, organs
    # plants._fit preserves station order. Split at the largest seven gaps
    # between consecutive roots, ignoring branches on the same crown.
    gaps = np.diff([o[1][0] for o in organs])
    stations = np.r_[0, np.sort(np.argsort(gaps)[-(CROWNS - 1):]) + 1, len(organs)]
    anchor = int(v[v[:, 2].argmin(), 8])
    first = min(CROWNS - count, np.searchsorted(stations, anchor, side="right") - 1)
    lo, hi = stations[first], stations[first + count]
    ids = v[:, 8]
    subset, faces = _subset(v, f, ((ids >= lo) & (ids < hi))[f].all(axis=1))
    subset[:, 8] -= lo
    return subset, faces, organs[lo:hi]


def _fit(v, organs, size):
    """Apply one transform to mesh, root, rest tip, projected area and normal."""
    xyz = v[:, :3]
    lo, hi = xyz.min(axis=0), xyz.max(axis=0)
    center = (hi + lo) * .5
    scale = np.asarray(size) / (hi - lo)
    xyz[:] = (xyz - center) * scale
    normal = v[:, 3:6]
    normal /= scale
    normal /= np.linalg.norm(normal, axis=1, keepdims=True)
    fitted = []
    for kind, root, tip, n, area in organs:
        n = np.array(n) / scale
        length = np.linalg.norm(n)
        fitted.append((kind, ((root - center) * scale).tolist(), ((tip - center) * scale).tolist(),
                       (n / length).tolist(), float(area * length * scale.prod())))
    return fitted


def _roof(v, f, box, layout):
    """Keep the original room fit. Repeat complete twin-strip fixtures at FarmSitePlan stations."""
    from ..layout import aisle_specs

    # Each pair has two downward quads. Include the backing, three cooling
    # fins and both end clips from grow._strip, without the nearby HVAC ducts.
    lamp = v[:, 13] == SURFACES.index("Lamp")
    banks = v[lamp & (v[:, 5] < -.98), :3].reshape(-1, 8, 3)
    if not len(banks):
        raise ValueError("原生屋顶模板缺少双灯带")
    sample = np.abs(banks[:, :, 0].mean(axis=1)).argmin()
    old = np.zeros(len(f), bool)
    for i, bank in enumerate(banks):
        low = bank.min(axis=0) - [.016, .009, .001]
        high = bank.max(axis=0) + [.016, .009, .035]
        inside = ((v[:, :3] >= low) & (v[:, :3] <= high)).all(axis=1)[f]
        selected = inside.all(axis=1)
        if (inside.any(axis=1) != selected).any():
            raise ValueError("原生屋顶灯具含跨界三角面")
        old |= selected
        if i == sample:
            unit, indices = _subset(v, f, selected)

    # The original lights define none of the six outer planes of this mesh.
    # Only the shell and HVAC use the room scale. All strip faces are axial.
    shell, faces = _subset(v, f, ~old)
    _fit(shell, [], box["size"])
    length = box["size"][0]
    count = max(1, math.floor(length / 3 + .5))  # Positive UE RoundToInt.
    pitch = length / count
    bottom = banks[sample, :, :2].astype(float)
    scale = [1.22 * pitch / 3, .060] / np.ptp(bottom, axis=0)
    unit[:, :2] = (unit[:, :2] - bottom.mean(axis=0)) * scale
    points, triangles = [shell], [faces]
    offset = len(shell)
    for aisle in aisle_specs(layout):
        y = aisle["center_y_m"] + .15 - box["center"][1]
        for j in range(count):
            x = (j + .75) * pitch - length / 2
            block = unit.copy()
            block[:, :2] += [x, y]
            points.append(block)
            triangles.append(indices + offset)
            offset += len(unit)
    return np.vstack(points), np.vstack(triangles)


class _Writer:
    """Write the same embedded, translation-only glTF subset as the offline Blender export."""

    def __init__(self, source, rig):
        self.doc = glb_header(source)
        self.sources = self.doc["meshes"]
        self.doc.update(nodes=[], meshes=[], accessors=[], bufferViews=[])
        self.material = {SURFACES.index(m["name"].split(".")[0]): i for i, m in enumerate(self.doc["materials"])}
        self.bin = bytearray()
        self.doc["images"][0]["bufferView"] = self._view(rig.atlas)

    def _view(self, data):
        info = {"buffer": 0, "byteOffset": len(self.bin), "byteLength": len(data)}
        self.bin.extend(data)
        self.bin.extend(b"\x00" * (-len(self.bin) % 4))
        self.doc["bufferViews"].append(info)
        return len(self.doc["bufferViews"]) - 1

    def _array(self, values, position=False):
        n = values.shape[1] if values.ndim == 2 else 1
        item = {"bufferView": self._view(values.tobytes()), "count": len(values),
                    "componentType": 5126 if values.dtype.kind == "f" else 5125,
                    "type": "SCALAR" if n == 1 else f"VEC{n}"}
        if position:
            item.update(min=values.min(axis=0).tolist(), max=values.max(axis=0).tolist())
        self.doc["accessors"].append(item)
        return len(self.doc["accessors"]) - 1

    def mesh(self, name, v, f, organs):
        """Keep distinct material primitives, indexing UV1 by the local joint number."""
        mesh = {"name": name, "primitives": []}
        if organs:
            mesh["extras"] = {"organs": json.dumps(organs, separators=(",", ":"), allow_nan=False)}
        slots = v[f[:, 0], 13].astype(int)
        for slot in np.unique(slots):
            block, ix = _subset(v, f, slots == slot)
            attrs = {"POSITION": self._array(_gltf(block[:, :3]), True),
                         "NORMAL": self._array(_gltf(block[:, 3:6])),
                         "TEXCOORD_0": self._array(block[:, 6:8])}
            if organs:
                attrs["TEXCOORD_1"] = self._array(block[:, 8:10])
            mesh["primitives"].append({"attributes": attrs, "indices": self._array(ix.ravel()),
                                           "material": self.material[slot]})
        self.doc["meshes"].append(mesh)
        return len(self.doc["meshes"]) - 1

    def write(self, world, path):
        self.doc["scenes"][0].update(nodes=list(range(len(self.doc["nodes"]))),
                                     extras={"layout": signature(world, "hall")})
        self.doc["buffers"] = [{"byteLength": len(self.bin)}]
        header = json.dumps(self.doc, separators=(",", ":"), allow_nan=False).encode()
        header += b" " * (-len(header) % 4)
        with Path(path).open("wb") as stream:
            stream.write(struct.pack("<4sIII4s", b"glTF", 2, 28 + len(header) + len(self.bin), len(header), b"JSON"))
            stream.write(header)
            stream.write(struct.pack("<I4s", len(self.bin), b"BIN\0"))
            stream.write(self.bin)


def build_hall(world, source, output):
    """Bind each shared prototype once. Native node order is also the global ID order."""
    from ..scene import load_scene

    rig = Rig(source)
    glb = _Writer(source, rig)
    layout = world["layout"]
    version = world["crop"].get("mesh_version", 1)  # Keep the original v1 cache key when the field was absent.
    tiers = {r["id"]: (r["first_lip_m"], r["pitch_m"], r["levels"]) for r in layout["racks"]}
    source_world = load_scene("strawberry_" + layout["farm"])["world"]
    parts = {p.name: p.mesh for p in rig.parts}
    patches = {}
    for box in source_world["boxes"]:
        if box["kind"] == "foliage":
            side = -1 if box["center"][1] > 0 else 1
            patches.setdefault((side, box["variant"]), parts[box["id"]])

    def template(box):
        kind = box["kind"]
        if kind == "foliage":
            return patches[box["normal_y"], box["variant"]]
        if kind in ("wall", "ceiling"):
            return parts.get(box["id"], parts["west"])
        side = "south" if box.get("normal_y", -1) == 1 else "north"
        return parts[{"blower": "fans-north", "rail": "rail-north", "return": "cap--1",
                      "post": f"post-{side}-0", "trough": f"bed-{side}-0", "light": f"lights-{side}"}[kind]]

    cache = {}
    for box in fixed_boxes(world):
        idx = template(box)
        species = box.get("species")
        tier = tiers.get(box.get("rack_id")) if box["kind"] in ("blower", "post") else None
        key = idx, tuple(box["size"]), box.get("bays"), box.get("plants"), species, tier
        if key not in cache:
            v, ix = rig.meshes[idx]
            v, f = v.copy(), ix.reshape(-1, 3)
            organs = []
            if species == "strawberry":
                organs = json.loads(glb.sources[idx]["extras"]["organs"])
                v, f, organs = _partial_bed(v, f, organs, box["plants"])
            elif species:
                from .nursery import nursery

                v, f, organs = nursery(box, layout["seed"])
            elif box["kind"] in ("trough", "light"):
                v, f = _repeat_bays(v, f, box["bays"], version)
            elif version >= 2 and tier is not None:
                v, f = _repeat_tiers(v, f, box["kind"], tier)
            if version >= 3 and box["kind"] == "ceiling":
                v, f = _roof(v, f, box, layout)
            else:
                organs = _fit(v, organs, box["size"])
            if not layout["lights"]:
                v[v[:, 13] == 2, 13] = 0
            cache[key] = glb.mesh(box["id"], v, f, organs)
        point = np.subtract(box["center"], world["origin"])
        glb.doc["nodes"].append({"name": box["id"], "mesh": cache[key], "translation": _gltf(point).tolist()})
    glb.write(world, output)
