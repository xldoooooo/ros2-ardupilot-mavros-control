"""Offline Blender scene construction. Invoke via factory.build, never from a flight node.

All modelling is in ENU/FLU metres. One object per collision proxy allows
checking the exported bounds and cutting away the near side in the observer.
"""

import json
import random
import sys
from math import ceil, cos, pi, sin
from pathlib import Path

import bpy
from mathutils import Vector

AXES = [Vector(v) for v in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
STEEL = {"steel", "metal", "enamel", "safety", "shutter", "pipe", "fan", "camera"}
LIT = {"red", "green", "lamp", "ice", "grow"}
FRUITS = {"ripe", "blush", "greenfruit", "whitefruit"}
GREENS = {"foliar0", "foliar1", "foliar2", "foliar3", "oldleaf", "petal", "stalk", "bud"}


def materials(path):
    """Use standard glTF PBR nodes only. All material textures are embedded."""
    image = bpy.data.images.load(str(path))
    result = []
    surfaces = [("Paint", 0.78, 0.0), ("Alloy", 0.4, 0.35), ("Lamp", 0.25, 0.12)]
    if "ripe" in tiles:
        surfaces.extend([("Canopy", 0.54, 0.0), ("Berry", 0.28, 0.0)])
    for name, roughness, metal in surfaces:
        material = bpy.data.materials.new(name)
        material.use_nodes = True
        nodes = material.node_tree
        shader = nodes.nodes.get("Principled BSDF")
        shader.inputs["Roughness"].default_value = roughness
        shader.inputs["Metallic"].default_value = metal
        texture = nodes.nodes.new("ShaderNodeTexImage")
        texture.image = image
        nodes.links.new(texture.outputs["Color"], shader.inputs["Base Color"])
        if name == "Lamp":
            emission = shader.inputs.get("Emission Color") or shader.inputs["Emission"]
            nodes.links.new(texture.outputs["Color"], emission)
            shader.inputs["Emission Strength"].default_value = 1.0
        result.append(material)
    return result


class Mesh:
    """Batch a complete assembly, optionally carrying flexible plant organs."""

    def __init__(self, name, origin=(0, 0, 0)):
        self.name = name
        self.origin = Vector(origin)
        self.xyz, self.faces, self.uv, self.mats = [], [], [], []
        self.organs, self.weights = [], []

    def bind(self, weights):
        """Attach the last face corners to the current organ before fitting to the bed."""
        if isinstance(weights, (int, float)):
            weights = [weights] * (len(self.xyz) - len(self.weights))
        k = len(self.organs)
        self.weights.extend((k, weight) for weight in weights)

    def quad(self, points, tile, uv=((0, 1), (1, 1), (1, 0), (0, 0))):
        n = len(self.xyz)
        self.xyz.extend(point - self.origin for point in points)
        self.faces.append((n, n + 1, n + 2, n + 3))
        row, col = divmod(tiles[tile], 8)
        # Keep filtering inside the tile, including the first few mip levels.
        self.uv.extend(((col + 0.025 + 0.95 * u) / 8, 1 - (row + 0.025 + 0.95 * v) / 8) for u, v in uv)
        if tile in FRUITS or tile in GREENS:
            self.mats.append(4 if tile in FRUITS else 3)
        else:
            self.mats.append(2 if tile in LIT else int(tile in STEEL))

    def block(self, center, size, tile, *, front=None, top=None, axes=AXES):
        c = Vector(center)
        x, y, z = [axis * (dimension / 2) for axis, dimension in zip(axes, size)]
        for a, b, d, t in (
            (x, z, -y, front),
            (-x, z, y, front),
            (y, z, x, None),
            (-y, z, -x, None),
            (x, y, z, top),
            (x, -y, -z, None),
        ):
            # Atlas wrapping is local to a tile. Split long panel faces in
            # metres to avoid stretching a single sample over the whole hall.
            face = t or tile
            if "ripe" in tiles and face in ("earth", "wall", "tray", "duct", "patina", "metal", "offwhite"):
                pitch = 0.31 if face == "earth" else 1.08
                na, nb = max(1, ceil(a.length * 2 / pitch)), max(1, ceil(b.length * 2 / pitch))
                da, db = a * (2 / na), b * (2 / nb)
                for i in range(na):
                    for j in range(nb):
                        p = c + d - a - b + da * i + db * j
                        self.quad((p, p + da, p + da + db, p + db), face)
            else:
                self.quad((c + d - a - b, c + d + a - b, c + d + a + b, c + d - a + b), face)

    def bar(self, start, end, width, tile, depth=None):
        a, b = Vector(start), Vector(end)
        delta = b - a
        u = delta.normalized()
        v = AXES[2].cross(u).normalized()
        self.block((a + b) / 2, (delta.length, depth or width, width), tile, axes=(u, v, u.cross(v)))

    def tube(self, start, end, radius, tile, count=10):
        a, b = Vector(start), Vector(end)
        n = (b - a).normalized()
        u = n.orthogonal().normalized()
        v = n.cross(u)
        ring = [(u * cos(i * 2 * pi / count) + v * sin(i * 2 * pi / count)) * radius for i in range(count)]
        for i, p in enumerate(ring):
            q = ring[(i + 1) % count]
            if "ripe" in tiles and (b - a).length > 1:
                nsteps = ceil((b - a).length)
                s, t = i / count, (i + 1) / count
                for j in range(nsteps):
                    start, end = a.lerp(b, j / nsteps), a.lerp(b, (j + 1) / nsteps)
                    self.quad(
                        (start + p, start + q, end + q, end + p), tile, ((0, s), (0, t), (1, t), (1, s))
                    )
            else:
                self.quad((a + p, a + q, b + q, b + p), tile)
        for i in range(0, count, 2):
            p, q, r = ring[i], ring[i + 1], ring[(i + 2) % count]
            self.quad((a, a + r, a + q, a + p), tile)
            self.quad((b, b + p, b + q, b + r), tile)

    def add(self):
        mesh = bpy.data.meshes.new(self.name)
        if self.organs:
            # Weld within a shoot for continuous normals across serrations and fruit seams.
            # Texture seams remain independent because both UV layers are per face corner.
            if len(self.organs) > 128 or len(self.weights) != len(self.xyz):
                raise ValueError(f"Invalid organ count or unbound vertices in {self.name}")
            unique, vertices, faces = {}, [], []
            for face, material in zip(self.faces, self.mats):
                indices = []
                for i in face:
                    key = (tuple(self.xyz[i]), self.weights[i], material)
                    if key not in unique:
                        unique[key] = len(vertices)
                        vertices.append(self.xyz[i])
                    indices.append(unique[key])
                faces.append(indices)
            mesh.from_pydata(vertices, [], faces)
            mesh.polygons.foreach_set("use_smooth", [True] * len(faces))
            mesh["organs"] = json.dumps(self.organs, separators=(",", ":"))
        else:
            mesh.from_pydata(self.xyz, [], self.faces)
        for material in palette:
            mesh.materials.append(material)
        mesh.polygons.foreach_set("material_index", self.mats)
        uv = mesh.uv_layers.new(name="Atlas")
        uv.data.foreach_set("uv", [f for p in self.uv for f in p])
        if self.organs:
            # glTF flips V on export. Readers receive (zero-based organ id, tip weight).
            bind = mesh.uv_layers.new(name="Flex")
            bind.data.foreach_set("uv", [f for k, weight in self.weights for f in (k, 1 - weight)])
            mesh.uv_layers.active_index = 0
        mesh.update()
        obj = bpy.data.objects.new(self.name, mesh)
        bpy.context.scene.collection.objects.link(obj)
        return obj


def load(m, x, y, z, w, d, height, rng):
    """A randomised load on fork pockets, skids and a deck inside a pallet slot."""
    for k in (-1, 0, 1):
        m.block((x + k * w * 0.41, y, z + 0.046), (0.105, d, 0.092), "pallet")
    m.block((x, y, z + 0.108), (w, d, 0.032), "wood")
    z += 0.124
    h = (height - 0.124) * rng.uniform(0.67, 1.0)
    choice = rng.randrange(9)
    if choice < 4:
        m.block((x, y, z + h / 2), (w * 0.96, d * 0.96, h), ("blue", "wrap", "bin", "ply")[choice])
        lid = "wood" if choice == 3 else "band" if choice != 1 else "panel"
        m.block((x, y, z + h), (w * 0.99, d * 0.99, 0.034), lid)
        if choice in (0, 2):
            m.block((x, y, z + h * 0.51), (w * 0.99, d * 0.99, 0.029), lid)
    else:
        n = 3 if choice == 4 else 2
        for i in range(n):
            for j in range(2):
                if j == 1 and rng.random() < 0.12:
                    continue
                center = (x + (i - (n - 1) / 2) * w / n, y, z + (0.5 + j) * h / 2)
                m.block(
                    center,
                    (w * 0.96 / n, d * rng.uniform(0.84, 0.985), h * 0.492),
                    "board",
                    front="carton" + str(rng.randrange(8)),
                    top="wood",
                )


def rack(m, box):
    x, y, z = box["center"]
    w, d, h = box["size"]
    n, rows = box["bays"], box["levels"]
    if n < 1 or rows < 1 or w / n < 1.1 or h / rows < 0.6 or d < 0.45:
        raise ValueError(f"{m.name} requires bay width >= 1.1, tier height >= 0.6 and depth >= 0.45")
    rng = random.Random(m.name)
    start, pitch = x - w / 2 + 0.065, (w - 0.13) / n
    floor, tier = z - h / 2, h / rows
    for i in range(n + 1):
        xx = start + pitch * i
        for side in (-1, 1):
            yy = y + side * (d / 2 - 0.056)
            m.block((xx, yy, z), (0.093, 0.089, h), "enamel", front="post")
            m.block((xx, yy, floor + 0.19), (0.13, 0.112, 0.38), "amber", front="hazard")
            m.block((xx, yy, floor + 0.026), (0.13, 0.112, 0.052), "ink")
        for level in range(rows):
            a, b = y - d / 2 + 0.078, y + d / 2 - 0.078
            zz = floor + level * tier + 0.09
            m.block((xx, y, zz), (0.049, d - 0.13, 0.066), "steel")
            m.bar((xx, a, zz), (xx, b, zz + tier - 0.15), 0.045, "metal")
            if i in (0, n):
                m.bar((xx + 0.012, b, zz), (xx + 0.012, a, zz + tier - 0.15), 0.045, "metal")
    for i in range(n):
        xx = start + (i + 0.5) * pitch
        for side in (-1, 1):
            yy = y + side * (d / 2 - 0.025)
            m.block(
                (xx - 0.32 * pitch, yy, floor + h - 0.18), (0.25, 0.044, 0.28), "metal", front=f"bay{i % 16}"
            )
        for level in range(rows):
            zz = floor + level * tier
            for side in (-1, 1):
                yy = y + side * (d / 2 - 0.053)
                m.block((xx, yy, zz + 0.081), (pitch - 0.044, 0.084, 0.116), "safety")
                m.block((xx + 0.23 * pitch, yy + side * 0.043, zz + 0.081), (0.172, 0.003, 0.065), "label")
            m.block((xx, y, zz + 0.127), (pitch - 0.114, d - 0.196, 0.027), "metal")
            slots = max(1, round(pitch / 1.18))
            for slot in range(slots):
                if rng.random() < 0.064 and level > 0:
                    continue
                width = (pitch - 0.15) / slots
                load(
                    m,
                    xx + (slot - (slots - 1) / 2) * width,
                    y,
                    zz + 0.141,
                    width * 0.955,
                    d - 0.22,
                    tier - 0.21,
                    rng,
                )


def ceiling(m, box):
    x, y, z = box["center"]
    w, d, h = box["size"]
    n = max(1, round(w / 3))
    z0 = z - h / 2
    m.block((x, y, z + h / 2 - 0.035), (w, d, 0.07), "roof")
    for i in range(n + 1):
        a = x + (i / n - 0.5) * (w - 0.17)
        m.block((a, y, z0 + h * 0.74), (0.16, d, 0.28), "steel")
        m.block((a, y, z0 + h * 0.74 - 0.13), (0.17, d, 0.042), "panel")
        if i == n:
            continue
        for side in (-1, 1):
            b = y + side * d * 0.145
            mid = x + ((i + 0.5) / n - 0.5) * w
            m.block((mid, b, z0 + 0.081), (0.78 * w / n, 0.25, 0.08), "metal")
            m.block((mid, b, z0 + 0.022), (0.76 * w / n, 0.211, 0.044), "lamp")
            for dx in (-0.25, 0.25):
                m.block((mid + dx * w / n, b, z), (0.012, 0.012, h - 0.08), "wire")
    for frac, radius, mat in (
        (0.34, 0.14, "metal"),
        (0.30, 0.06, "pipe"),
        (-0.27, 0.10, "steel"),
        (-0.33, 0.065, "pipe"),
        (0.0, 0.042, "pipe"),
    ):
        b = y + d * frac
        m.tube((x - w / 2, b, z0 + 0.36), (x + w / 2, b, z0 + 0.36), radius, mat, 12)
        for i in range(n):
            center = x + ((i + 0.5) / n - 0.5) * w
            m.tube((center - 0.022, b, z0 + 0.36), (center + 0.022, b, z0 + 0.36), radius + 0.017, "wire", 8)


def wall(m, box):
    x, y, z = box["center"]
    w, d, h = box["size"]
    # Face the passage. Local -Y is the decorated face of each wall.
    sign = 1 if (y if w > d else x) > 0 else -1
    front = -AXES[1 if w > d else 0] * sign
    axes = (AXES[2].cross(front), -front, AXES[2])
    length, depth = max(w, d), min(w, d)
    base = Vector((x, y, z - h / 2))

    def panel(u, v, width, height, near, far, tile):
        center = base + axes[0] * u + front * (depth * (0.5 - (near + far) / 2)) + AXES[2] * v
        m.block(center, (width, (far - near) * depth, height), tile, axes=axes)

    panel(0, h / 2, length, h, 0.69, 1.0, "wall")
    panel(0, 0.56, length, 1.12, 0.46, 0.69, "concrete")
    panel(0, 1.17, length, 0.18, 0.40, 0.69, "enamel")
    panel(0, 1.30, length, 0.08, 0.40, 0.69, "amber")
    count = max(1, round(length / 3))
    for i in range(count):
        u = (i + 0.5 - count / 2) * length / count
        panel(u, 0.81 * h, 0.85 * length / count, 0.20 * h, 0.49, 0.65, "steel")
        panel(u, 0.81 * h, 0.83 * length / count, 0.183 * h, 0.33, 0.58, "window")
        panel(u, 0.81 * h, 0.043, 0.19 * h, 0.27, 0.49, "steel")
        panel(u - 0.47 * length / count, h / 2, 0.118, h, 0.0, 0.72, "metal")
    if w < d:
        panel(0, 0.34 * h, 0.421 * length, 0.68 * h, 0.24, 0.71, "ink")
        panel(0, 0.32 * h, 0.389 * length, 0.64 * h, 0.18, 0.34, "shutter")
        panel(0, 0.728 * h, 0.213 * length, 0.123 * h, 0.02, 0.24, "gate")
        for side in (-1, 1):
            panel(side * length * 0.204, 0.319 * h, 0.017 * length, 0.63 * h, 0.0, 0.26, "hazard")
            panel(side * length * 0.25, 0.31 * h, 0.064 * length, 0.104 * h, 0.1, 0.65, "danger")
    else:
        for side in (-1, 1):
            panel(side * length * 0.29, 0.194 * h, 1.12, 0.388 * h, 0.21, 0.73, "steel")
            panel(side * length * 0.29, 0.427 * h, 0.83, 0.054 * h, 0.12, 0.45, "exit")
            panel(side * length * 0.34, 0.63 * h, 1.1, 1.1, 0.28, 0.67, "fan")


def obstacle(m, box):
    x, y, z = box["center"]
    w, d, h = box["size"]
    if box.get("kind") == "column":
        m.block((x, y, z), (w * 0.92, d * 0.92, h), "enamel", front="post")
        m.block((x, y, z - h * 0.4), (w, d, h * 0.2), "hazard")
    else:
        m.block((x, y, z), (w * 0.97, d * 0.97, h), "ply")
        for side in (-1, 1):
            m.block((x + side * w * 0.39, y, z), (0.067 * w, d, h), "band")
            m.block((x, y, z + side * h * 0.445), (w, d, h * 0.11), "wood")


def aircraft(m, world):
    """Detailed FLU quadrotor. Propeller sweeps lie inside the declared clearance spheres."""
    body = world["body"]
    from propeller import HEIGHT_M, TIP

    hub, radius = body["hub_xy_m"], body["rotor_radius_m"]
    guarded = bool(world.get("crop"))
    m.block((0, 0, 0), (0.168, 0.104, 0.054), "carbon")
    m.block((0, 0, 0.028), (0.175, 0.122, 0.019), "ink" if guarded else "offwhite")
    m.block((0, 0, -0.027), (0.168, 0.12, 0.014), "ink")
    m.block((-0.013, 0, 0.05), (0.121, 0.088, 0.029), "battery")
    m.block((-0.003, 0, 0.066), (0.077, 0.039, 0.003), "shell", top="logo")
    m.block((0.085, 0, 0.019), (0.011, 0.091, 0.027), "rubber" if guarded else "safety")
    m.block((0.064, 0, 0.041), (0.031, 0.076, 0.008), "ink")
    for y in (-0.026, -0.013, 0, 0.013, 0.026):
        m.block((0.064, y, 0.045), (0.018, 0.006, 0.002), "green" if y < 0.02 else "metal")
    m.block((-0.084, 0, 0.004), (0.008, 0.076, 0.024), "battery")
    m.block((0.092, 0, 0.005), (0.033, 0.046, 0.017), "ink")
    for x in (-0.079, 0.079):
        for y in (-0.052, 0.052):
            m.tube((x, y, 0.036), (x, y, 0.039), 0.003, "ink", 8)
    for x in (-0.049, 0.026):
        m.block((x, 0, 0.051), (0.009, 0.092, 0.032), "rubber")
        m.block((x, 0, 0.067), (0.009, 0.092, 0.001), "carbon")
    for side in (-1, 1):
        m.block((0, side * 0.062, -0.071), (0.154, 0.012, 0.009), "rubber")
        for sign in (-1, 1):
            x, y = hub * sign, hub * side
            m.bar((0.026 * sign, 0.019 * side, -0.022), (0.06 * sign, 0.062 * side, -0.071), 0.009, "metal")
            m.bar((0, 0, -0.013), (x, y, -0.003), 0.02, "carbon", 0.03)
            accent = "red" if guarded else "safety" if sign > 0 else "shell"
            m.bar((x * 0.48, y * 0.48, -0.002), (x * 0.84, y * 0.84, 0.004), 0.009, accent, 0.028)
            m.tube((x, y, -0.029), (x, y, 0.017), 0.024, "ink", 16)
            m.tube((x, y, -0.019), (x, y, -0.011), 0.0245, "red" if sign > 0 else "green", 16)
            m.tube((x, y, 0.004), (x, y, 0.009), 0.0245, "safety", 16)
            m.tube((x, y, 0.009), (x, y, 0.02), 0.022, "metal", 16)
            m.tube((x, y, 0.02), (x, y, 0.033), 0.012, "carbon", 16)
            m.tube((x, y, 0.033), (x, y, 0.036), 0.006, "metal", 6)
            m.bar((x * 0.44, y * 0.44, 0.001), (x * 0.94, y * 0.94, 0.005), 0.004, "wire")
            for angle in (0, pi):
                angle += side * (0.39 if sign > 0 else 1.04)
                u = Vector((cos(angle), sin(angle), 0))
                v = AXES[2].cross(u)
                origin = Vector((x, y, HEIGHT_M))
                # Twisted, tapered propeller blades with high-visibility tips.
                last = None
                for f, width, sweep, pitch in (
                    (0.06, 0.006, 0.0, 0.004),
                    (0.32, 0.014, 0.005, 0.003),
                    (0.67, 0.011, 0.004, 0.002),
                    (0.84, 0.009, 0, 0.001),
                    TIP,
                ):
                    p = origin + u * (radius * f) + v * sweep
                    delta = v * width + AXES[2] * pitch * side * sign
                    current = [p - delta, p + delta]
                    if last:
                        m.quad([last[0], *current, last[1]], "amber" if f > 0.9 else "carbon")
                    last = current
    for camera in world["cameras"].values():
        from mathutils import Euler

        lens = Vector(camera["offset"])
        forward = Euler([a * pi / 180 for a in camera["rpy_deg"]], "XYZ").to_matrix() @ AXES[0]
        for d1, d2, r, tile in (
            (-0.029, -0.01, 0.026, "metal"),
            (-0.01, 0, 0.019, "rubber"),
            (0, 0.001, 0.014, "camera"),
        ):
            m.tube(lens + forward * d1, lens + forward * d2, r, tile, 16)


def plant_parts(world, grow):
    """Link repeated prototypes by translation, without duplicating their vertex buffers."""
    prototypes = {}
    origin = Vector(world.get("origin", (0, 0, 0)))
    for box in world["boxes"]:
        name = str(box["id"])
        if box.get("generated") != "crop" and box["kind"] not in ("ceiling", "wall"):
            mesh = Mesh(name, origin)
            obstacle(mesh, box)
            mesh.add()
            continue
        key = box["kind"], tuple(box["size"]), box["center"][1] < 0, box.get("variant")
        if box["kind"] == "foliage":
            # Retain the original five intrusion classes, alternate botanical
            # meshes even where neighbouring bays sample the same clearance.
            level, segment = map(int, name.split("-")[-2:])
            box = dict(box, variant=box["variant"] + 5 * ((level + segment) % 2))
            key += (box["variant"],)
        if key not in prototypes:
            mesh = Mesh(name)
            grow.equipment(mesh, box, world["crop"])
            obj = mesh.add()
            prototypes[key] = obj.data
        else:
            obj = bpy.data.objects.new(name, prototypes[key])
            bpy.context.scene.collection.objects.link(obj)
        obj.location = Vector(box["center"]) - origin


def export(job):
    global palette, tiles
    folder = Path(job).parent
    data = json.loads(Path(job).read_text())
    tiles = data["tiles"]
    world = data["world"]
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    if world.get("crop"):
        import grow
    bpy.ops.wm.read_factory_settings(use_empty=True)
    palette = materials(folder / "atlas.jpg")
    kinds = {"wall": wall, "rack": rack, "ceiling": ceiling}
    for role in ("hall", "aircraft"):
        scene = bpy.context.scene
        scene["layout"] = data[role]
        if role == "hall" and world.get("crop"):
            plant_parts(world, grow)
        elif role == "hall":
            for box in world["boxes"]:
                mesh = Mesh(str(box["id"]), world.get("origin", (0, 0, 0)))
                kinds.get(box.get("kind"), obstacle)(mesh, box)
                mesh.add()
        else:
            palette = materials(folder / "hull.jpg")
            if world.get("crop"):
                from aircraft import build

                build(Mesh, world)
            else:
                mesh = Mesh("airframe")
                aircraft(mesh, world)
                mesh.add()
        bpy.ops.export_scene.gltf(
            filepath=str(folder / f"{role}.glb"),
            export_format="GLB",
            export_extras=True,
            export_yup=True,
            export_image_format="AUTO",
        )
        for obj in list(scene.objects):
            bpy.data.objects.remove(obj, do_unlink=True)


if __name__ == "__main__":
    export(sys.argv[sys.argv.index("--") + 1])
