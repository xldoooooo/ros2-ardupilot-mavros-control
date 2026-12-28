"""Rebuild strawberry shoots around the existing GLB rig, in local ENU metres.

Each level samples the same rest curves. Positions, joint IDs, bend weights and
twist arms travel together, including the ends of pedicels and leaflets.
"""

from functools import cache, lru_cache
from itertools import product
from math import cos, pi, sin, tau

import numpy as np

from ..factory.textures import crop_palette

TILES = tuple(crop_palette())
X, Y, Z = np.eye(3)
PETIOLE = 0.36  # Original weight at the junction of the three leaflets.
STEM_SPANS = 13  # Base resolution of the path checked around flower stems.
LIP = -0.093  # Bed lip relative to each crop block's origin, in metres.

# Radians of yaw, pitch and roll tested once when growing near-aisle foliage.
TURNS = np.array(
    list(
        product(
            (-0.45, -0.25, 0, 0.25, 0.45),
            (-1.05, -0.74, -0.49, -0.33, -0.16, 0, 0.16, 0.33),
            (-0.4, 0, 0.4),
        )
    )
)
TURN_COST = np.sum(TURNS**2 * [1, 2, 0.6], axis=1)


def _unit(x):
    return x / np.maximum(np.linalg.norm(x, axis=-1, keepdims=True), 1e-12)


@cache
def _triangles(rows, cols):
    """Shared winding, increasing row crossed with increasing column."""
    corners = np.arange(rows * cols, dtype="<u4").reshape(rows, cols)[:-1, :-1, None]
    return (corners + np.uint32([0, cols, cols + 1, 0, cols + 1, 1])).ravel()


def _blade_faces(vertices, indices):
    """Choose the other diagonal if a curled tooth folds across its neighbour."""
    faces = indices.reshape(-1, 3)
    a, b, c = vertices[faces, :6].transpose(1, 0, 2)
    area = np.cross(b[:, :3] - a[:, :3], c[:, :3] - a[:, :3])
    n = a[:, 3:] + b[:, 3:] + c[:, 3:]
    reverse = np.sum(area * n, axis=1).reshape(-1, 2).min(axis=1) <= 0
    if not reverse.any():
        return indices
    cells = indices.reshape(-1, 6).copy()
    cells[reverse] = cells[reverse][:, [0, 1, 5, 1, 2, 5]]
    return cells.ravel()


class PlantMesh:
    """Collect indexed surface grids and preserve the solver's per-organ layout."""

    def __init__(self, lod):
        self.lod = lod
        self.vertices, self.faces, self.offset = [], [], 0

    def add(self, vertices, indices):
        self.vertices.append(vertices)
        self.faces.append(indices + self.offset)
        self.offset += len(vertices)

    def grid(
        self, joint, xyz, weight, name, u, v, normals=None, blade=False, pole=False
    ):
        self.add(*self._grid(joint, xyz, weight, name, u, v, normals, blade, pole))

    @staticmethod
    def _grid(joint, xyz, weight, name, u, v, normals=None, blade=False, pole=False):
        """Store smooth shared normals and UVs inside the source atlas gutter."""
        rows, cols = xyz.shape[-3:-1]
        if normals is None:
            along, across = np.gradient(xyz, axis=(-3, -2))
            normals = _unit(np.cross(along, across))
        block = np.empty((*xyz.shape[:-1], 14), "<f4")
        block[..., :3] = xyz
        block[..., 3:6] = normals
        row, col = divmod(TILES.index(name), 8)
        block[..., 6] = (col + 0.025 + 0.95 * u) / 8
        block[..., 7] = (row + 0.025 + 0.95 * v) / 8
        block[..., 8], block[..., 9], block[..., 13] = joint, weight, 3
        count = xyz.size // (3 * rows * cols)
        indices = _triangles(rows, cols)
        if pole:
            # The final row of a rounded cap meets at a single point.
            end = 6 * (cols - 1)
            indices = np.concatenate(
                (indices[:-end], indices[-end:].reshape(-1, 6)[:, 3:].ravel())
            )
        if count > 1:
            origins = np.arange(count, dtype="<u4")[:, None] * (rows * cols)
            indices = (origins + indices).ravel()
        if blade:
            indices = _blade_faces(block.reshape(-1, 14), indices)
        return block.reshape(-1, 14), indices

    def blade(self, joint, xyz, weight, tile, u, v, thickness, *, section_axis=None, decimate=None):
        """Give a blade two distinct faces and weld a strip around the entire rim.

        The same local offset is applied across each cross section so narrow
        teeth cannot cross at the tip. The edge reuses the actual vertex
        positions and bend weights on both sides, including after a twist.
        """
        if not thickness:
            self.grid(joint, xyz, weight, tile, u, v, blade=True)
            return None
        rows, cols = xyz.shape[:2]
        if section_axis is None:
            tangent = np.gradient(xyz[:, cols // 2], axis=0)
            section_axis = _unit(np.cross(tangent, xyz[:, -1] - xyz[:, 0]))
        axis = section_axis
        # Thicker at the raised midrib, thinner on the outer lamina.
        midrib = 1 - np.abs(np.linspace(-1, 1, cols))
        taper = np.sin(np.linspace(0, pi, rows))[:, None]
        offset = 0.5 * thickness * axis[:, None] * (1 + 0.6 * taper * midrib)[..., None]
        front, faces = self._grid(joint, xyz + offset, weight, tile, u, v, blade=True)
        back = front.copy()
        back[:, :3] = (xyz - offset).reshape(-1, 3)
        back[:, 3:6] *= -1
        back[:, 13] = 13
        grid = np.arange(len(front)).reshape(rows, cols)
        edge = np.r_[grid[:-1, 0], grid[-1, :-1], grid[:0:-1, -1], grid[0, ::-1]]
        rim = np.stack((front[edge], back[edge]), axis=1)
        if decimate is not None:
            front, back, faces = decimate(front, back, faces, rows, cols)
        self.add(front, faces)
        self.add(back, faces.reshape(-1, 3)[:, ::-1].ravel())
        # Average the two *unit* edge normals. A short notch adjoining a long
        # tooth would otherwise inherit a normal pointing back into the leaf.
        segments = np.diff(rim[:, 0, :3], axis=0)
        downward = rim[:, 1, :3] - rim[:, 0, :3]
        outward = _unit(_unit(np.cross(downward, np.vstack((segments, segments[0])))) +
                        _unit(np.cross(downward, np.vstack((segments[-1], segments)))))
        rim[:, :, 3:6] = outward[:, None]
        rim[:, :, 13] = 3
        side = _triangles(len(edge), 2).reshape(-1, 3)[:, ::-1].ravel()
        self.add(rim.reshape(-1, 14), side)
        return front, faces

    def bind(self, roots, tips):
        """Use the exact deformation axes of Rig, independently of the render LOD."""
        vertices = np.concatenate(self.vertices)
        joint = vertices[:, 8].astype(int)
        axes = _unit(tips - roots)
        vertices[:, 10:13] = np.cross(axes[joint], vertices[:, :3] - roots[joint])
        return vertices, np.concatenate(self.faces)


class _Patch(PlantMesh):
    """Resolve the six-metre sample's original GLB anchors and contact envelopes."""

    def __init__(self, vertices, lod, roots, tips, organs, poses):
        super().__init__(lod)
        self.poses = []
        self.pose_joints = []
        self.crowns = []
        self.rear_stems = []
        self.profile = iter(poses) if poses is not None else None
        self.roots, self.tips = roots, tips
        # Project gravity onto each petiole's bending plane. Use the physical
        # travel limit from dynamics._organs only to size a clearance envelope.
        self.axes = _unit(tips - roots)
        reach = np.minimum(0.42 * np.linalg.norm(tips - roots, axis=1), 0.073)
        travel = reach * [0.80 if o[0] == "leaf" else 0.68 for o in organs]
        self.push = (self.axes * self.axes[:, 2:] - Z) * travel[:, None]
        self.drop = np.maximum(-self.push[:, 2], 0.77 * reach)
        self.twist = np.array([0.65 if o[0] == "leaf" else 0.39 for o in organs])
        self.lo = vertices[:, :3].min(axis=0)
        self.hi = vertices[:, :3].max(axis=0)
        skins = vertices[vertices[:, 13] == 4]
        self.fruit = []
        self.trusses = []
        for j in np.unique(skins[:, 8]):
            p = skins[skins[:, 8] == j, :3]
            center, top = p[:, :2].mean(axis=0), p[:, 2].max()
            self.fruit.append((center, top, np.ptp(p[:, :2], axis=0).max() / 2))
            self.trusses.append((roots[int(j)], center, top))

    def orient(self, j, xyz, side, contact, f):
        """Select a rest orientation clear of nearby berries, also allowing for downwash."""
        from scipy.spatial.transform import Rotation

        base, end = xyz[[0, -1], xyz.shape[1] // 2]
        low = xyz[..., 2].min()
        nearby = [
            (c, z, r)
            for c, z, r in self.fruit
            if abs(c[0] - base[0]) < 0.17 and z + 0.105 > low
        ]
        if (not nearby and low > LIP + 0.075) or (
            side * xyz[..., 1]
        ).min() - contact > 0.16:
            return np.eye(3)
        forward = _unit(end - base)
        axes = np.stack((Z, _unit(np.cross(Z, forward)), forward))
        # Restrict the terminal blade more tightly than either lateral leaflet.
        turns = (
            TURNS * [0.58, 0.67, 1]
            if np.linalg.norm(end - self.tips[j]) < 0.003
            else TURNS
        )
        rotations = Rotation.from_rotvec(turns @ axes).as_matrix().transpose(0, 2, 1)
        row = np.linspace(0, len(f) - 1, 13).astype(int)
        rest = (xyz[row].reshape(-1, 3) - base) @ rotations + base
        weights = np.repeat(0.4 + 0.6 * f[row], xyz.shape[1]).reshape(-1, 1)
        bend = self.push[j] - 0.16 * np.cross(self.axes[j], rest - self.roots[j])
        x, y, z = np.moveaxis(
            np.concatenate((rest, rest + weights * bend), axis=1), 2, 0
        )
        cost = TURN_COST.copy()
        for (cx, cy), top, radius in nearby:
            # Reserve a capsule around each shoulder and a slimmer vertical
            # route for the pedicel above it. Discourage both depth and area.
            dx, dy = x - cx, y - cy
            dz = np.maximum.reduce(
                (np.zeros_like(z), z - top - 0.007, top - 2 * radius - z)
            )
            overlap = np.maximum(0, 1 - (dx**2 + dy**2 + dz**2) / (radius + 0.006) ** 2)
            offset = np.maximum(0, side * dy - 0.004)
            stem = (
                np.maximum(0, 1 - (dx**2 + offset**2) / 0.014**2)
                * (z < -0.012)
                * (z > top - 0.008)
            )
            cost += 0.8 * overlap.max(axis=1) + 0.17 * overlap.sum(axis=1)
            cost += 0.34 * stem.max(axis=1) + 0.035 * stem.sum(axis=1)
        floor = (
            LIP + 0.002 - 0.90 * np.maximum(0, 0.064 + contact - side * rest[..., 1])
        )
        cost += 9 * np.maximum(0, floor - rest[..., 2]).max(axis=1)
        down = rest + weights * self.push[j]
        floor = LIP + 0.004 - 2.5 * np.maximum(0, 0.064 + contact - side * down[..., 1])
        cost += 34 * np.maximum(0, floor - down[..., 2] - 0.012).max(axis=1)
        # Keep room for the pedicels between each fork and its fruit shoulders.
        x, y, z = np.moveaxis(rest, 2, 0)
        for (rx, ry, rz), (tx, ty), tz in self.trusses:
            if abs(rx - base[0]) > 0.18 or low > rz + 0.118:
                continue
            along = np.clip((rz - z) / max(0.012, rz - tz), 0, 1)
            across = x - np.clip(x, min(rx, tx), max(rx, tx))
            rise = z - np.clip(z, min(tz, rz), max(tz, rz) + 0.003)
            depth = np.maximum(0.0, side * (y - ry - 0.75 * along * (ty - ry)))
            gap = (across**2 + rise**2 + depth**2) / 0.014**2
            reach = np.maximum(0.0, 1 - gap)
            cost += 0.92 * reach.max(axis=1) + 0.08 * reach.sum(axis=1)
        return rotations[cost.argmin()]

    def settle(self, j, xyz, side, contact, f, rear):
        """Curve the silhouette inside the measured overhang and above the pipe."""
        base = xyz[0, xyz.shape[1] // 2].copy()
        if self.profile is None:
            turn = self.orient(j, xyz, side, contact, f)
            # Shorten a blade as a whole where it meets the 44 mm uprights.
            # Vertex-wise clamping would flatten the teeth and fold the tip.
            margin = np.array([0.028, 0.0015, 0.0015])
            lo, hi = self.lo.copy(), self.hi.copy()
            if rear:
                # Soil extends to 0.634 m behind the aisle edge; leave space
                # for the return at the back of the 0.70 m trough.
                (hi if side > 0 else lo)[1] = side * (contact + 0.624)
            span = (xyz - base) @ turn
            upper = (hi - margin - base) / np.maximum(1e-7, span.max(axis=(0, 1)))
            lower = (base - lo - margin) / np.maximum(1e-7, -span.min(axis=(0, 1)))
            turn *= np.minimum(1.0, np.minimum(lower, upper))
        else:
            turn, lift, narrow = next(self.profile)
        xyz[:] = (xyz - base) @ turn + base
        # Support the blade as a single spring, pivoting at its petiolule.
        # Clamping individual vertices folds the serrations around the rail.
        chord = xyz[-1, xyz.shape[1] // 2] - base
        lever = (xyz - base) @ chord / (chord @ chord)
        if self.profile is None:
            lift = self.support(j, xyz, side, contact, lever, f, chord)
            # If contact shortens the axis, grow the sides in proportion.
            center = xyz.shape[1] // 2
            mid = xyz[:, center] + lever[:, center, None] * lift
            axis = np.linalg.norm(np.diff(mid, axis=0), axis=1).sum()
            span = np.linalg.norm(xyz[:, -1] - xyz[:, 0], axis=1).max()
            narrow = min(1.0, 1.18 * axis / span)
            self.poses.append((turn, lift, narrow))
            self.pose_joints.append(j)
        xyz += lever[..., None] * lift
        if narrow < 1.0:
            xyz += (1 - narrow) * (xyz[:, [xyz.shape[1] // 2]] - xyz)

    def support(self, j, xyz, side, contact, lever, f, chord):
        """Let a lower blade drape over the rail or rest on the crown behind it."""
        z = xyz[..., 2]
        if z.min() > LIP + 0.150:
            return np.zeros(3)
        depth = side * xyz[..., 1] - contact
        weight = 0.4 + 0.6 * f
        arm = np.cross(self.axes[j], xyz - self.roots[j])
        # Move the tip toward the aisle before lifting it over the pipe.
        roll = (
            np.array([0, 0.012, 0.025, 0.038, 0.052])
            if depth.min() < 0.135
            else np.zeros(1)
        )
        lower = self.lo[1] if side > 0 else -self.hi[1]
        limit = np.min((depth + contact - lower - 0.001) / np.maximum(lever, 0.10))
        roll = roll[roll <= max(0.0, limit)]
        flex = roll[:, None, None] * lever
        y = depth - flex
        floor = LIP + 0.003 - 0.90 * np.maximum(0.0, 0.064 - y)
        bent_depth = y + side * weight * self.push[j, 1]
        # Large blades close to the lip can reach the solver's full twist.
        reach = np.clip((0.180 - y) / 0.032, 0, 1)
        twist = 0.23 + (self.twist[j] - 0.23) * reach
        reserve = np.minimum(
            0.069, twist * np.abs(arm[..., 2] - side * flex * self.axes[j, 0])
        )
        loaded = LIP + 0.004 - 3.0 * np.maximum(0.0, 0.065 - bent_depth)
        loaded += weight * (reserve + self.drop[j] + 0.003)
        floor = np.maximum(floor, loaded)
        lo, hi = xyz[..., 0].min(), xyz[..., 0].max()
        fruit_cost = np.zeros(len(roll))
        for center, top, r in self.fruit:
            if not lo - 2 * r < center[0] < hi + 2 * r:
                continue
            if top + 0.128 > z.min():
                lateral = np.abs(xyz[..., 0] - center[0]) / (r + 0.012)
                across = (y + contact - side * center[1]) / (r + 0.012)
                gap = lateral**2 + np.maximum(across, 0) ** 2
                threat = np.maximum(0, 1 - gap) * (
                    z - weight * self.drop[j] < top + 0.075
                )
                fruit_cost += 0.085 * threat.max(axis=(1, 2)) + 0.0006 * threat.sum(
                    axis=(1, 2)
                )
            if top + 0.009 > z.min():
                dist = (
                    (xyz[..., 0] - center[0]) ** 2
                    + (y + contact - side * center[1]) ** 2
                ) / r**2
                support = top + 0.005 - 0.012 * np.maximum(0, dist - 0.56)
                floor = np.maximum(floor, support)
        # The leaf can move back into a pedicel as the pipe lifts it.
        # Reserve the downward arc again in the supported pose.
        for (rx, ry, rz), (tx, ty), tz in self.trusses:
            if not lo - 0.046 < rx < hi + 0.046 or z.min() > rz + 0.026:
                continue
            across = xyz[..., 0] - np.clip(xyz[..., 0], min(rx, tx), max(rx, tx))
            depth = max(0.001, side * (ry - ty))
            reach = np.clip((side * ry - y - contact) / depth, 0, 1)
            high = rz + 0.013 + reach**2 * min(0, tz - rz)
            dy = np.maximum(0.0, y + contact - side * ry)
            dy += np.minimum(0.0, y + contact - side * ty)
            factor = np.maximum(0.0, (across**2 + dy**2) / 0.019**2 - 0.25)
            floor = np.maximum(floor, high - 0.036 * factor)
        required = np.maximum(
            0.0, np.max((floor - z) / np.maximum(lever, 0.2), axis=(1, 2))
        )
        ceiling = np.min((self.hi[2] - 0.002 - z) / np.maximum(lever, 0.01))
        # Cap extension along the chord. Otherwise a low fork close to the
        # hinge can lift a short blade to several times its natural length.
        span = chord[0] ** 2 + (chord[1] - side * roll) ** 2
        height = np.sqrt(np.maximum(0.0, 1.24**2 * (chord @ chord) - span))
        lift = np.minimum(
            required, np.maximum(0.0, np.minimum(height - chord[2], ceiling))
        )
        offset = lift[:, None] * Z - side * roll[:, None] * Y
        # Bound the determinant of the affine tip adjustment away from zero.
        factor = 1 + offset @ chord / (chord @ chord)
        cost = (
            fruit_cost
            + required * 1.12
            + roll * 0.53
            + 0.24 * np.maximum(0, 0.56 - factor)
        )
        pick = cost.argmin()
        return offset[pick] * min(1.0, 0.74 / max(1e-6, 1 - factor[pick]))


def _tube(mesh, j, curve, radius, weight, sides):
    """Sweep a tapered round section along a planar or gently twisting curve."""
    tangent = _unit(np.gradient(curve, axis=0))
    if mesh.lod > 0:
        # Bisect the directions at a sparse turn where the longer adjacent
        # segment could otherwise twist a coarse ring backwards.
        edges = _unit(np.diff(curve, axis=0))
        tangent[1:-1] = _unit(edges[:-1] + edges[1:])
    # Prefer the axis least parallel to the entire centre line.
    reference = np.eye(3)[np.max(np.abs(tangent), axis=0).argmin()]
    u = _unit(np.cross(tangent, reference))
    v = np.cross(u, tangent)
    theta = np.linspace(0, tau, sides + 1)[:, None]
    radial = u[:, None] * np.cos(theta) + v[:, None] * np.sin(theta)
    radial[:, -1] = radial[:, 0]
    t = np.linspace(0, 1, len(curve))[:, None]
    points = curve[:, None] + radius[:, None, None] * radial
    mesh.grid(j, points, weight[:, None], "stalk", t, theta.T / tau, radial)
    if mesh.lod == 0 and sides >= 6 and weight[-1] < 1:
        # A round end bridges the sloping blade base and thinner midrib.
        phi = np.linspace(0, pi / 2, 6 if weight[-1] == 0 else 3)[:, None, None]
        outward = np.cos(phi) * radial[-1] + np.sin(phi) * tangent[-1]
        cap = curve[-1] + radius[-1] * outward
        mesh.grid(j, cap, weight[-1], "stalk", 0.975, theta.T / tau, outward, pole=True)
    return points


def _fuzz(mesh, j, start, normal, along, weight, rng, size):
    """Taper fine hairs along a curved shaft in the local tangent frame."""
    count = len(start)
    t = np.array([0.0, 0.53, 1.0])[:, None]
    transverse = _unit(np.cross(normal, along))
    lean = rng.uniform(-0.15, 0.31, (count, 1))
    curl = rng.uniform(0.31, 0.74, (count, 1))
    drift = rng.uniform(-0.28, 0.28, (count, 1))
    direction = normal + lean * along
    turn = -0.37 * normal + curl * along + drift * transverse
    length = size * rng.uniform(0.42, 1.0, (count, 1, 1))
    line = start[:, None] + length * t * (direction[:, None] + t * turn[:, None])
    width = rng.uniform(0.000016, 0.000031, (count, 1, 1)) * (1 - 0.89 * t)
    tip = direction[:, None] + 2 * t * turn[:, None]
    wing = width * _unit(np.cross(transverse[:, None], tip))
    mesh.grid(j, np.stack((line - wing, line + wing), axis=2), weight, "stalk", 0, 0)


def _trichomes(mesh, j, rings, weights, rng, density):
    """Anchor each hair along a swept stem edge at its exact bend weight."""
    count, sides = np.array(rings.shape[:2]) - 1
    length = np.linalg.norm(np.diff(rings[:, 0], axis=0), axis=1).sum()
    hairs = max(1, int(length * density))
    i = rng.integers(1, count, hairs)
    k = rng.integers(0, sides, hairs)
    u = rng.uniform(0.0, 1.0, (hairs, 1))
    start = (1 - u) * rings[i - 1, k] + u * rings[i, k]
    edge = rings[i, k + 1] - rings[i, k]
    along = _unit(rings[i, k] - rings[i - 1, k])
    normal = _unit(np.cross(along, edge))
    weight = (1 - u) * weights[i - 1, None] + u * weights[i, None]
    _fuzz(mesh, j, start, normal, -along, weight[:, None], rng, 0.00079)


def _fringe(mesh, j, xyz, weights, hairs, seed):
    """Stagger sparse trichomes on the actual free margins of blades and sepals."""
    rng = np.random.default_rng(seed)
    grid = xyz.reshape(-1, *xyz.shape[-3:])
    n, rows, cols, _ = grid.shape
    k = rng.integers(n, size=hairs)
    i = rng.integers(2, rows - 2, size=hairs)
    side = rng.integers(2, size=hairs)
    outer = side * (cols - 1)
    inner = 1 + side * (cols - 3)
    u = rng.uniform(0, 1, (hairs, 1))
    a = grid[k, i, outer]
    b = grid[k, i + 1, outer]
    start = a + u * (b - a)
    along = _unit(b - a)
    out = a - grid[k, i, inner]
    edge = _unit(out - np.sum(out * along, axis=1, keepdims=True) * along)
    normal = _unit(edge + np.cross(along, edge) * rng.uniform(-0.45, 0.45, (hairs, 1)))
    w = np.broadcast_to(weights, (rows, 1))
    weight = (1 - u) * w[i] + u * w[i + 1]
    _fuzz(mesh, j, start, normal, along, weight[:, None], rng, 0.00059)


def _curve(a, b, c, d, t):
    return (1 - t) ** 3 * a + 3 * (1 - t) * t * ((1 - t) * b + t * c) + t**3 * d


def _bend_cost(paths, radius):
    """Reject curves tight enough to fold the stem through itself."""
    # Use the radius of the circumcircle through consecutive samples.
    step = np.diff(paths, axis=1)
    x, y = step[:, :-1], step[:, 1:]
    scale = (
        np.linalg.norm(x, axis=2)
        * np.linalg.norm(y, axis=2)
        * np.linalg.norm(x + y, axis=2)
    )
    curvature = 2 * np.linalg.norm(np.cross(x, y), axis=2) / np.maximum(scale, 1e-12)
    return np.maximum(curvature.max(axis=1) * radius - 1, 0) * 8


def _clear_path(mesh, points, swing=0.0, arch=0.0, flower=False, trials=2048):
    """Steer the emerging stems through gaps in the canopy."""
    a, b, c, d = points
    key = tuple(np.ravel(points))
    if key in mesh.routes:
        return mesh.routes[key]
    if flower:
        # An upright stem may wind around both sides of a leaflet. Sample
        # its two handles independently and include the original path.
        rng = np.random.default_rng(47)
        offset = np.zeros((trials + 1, 3))
        second = np.zeros_like(offset)
        offset[1:] = rng.uniform(
            [-0.17, -0.14, -0.020], [0.17, 0.12, 0.10], (trials, 3)
        )
        second[1:] = rng.uniform(
            [-0.16, -0.10, -0.065], [0.16, 0.10, 0.115], (trials, 3)
        )
        spread = np.linalg.norm(offset, axis=1) + np.linalg.norm(second, axis=1)
    else:
        # A pendulous truss steers both controls in the same direction.
        n = np.arange(257 if arch else 65)
        theta = n * pi * (3 - np.sqrt(5))
        spread = swing * np.sqrt(n / n[-1])
        rise = np.sin(1.7 * theta)
        offset = spread[:, None] * np.column_stack(
            (np.cos(theta), np.sin(theta), (0.34 if arch else 0.24) * rise)
        )
        follow = (0.4 + 0.4 * rise)[:, None] if arch else 0.65
        second = follow * offset
    lo, hi = mesh.lo + 0.003, mesh.hi - 0.003
    if mesh.side * a[1] - mesh.contact > 0.38:
        (hi if mesh.side > 0 else lo)[1] = mesh.side * (mesh.contact + 0.624)
    b = np.clip(b + offset, lo, hi)
    c = np.clip(c + second, lo, hi)
    t = np.linspace(0, 1, STEM_SPANS + 1 if flower else 15)[:, None]
    p = _curve(a, b[:, None], c[:, None], d, t)
    # Sweep both flanks as well as the centre. Count near contacts across the
    # stalk's radius and give crossings near the exposed tip greater weight.
    taps = np.array([[0, 0, 0], X, -X, Y, -Y]) * 0.0022
    if arch:
        taps = np.vstack((taps, 0.0022 * Z, -0.0022 * Z))
    rays = p[:, None] + taps[:, None]
    origin = np.float32(rays[:, :, :-1].reshape(-1, 3))
    delta = np.float32(np.diff(rays, axis=2).reshape(-1, 3))

    def crossings(scene):
        hit = scene.run(
            origin, delta, dists=np.ones(len(origin), "f4"), query="OCCLUDED"
        )
        hit = (hit >= 0).reshape(len(offset), len(taps), -1)
        if flower:
            # The first section shares its buried origin with nearby petioles.
            hit[:, :, 0] = False
            return (hit[:, 0] * 6.0 + 0.11 * hit.sum(axis=1)) @ (t[1:, 0] + 0.4)
        return (hit[:, 0] + 0.3 * hit.sum(axis=1)) @ (t[1:, 0] + 0.4)

    cost = crossings(mesh.leaves)
    if arch:
        # Favor actual resting clearance over the estimated swept poses.
        # Discourage long detours and sharp turns near the shoulder.
        length = np.linalg.norm(np.diff(p, axis=1), axis=2).sum(axis=1)
        cost *= 8
        cost += 0.04 * _bend_cost(p, 0.016)
        # A short handle may turn back on itself in the first two fine rings.
        neck = _curve(a, b[:, None], c[:, None], d, np.arange(3)[:, None] / 48)
        cost += _bend_cost(neck, 0.003)
        cost += 24 * np.maximum(0, length - 1.32 * np.linalg.norm(d - a))
    if flower:
        # Rise above the rolled lip before leaving the planting trough.
        # Check the straight segments of the coarsest LOD as well.
        coarse = _curve(a, b[:, None], c[:, None], d, np.linspace(0, 1, 5)[:, None])
        for path in (p, coarse):
            depth = mesh.side * path[:, :, 1] - mesh.contact
            below = path[:, :, 2] < LIP + 0.005
            cost += 150 * ((depth < 0.113) & below).any(axis=1)
    if arch or flower:
        cost += (0.042 if flower else 0.16) * crossings(mesh.swept)
    if flower:
        # Check the exact fine centreline. A coarse chord can miss an
        # emerging leaf even if both sampled flanks are clear.
        fine = np.linspace(0, 1, 3 * STEM_SPANS + 1)[:, None]
        p = _curve(a, b[:, None], c[:, None], d, fine)
        start = np.float32(p[:, 1:-1].reshape(-1, 3))
        step = np.float32(np.diff(p[:, 1:], axis=1).reshape(-1, 3))
        blocked = mesh.leaves.run(
            start, step, dists=np.ones(len(start), "f4"), query="OCCLUDED"
        )
        blocked = (blocked >= 0).reshape(len(p), -1).sum(axis=1)
        cost += 14 * blocked
        # A blossom opens from below on a smooth stalk. Avoid steeples and
        # hairpin turns that are possible with unconstrained cubic handles.
        branch = np.diff(p, axis=1)
        length = np.linalg.norm(branch, axis=2).sum(axis=1)
        turn = np.linalg.norm(np.diff(_unit(branch), axis=1), axis=2)
        cost += 3.1 * np.maximum(0.0, length - np.linalg.norm(d - a) * 1.14)
        cost += 3.4 * np.maximum(0.0, p[:, :, 2].max(axis=1) - d[2] - 0.008)
        cost += 0.42 * turn.max(axis=1) + 0.04 * turn.sum(axis=1)
    cost += _bend_cost(p, 0.006)
    if arch:
        # A route offset can cancel the original lateral bend. Prefer paths
        # retaining some of it where the leaf canopy leaves space.
        sag = p[:, 7, 0] - 0.5 * (a[0] + d[0])
        cost += np.maximum(0, 0.4 * abs(arch) - np.sign(arch) * sag) * 5
    pick = (cost + spread).argmin()
    if flower and blocked[pick] and trials < 8192:
        # Search more directions only for a flower hidden by a broad low blade.
        return _clear_path(mesh, points, swing, arch, flower=True, trials=8192)
    mesh.routes[key] = a, b[pick], c[pick], d
    return mesh.routes[key]


def _stem(
    mesh,
    j,
    points,
    radius,
    end_weight,
    start_weight=0.0,
    short=False,
    hairs=None,
    node=None,
    fuzz=0,
):
    """The pendulous last tangent and the attachment are shared by all levels."""
    a, b, c, d = points
    n = (3, 2, 1)[mesh.lod] if short else (STEM_SPANS, 7, 4)[mesh.lod]
    if fuzz and not mesh.lod:
        # Resolve the steep turn into a flower or a young berry.
        n *= 3
    if hairs is not None:
        n = (48, 10, 5)[mesh.lod]
    sides = (6, 4, 3)[mesh.lod] if short else (10, 6, 4)[mesh.lod]
    blossom = mesh.lod == 1 and end_weight == 1 and fuzz > 0
    if blossom:
        # At this distance a stalk is a few pixels across. Spend the ring
        # budget along its length where the final curve is more apparent.
        n, sides = 10, 4
    t = np.linspace(0, 1, n + 1)[:, None]
    inner = end_weight == PETIOLE and mesh.side * a[1] - mesh.contact > 0.245
    if inner or blossom:
        # Concentrate the existing rings at the bend of a branching stem.
        knots = np.linspace(0, 1, 33)[:, None]
        line = _curve(a, b, c, d, knots)
        direction = _unit(np.gradient(line, axis=0))
        turn = np.linalg.norm(np.diff(direction, axis=0), axis=1)
        spans = np.linalg.norm(np.diff(line, axis=0), axis=1)
        measure = np.cumsum(np.r_[0, spans + (0.47 if blossom else 0.083) * turn])
        t = np.interp(t[:, 0] * measure[-1], measure, knots[:, 0])[:, None]
        if blossom:
            # Keep a ring on the last span checked for leaves in _clear_path.
            t[-2, 0] = max(t[-2, 0], 1 - 1 / STEM_SPANS)
    if node is not None:
        # Preserve the point shared by the parent and daughter pedicels in
        # every LOD; a chord through the node leaves a visible moving gap.
        t[round(node * n)] = node
    p = _curve(a, b, c, d, t)
    t = t.ravel()
    scale = 1 - 0.42 * t + 0.16 * t**8 + 0.12 * (1 - t) ** 7
    if end_weight == 0 and fuzz:
        # The swollen base of a truss envelops the first ring of each branch.
        scale += 0.56 * t**8
    if node is not None:
        scale += 0.24 * np.exp(-(((t - node) / 0.042) ** 2))
    rings = _tube(
        mesh,
        j,
        p,
        scale * radius,
        start_weight + (end_weight - start_weight) * t,
        sides,
    )
    if mesh.lod == 0 and (hairs is not None or fuzz):
        rng = hairs if hairs is not None else np.random.default_rng(6133 + j)
        weights = start_weight + (end_weight - start_weight) * t
        _trichomes(mesh, j, rings, weights, rng, fuzz or 1230)
        # New growth at the fruit fork carries denser, short pubescence.
        if hairs is not None:
            _trichomes(mesh, j, rings[:6], weights[:6], rng, 6200)
        elif end_weight == 0:
            _trichomes(mesh, j, rings[-6:], weights[-6:], rng, 6200)


def _leaf_uv(u, v, shape):
    """Vary the scanned lamina without sliding the midrib or the two ends."""
    return (1 - u if shape < 0 else u), v + .026 * sin(11 * shape) * np.sin(pi * v)


def strawberry_blade(a, b, rng, drooping, side=1, contact=0, *, patch=None, under=False):
    """Grow an obovate blade with an irregular, inward-cut serrated margin."""
    lod = patch.lod if patch is not None else 0
    rear = side * a[1] - contact > 0.18
    delta = b - a
    length = np.linalg.norm(delta)
    cross = _unit(np.cross(Z, delta))
    normal = _unit(np.cross(delta, cross))
    curl, bend, twist, roll, width, cup, shape = rng.uniform(
        [-0.09, 0.058, -0.48, -0.36, 0.37, 0.10, -1.0],
        [0.09, 0.215, 0.48, 0.36, 0.49, 0.25, 1.0],
    )
    width *= 1.08 if rear else (1.19 if drooping else 1.12)
    if drooping:
        bend += 0.03

    # Allow more curl and a deeper cup as blades open above the runners.
    lip = LIP if patch is not None else 0
    free = np.clip((a[2] - lip - 0.069) / 0.079, 0, 1)
    if drooping:
        free *= 0.35 * np.clip(1.05 + delta[2] / length, 0, 1)
    if under:
        # A folded rosette behind the rack must fit the back wall and post.
        clearance = min(
            a[0] - patch.lo[0] - 0.028,
            patch.hi[0] - a[0] - 0.028,
            contact + 0.624 - side * a[1],
        )
        free *= np.clip((clearance / length - 0.50) / 0.50, 0, 1)
    bend += free * (0.045 + 0.018 * np.sin(7.2 * shape))
    twist *= 1 + 0.36 * free
    roll *= 1 + 0.29 * free

    # Resolve the same tooth crests and notches at both walking distances.
    teeth = 8 if under else 11 + round(shape)
    n = (teeth * (3 if rear else 6), teeth * 2, 7)[lod]
    width_steps = (6, 4, 2)[lod]
    if under:
        n, width_steps = ((4 * teeth, 4), (2 * teeth, 2), (5, 2))[lod]
    if patch is None:
        # A full bay is seen at walking distance. Sample every dent and crest,
        # keeping the midrib and two transverse folds instead of subpixel hairs.
        teeth = 10 + round(shape)
        n, width_steps = 2 * teeth, 4
    t = np.linspace(0, 1, n + 1)[:, None]
    u = np.linspace(-1, 1, width_steps + 1)[None, :]
    theta = pi * t
    # Uneven spacing follows each blade's longer and shorter shoulders.
    theta += np.sin(theta) * (
        0.041 * np.sin(5 * theta + 8 * shape) + 0.022 * np.sin(9 * theta + 13 * curl)
    )
    f = 1 - np.maximum(0.0, 1 - theta / pi) ** 1.36
    angle = pi * (1 - t)
    phase = angle * (teeth / pi)
    phase = phase + 0.052 * np.sign(u) * np.sin(3 * angle + shape) * np.sin(angle)
    frac = phase % 1.0
    groove = np.minimum(frac / 0.55, (1 - frac) / 0.45) ** 1.38
    amplitude = (
        1
        + 0.22 * np.sin(15 * angle + 7 * shape + 2 * u)
        + 0.095 * np.sin(23 * angle + 13 * roll - 3 * u)
    )
    notch = (0.107, 0.106, 0)[lod] * groove * amplitude
    notch *= 1 + 0.32 * free
    notch *= np.abs(u) ** 3 * np.minimum(1, f / 0.22) * (1 + 0.36 * f**4)
    # The compressed edge of a steep blade needs shallower cuts.
    if delta[2] < -0.5 * length:
        notch *= 0.71
    s = u * (1 - notch)
    span = np.abs(u) * (1 - 0.38 * notch)
    # Curve transverse grid rows along the secondary veins so the same
    # vertex budget also resolves wider sunlit tissue between them.
    row = f
    arc = span + 0.07 * np.sin(pi * span)
    f = row + free * 0.101 * arc * np.sin(pi * row)

    # Gravity bends a hanging blade vertically; the highest point drifts
    # between the shoulder and tip instead of always dividing it in half.
    arch = bend * (Z if delta[2] < 0 else normal) + curl * cross
    wave = np.sin(pi * f)
    crest = (0.12 + 0.15 * free) * shape
    high = wave * (1 + crest * np.cos(pi * f))
    rise = np.cos(pi * f) + crest * np.cos(tau * f)
    center = a + f[..., None] * delta + length * high[..., None] * arch
    derivative = delta + length * pi * rise[..., None] * arch
    if not drooping and delta[2] > -0.32 * length:
        # A fraction of the younger upper blades turn upwards in the light.
        sweep = length * max(0.0, (0.147 + 0.072 * free - bend) * 8.5)
        center -= (sweep * f**4 * (1 - f))[..., None] * Z
        derivative += (sweep * f**3 * (5 * f - 4))[..., None] * Z
    # Keep the sides oriented to the midrib instead of curling the broad
    # shoulder in under a tightly turning end.
    tangent = _unit(derivative + 0.84 * free * (delta - derivative))
    up = _unit(np.cross(tangent, cross))
    angle = (roll + twist * f + 0.13 * shape * np.sin(tau * f))[..., None]
    lateral = np.cross(up, tangent) * np.cos(angle) + up * np.sin(angle)
    up = np.cross(tangent, lateral)
    radius = (
        length
        * width
        * (
            0.008
            + (4 * f * (1 - f)) ** (0.49 + 0.085 * shape)
            * (1 + (0.35 + 0.22 * shape) * (f - 0.5))
        )
    )
    neck = np.minimum(1.0, f / (0.36 if drooping else 0.31))
    throat = 0.40 if drooping else 0.445
    radius *= throat + (1 - throat) * neck**2 * (3 - 2 * neck)
    radius *= 1 + 0.035 * np.sin(tau * f + twist * 10)
    # A firmer fold at the midrib flattens into the shoulder, then rolls
    # back down at the rim. Keep the finest vein pattern in the atlas.
    veins = 10.5 * (1 - f + 0.185 * arc * wave + 0.012 * np.sign(u))
    jitter = 0.12 * np.sin(13 * f + 6.2 * shape) + 0.07 * np.sin(25 * f + 4 * u + twist)
    ribs = (0.014, 0.006, 0.0)[lod] * np.cos(tau * (veins + 0.55 * jitter))
    ribs *= 1 + free * (2.46 + 0.69 * np.cos(11 * f + 8 * shape + 2 * u))
    cup = cup + 0.07 + 0.08 * (1 - f)
    cup += free * (0.24 * (1 - f) + 0.137 * wave)
    if not drooping:
        cup += 0.06 * (1 - f) + wave * (0.025 + 0.052 * np.sin(7 * f + shape * 4))
    edge = 0.154 + 0.205 * f + 0.095 * shape
    edge += free * (0.12 + 0.035 * shape + 0.068 * wave)
    relief = cup * span - edge * span**3.5
    relief += free * 0.068 * wave * np.sin(12 * f + 5 * roll + 3 * u) * span**2
    relief += 0.11 * u * np.sin(f * 8 + u * 2 + curl * 45) - wave * ribs * np.sqrt(span)
    relief *= (1 - 0.43 * notch) * (1 - 0.67 * f**7)
    xyz = center + (s * radius)[..., None] * lateral + (radius * relief)[..., None] * up
    if drooping or delta[2] < -0.4 * length:
        chord = _unit(delta)
        offset = (xyz - center) @ chord
        xyz -= 0.68 * (offset[..., None] * chord)
    # Pull the rounded basal lobes back around the central stalk.
    if not drooping:
        recess = (0.84 + 0.11 * shape) * f * (1 - f) ** 2 * np.exp(-3.8 * f) * span**2
        xyz -= recess[..., None] * delta
    return xyz, row, 0.5 * (u + 1), 1 - f, shape


def _leaflet(mesh, j, a, b, tile, rng, drooping, side, contact, under=False):
    xyz, row, u, v, shape = strawberry_blade(
        a, b, rng, drooping, side, contact, patch=mesh, under=under
    )
    mesh.settle(j, xyz, side, contact, row, under)
    weight = 0.4 + 0.6 * row
    # Independent UV variation leaves the obstacle mesh and truss routes intact.
    u, v = _leaf_uv(u, v, shape)
    mesh.grid(j, xyz, weight, tile, u, v, blade=True)
    if mesh.lod == 0 and side * a[1] - contact <= 0.18 and not under:
        if shape > 0.24 and (side * xyz[..., 1]).min() - contact < 0.113:
            _fringe(mesh, j, xyz, weight, 21, int((shape + 1) * 65536))
        path = xyz[:, xyz.shape[1] // 2]
        _tube(mesh, j, path[::4], 0.00050 * (1 - 0.82 * row[::4, 0]), weight[::4, 0], 4)


def _daughter(mesh, j, root, side, contact, rng):
    """A small lower rosette shares the nearest crown's spring and anchor."""
    direction = 1 if root[0] < mesh.hi[0] - 0.20 else -1
    fork = (
        root + direction * X * rng.uniform(0.055, 0.115) + Z * rng.uniform(0.054, 0.096)
    )
    fork[1] = side * (contact + rng.uniform(0.044, 0.094))
    # A young shoot directly above a truss emerges further back in the bed.
    behind = any(abs(fork[0] - r[0]) < 0.056 for r, _, _ in mesh.trusses)
    if behind:
        fork[1] += side * 0.092
        fork[2] = max(fork[2], LIP + 0.102)
    neck = fork + Z * 0.015
    if behind:
        neck -= 0.20 * (fork - root)
    _stem(mesh, j, [root, root + Z * 0.018, neck, fork], 0.0015, PETIOLE)
    color = rng.choice(("foliar0", "foliar1", "foliar3"))
    for k in (-1, 0, 1):
        alpha = k * 1.11 + rng.uniform(-0.20, 0.20)
        outward = X * sin(alpha) - side * Y * cos(alpha)
        end = fork + rng.uniform(0.098, 0.125) * outward
        end[2] = LIP + (
            rng.uniform(-0.038, 0.032) if k else rng.uniform(-0.078, -0.016)
        )
        if behind:
            end[2] = LIP + (0.048 if k else 0.011)
        start = fork + 0.006 * outward + 0.004 * Z
        _stem(
            mesh,
            j,
            [fork, fork + Z * 0.002, (fork + start) * 0.5, start],
            0.001,
            0.4,
            PETIOLE,
            True,
        )
        _leaflet(mesh, j, start, end, color, rng, True, side, contact)


def _runner(mesh, joints, root, side, contact, rng, alternate):
    """A stolon roots a smaller crown in the back of the same planting tub."""
    base = root.copy()
    base[1] = side * (contact + rng.uniform(0.415, 0.488))
    span = base - root
    _stem(
        mesh,
        joints[0],
        [root, root + 0.28 * span + 0.018 * Z, base - 0.28 * span + 0.012 * Z, base],
        0.0013,
        0,
    )
    heading = rng.uniform(0, tau)
    count = rng.integers(4, 7)
    vigor = rng.uniform(0.95, 1.19)
    # Adjacent leaflets share the spring of the corresponding mother shoot.
    # The buried stolon and the base of every petiole have zero bend weight.
    bud = rng.random() < 0.72
    for i in range(count + int(bud)):
        j = joints[i % len(joints)]
        heading += 2.40 + rng.uniform(-0.23, 0.23)
        low = i == count
        if low:
            heading = rng.uniform(-0.55, 0.55)
        bearing = heading + (1.62 if alternate[j] and not low else 0.0)
        direction = sin(bearing) * X - side * cos(bearing) * Y
        fork = (
            base
            + direction * rng.uniform(0.061, 0.119)
            + Z * vigor * rng.uniform(0.061, 0.184)
        )
        if low:
            fork[1] = side * (contact + rng.uniform(0.335, 0.373))
            fork[2] = LIP + rng.uniform(0.043, 0.080)
        fork[0] = np.clip(fork[0], mesh.lo[0] + 0.080, mesh.hi[0] - 0.080)
        fork[1] = side * (contact + np.clip(side * fork[1] - contact, 0.335, 0.558))
        points = [base, base + Z * 0.035, fork - 0.027 * direction - 0.016 * Z, fork]
        mesh.rear_stems.append((j, points, 0.00178))
        tile = rng.choice(("foliar0", "foliar1", "foliar3"))
        for k in (-1, 0, 1):
            a = bearing + 1.22 * k + rng.uniform(-0.12, 0.12)
            ray = sin(a) * X - side * cos(a) * Y
            start = fork + 0.007 * ray + 0.004 * Z
            end = (
                fork
                + vigor * rng.uniform(0.098, 0.132) * ray
                + Z * rng.uniform(-0.048, 0.052)
            )
            _stem(
                mesh,
                j,
                [fork, fork + 0.002 * Z, start - 0.003 * ray, start],
                0.001,
                0.4,
                PETIOLE,
                True,
            )
            _leaflet(mesh, j, start, end, tile, rng, False, side, contact, under=True)


def _compound(mesh, j, root, tip, source, index, side, contact, rng, alternate):
    """Find the original leaf fork and re-grow all three leaflets from it."""
    leaf = source[(index != TILES.index("stalk")) & (source[:, 9] > 0)]
    mid = np.abs(np.mod(leaf[:, 6] * 8, 1) - 0.5) < 1e-4
    fork = leaf[mid & (leaf[:, 9] == PETIOLE), :3][0].astype(float)
    ends = leaf[mid & (leaf[:, 9] == 1), :3]
    tile = TILES[index[(index != TILES.index("stalk")) & (source[:, 9] > 0)][0]]
    low = fork[2] < LIP + 0.092 and side * root[1] - contact < 0.16
    if low:
        fork[2] = LIP + max(0.044, rng.uniform(0.66, 0.93) * (fork[2] - LIP))
        # Neighbouring crowns spread their low fans at different heights.
        neighbours = [
            q[2] for q in mesh.crowns if np.linalg.norm(q[:2] - fork[:2]) < 0.055
        ]
        rise = (
            np.clip(max(neighbours) + 0.092 - fork[2], 0, 0.101) if neighbours else 0.0
        )
        mesh.crowns.append(fork.copy())
    if alternate and not low:
        # Rotate the intermediate fork, keeping the physical root and tip.
        fork[:2] += rng.uniform(-0.026, 0.026, 2)
        fork[2] += rng.uniform(-0.021, 0.026)
        fork[2] = np.clip(fork[2], LIP + 0.106, mesh.hi[2] - 0.034)
        fork[0] = np.clip(fork[0], mesh.lo[0] + 0.074, mesh.hi[0] - 0.074)
        fork[1] = side * (contact + np.clip(side * fork[1] - contact, 0.062, 0.331))
    if tile == "foliar2" and (low or rng.random() < 0.55):
        tile = "foliar3"
    if low:
        fork[2] += rise
        fork[1] -= side * 0.011
    d = fork - root
    # Petioles rise through the soil before turning across the rolled lip.
    neck = root + 0.22 * d + Z * 0.017
    if side * root[1] - contact < 0.13:
        neck[1] = root[1]
        neck[2] += 0.008
    points = [root, neck, fork - d * 0.42 + Z * 0.014, fork]
    radius = rng.uniform(0.00165, 0.00235)
    if side * root[1] - contact > 0.245:
        mesh.rear_stems.append((j, points, radius))
    else:
        _stem(mesh, j, points, radius, PETIOLE)
    forward = _unit((tip - fork) * [1, 1, 0])
    left = np.cross(Z, forward)
    reach = 1.15 if low else (1.12 if side * root[1] - contact > 0.245 else 1.08)
    for end in ends:
        delta = end - fork
        if np.linalg.norm(end - tip) < 1e-5:
            end = tip
        else:
            # Vary the opening around the central leaflet, preserving its reach.
            angle = rng.uniform(1.08, 1.52) if low else rng.uniform(1.04, 1.67)
            alpha = np.sign(delta @ left) * angle
            outward = cos(alpha) * forward + sin(alpha) * left
            offset = rng.uniform(-0.011, 0.008) if low else rng.uniform(-0.031, 0.030)
            end = fork + np.linalg.norm(delta[:2]) * outward + Z * (delta[2] + offset)
            if low and side * outward[1] < -0.15:
                end[2] = LIP + rng.uniform(-0.042, 0.043)
        if low:
            end = end + rise * Z
        end = fork + (end - fork) * [reach, reach, 1.0]
        start = fork + 0.095 * (end - fork) + Z * 0.003
        _stem(
            mesh,
            j,
            [
                fork,
                fork + 0.32 * (start - fork) + Z * 0.0005,
                (fork + start) * 0.5,
                start,
            ],
            0.00108,
            0.4,
            PETIOLE,
            short=True,
        )
        _leaflet(mesh, j, start, end, tile, rng, low, side, contact)


def _bracts(mesh, j, origin, normal, radius, angle, weight):
    """Small reflexed sepals at the flower base and at a pedicel fork."""
    rays = _unit(np.cross(normal, X if abs(normal[0]) < 0.9 else Y))
    u = np.cos(angle) * rays + np.sin(angle) * np.cross(normal, rays)
    v = np.cross(normal, u)
    t = np.linspace(0, 1, (6, 3, 2)[mesh.lod] + 1)[:, None]
    s = np.linspace(-1, 1, 3)[None, :]
    axis = t[..., None] * u - (0.28 * t**2)[..., None] * normal
    width = 0.26 * (0.02 + np.sin(pi * t)) * s
    # A slight asymmetry keeps the pair at the node from looking like a collar.
    axis *= 0.86 + 0.28 * np.sin(2.2 * angle)
    xyz = origin + radius * (
        axis + width[..., None] * v + (0.14 * np.abs(width))[..., None] * normal
    )
    tile = "foliar2" if weight == 0 else "foliar3"
    mesh.grid(j, xyz, weight, tile, 0.5 + 0.5 * s, 1 - t)


def _flower(mesh, j, root, tip, normal, radius, bud, rng, weight=1.0):
    """A cupped corolla, central receptacle and filaments carrying pollen."""
    lod = mesh.lod
    if weight == 1:
        d = tip - root
        _stem(
            mesh,
            j,
            _clear_path(
                mesh,
                [root, root + 0.32 * d + Z * 0.033, tip - 0.025 * normal, tip],
                flower=True,
            ),
            0.00141,
            1,
            fuzz=640,
        )
    u = _unit(np.cross(Z, normal))
    v = np.cross(normal, u)
    radius = min(radius * 1.12, 0.017)
    offset = rng.uniform(0, tau)
    a = (offset + tau * np.arange(5) / 5 + rng.uniform(-0.09, 0.09, 5))[
        :, None, None, None
    ]
    ray = np.cos(a) * u + np.sin(a) * v
    across = np.cross(normal, ray)
    if lod < 2:
        _bracts(
            mesh, j, tip - 0.0005 * normal, normal, radius * 0.74, a + pi / 5, weight
        )
    if bud and lod == 0:
        # The green floral cup folds into the closed sepals over the junction.
        t = np.linspace(0, 1, 9)[:, None]
        theta = np.linspace(0, tau, 25)[:, None]
        outward = np.cos(theta) * u - np.sin(theta) * v
        girth = 0.118 + 0.225 * (3 - 2 * t) * t**2
        girth = girth * (1 + 0.065 * t * np.sin(5 * (theta.T - offset)))
        point = tip + radius * (
            (0.62 * t - 0.42)[..., None] * normal + girth[..., None] * outward
        )
        mesh.grid(j, point, weight, "foliar2", theta.T / tau, 1 - t)
    # Cosine spacing resolves the round outer edge at a grazing angle.
    steps = ((22 if bud else 44), 8, 3)[lod]
    t = 0.5 - 0.5 * np.cos(np.linspace(0, pi, steps + 1)[:, None])
    s = np.linspace(-1, 1, (10, 4, 2)[lod] + 1)[None, :]
    length = rng.uniform(0.9, 1.08, (5, 1, 1))
    flap = rng.uniform(-0.16, 0.15, (5, 1, 1))
    phase = rng.uniform(0, tau, (5, 1, 1))
    # One edge laps over the neighbouring petal. Unequal lobes and waviness
    # are strongest on the free margin and converge at the narrow base.
    half = 0.005 + 0.49 * (4 * t * (1 - t)) ** 0.49 * (0.63 + 0.59 * t)
    rim = 1 + 0.057 * s * np.sin(phase + 2.5 * t) + 0.024 * np.sin(phase + 13 * t)
    width = half * s * rim + 0.068 * t**1.7 * np.cos(phase)
    along = length * (0.08 + t * 0.92) + 0.047 * width * np.cos(phase)
    height = 0.05 * t + (0.15 + flap) * t**2 + 0.41 * width**2 - 0.10 * width
    height += width * (
        0.052 * np.sin(phase + 9 * t) + 0.026 * np.sin(phase + 21 * t) * s**2
    )
    if bud:
        height += 1.12 * t
        along *= 1.2 - 1.08 * t
        width *= 0.7
        # Fold narrow green sepals over the lower half of a closed bud.
        radial = 0.14 + 0.47 * np.sin(t * 1.76)
        lobe = (0.009 + 0.205 * np.sin(pi * t)) * s
        envelope = (
            radial[..., None] * ray
            + lobe[..., None] * across
            + 0.81 * t[..., None] * normal
        )
        mesh.grid(j, tip + radius * envelope, weight, "foliar0", (1 + s) * 0.5, 1 - t)
        if not lod:
            _fringe(mesh, j, tip + radius * envelope, weight, 57, 4984 + j)
    xyz = tip + radius * (
        along[..., None] * ray + width[..., None] * across + height[..., None] * normal
    )
    mesh.grid(j, xyz, weight, "petal", (1 + s) * 0.5, 1 - t)
    if bud:
        return
    theta = np.linspace(0, tau, (36, 10, 6)[lod] + 1)[:, None]
    unit = np.cos(theta) * u + np.sin(theta) * v
    phi = np.linspace(1.569, -0.55, (13, 5, 2)[lod] + 1)[:, None, None]
    dome = np.cos(phi) * unit + np.sin(phi) * normal
    mesh.grid(
        j,
        tip + 0.32 * radius * dome,
        weight,
        "bud",
        theta.T / tau,
        0.56 + 0.4 * np.sin(phi[..., 0]),
        dome,
    )
    if lod:
        return
    # Stagger the filaments so the anthers sit at different heights and angles.
    count = 20
    phase = offset + (np.arange(count) + rng.uniform(-0.22, 0.22, count)) * tau / count
    a = phase[:, None, None, None]
    ray = np.cos(a) * u + np.sin(a) * v
    across = np.cross(normal, ray)
    t = np.array([0, 0.34, 0.58, 0.65, 0.69, 0.74, 0.81, 0.88, 0.94, 0.98, 1.0])[
        :, None
    ]
    height = rng.uniform(0.21, 0.39, (count, 1, 1)) * t
    outward = 0.275 + t * rng.uniform(0.062, 0.164, (count, 1, 1))
    sweep = t**2 * rng.uniform(-0.042, 0.042, (count, 1, 1))
    center = tip + radius * (
        outward[..., None] * ray
        + sweep[..., None] * across
        + height[..., None] * normal
    )
    width = np.array(
        [0.014, 0.012, 0.011, 0.011, 0.016, 0.028, 0.036, 0.037, 0.032, 0.021, 0.004]
    )[:, None]
    width = width * rng.uniform(0.81, 1.17, (count, 1, 1))
    theta = np.linspace(0, tau, 13)[:, None]
    # Two rounded pollen sacs, separated by a shallow central crease.
    rim = 0.72 * np.cos(theta) * ray - np.sin(theta) * across
    rim *= 1 - 0.30 * np.cos(theta) ** 8
    mesh.grid(
        j, center + radius * width[..., None] * rim, weight, "bud", theta.T / tau, t
    )


def _sprig(mesh, j, points, node, root, tip, side, seed, flower):
    """Grow a secondary pedicel and either a small green berry or a hanging bud."""
    from .fruit import berry_mesh

    rng = np.random.default_rng(seed + 4096)
    origin = _curve(*points, node)
    tangent = _unit(_curve(*points, node + 0.01) - _curve(*points, node - 0.01))
    sign = 1 if points[-1][0] > root[0] else -1
    radius = rng.uniform(0.0048, 0.0072) if flower else rng.uniform(0.0068, 0.0098)
    open_flower = flower and radius > 0.00535
    if open_flower:
        radius *= 1.92
    drop = rng.uniform(0.018, 0.042)
    spread = rng.uniform(0.021, 0.036)
    t = np.arange(48)
    direction = t * pi * (3 - np.sqrt(5))
    offset = np.column_stack(
        (
            sign * (spread + 0.013 * np.cos(direction)),
            0.020 * np.sin(direction),
            -drop + 0.013 * np.sin(2.7 * direction),
        )
    )
    end = origin + offset
    lo, hi = (mesh.lo[1], mesh.hi[1]) if side > 0 else (-mesh.hi[1], -mesh.lo[1])
    end[:, 1] = side * np.clip(
        side * end[:, 1], lo + 1.7 * radius, hi - 0.34 - 1.7 * radius
    )
    end[:, 2] = np.maximum(end[:, 2], mesh.lo[2] + 3.5 * radius)
    axis = _unit(
        np.array([sign * rng.uniform(0.08, 0.36), -side * rng.uniform(0.10, 0.38), -1])
    )
    control = (
        origin + (end - origin) * [0.49, 0.55, 0.1] + Z * rng.uniform(0.001, 0.010)
    )
    if open_flower:
        axis = _unit(axis + X * sign * 0.34 - Y * side * 1.18)
    neck = end - 0.012 * axis
    line = _curve(
        origin,
        control[:, None],
        neck[:, None],
        end[:, None],
        np.linspace(0, 1, 8)[:, None],
    )
    tips = end + axis * (2.3 * radius)
    path = np.concatenate((line, tips[:, None]), axis=1)
    taps = radius * np.array([[0, 0, 0], X, -X, Y, -Y])
    rays = path[:, None] + taps[:, None]
    start = np.float32(rays[:, :, :-1].reshape(-1, 3))
    delta = np.float32(np.diff(rays, axis=2).reshape(-1, 3))
    hits = mesh.leaves.run(
        start, delta, dists=np.ones(len(start), "f4"), query="OCCLUDED"
    )
    hits = (hits >= 0).reshape(len(t), len(taps), -1)
    cost = (
        hits[:, 0].sum(axis=1)
        + 0.12 * hits.sum(axis=(1, 2))
        + 2 * hits[:, :, -1].sum(axis=1)
    )
    for c, top, r in mesh.fruit:
        if abs(c[0] - origin[0]) > 0.13:
            continue
        gap = np.linalg.norm(end[:, :2] - c, axis=1)
        cost += 9 * ((gap < r + radius + 0.008) & (tips[:, 2] < top + 0.011))
    line = _curve(
        origin,
        control[:, None],
        neck[:, None],
        end[:, None],
        np.linspace(0, 1, 40)[:, None],
    )
    cost += _bend_cost(line, 0.0025)
    choice = (cost + np.linalg.norm(offset, axis=1) * 3).argmin()
    if cost[choice] >= 4:
        return
    crown = end[choice]
    weight = node + 0.22
    _stem(
        mesh,
        j,
        [origin, control[choice], neck[choice], crown],
        0.00118,
        weight,
        node,
        fuzz=2120,
    )
    angles = (rng.uniform(0, tau) + np.arange(3) * tau / 3)[:, None, None, None]
    if mesh.lod < 2:
        _bracts(mesh, j, origin, tangent, 0.009, angles, node)
    if flower:
        _flower(mesh, j, origin, crown, axis, radius, not open_flower, rng, weight)
    else:
        kind = "greenfruit" if rng.random() < 0.78 else "whitefruit"
        vertices, indices = berry_mesh(
            crown,
            axis * 2.25 * radius,
            radius,
            kind,
            j,
            root,
            tip,
            lod=min(2, mesh.lod + 1),
            seed=seed + 4096,
        )
        vertices[:, 9] = weight
        mesh.add(vertices, indices)


def _fruit(mesh, j, root, tip, source, index, side, seed, rng):
    """Keep the common runner rooted and each fruit attached to a flexible stem."""
    from .fruit import berry_mesh

    stalk = source[index == TILES.index("stalk")]
    base = stalk[(stalk[:, 9] == 0) & (stalk[:, 2] < LIP - 0.002)]
    if len(base):
        # Only the first fruit of a truss owns the shared zero-weight runner.
        anchor = base[:, :3].mean(axis=0)
        d = root - anchor
        _stem(
            mesh,
            j,
            _clear_path(
                mesh,
                [
                    anchor,
                    anchor + 0.35 * d + 0.045 * Z,
                    root - 0.25 * d + 0.033 * Z,
                    root,
                ],
                0.061,
            ),
            0.00276,
            0,
            fuzz=1450,
        )
        angle = (rng.uniform(0, tau) + np.arange(3) * tau / 3)[:, None, None, None]
        if mesh.lod < 2:
            _bracts(mesh, j, root, _unit(d), 0.008, angle, 0)
    crown = stalk[stalk[:, 9] == 1, :3].mean(axis=0).astype(float)
    skin = source[source[:, 13] == 4]
    tile = TILES[index[source[:, 13] == 4][0]]
    axis = skin[np.isclose(skin[:, 2], skin[:, 2].min()), :3].mean(axis=0) - crown
    radius = 0.25 * np.ptp(skin[:, :2], axis=0).sum()
    if tile in ("greenfruit", "whitefruit"):
        radius *= rng.uniform(0.81, 0.98)
    axis = _unit(axis) * np.clip(np.linalg.norm(axis), 2.0 * radius, 2.8 * radius)
    # Allow for tilted shoulders and the 50 mm irrigation setback without
    # changing the physical anchor. Use identical limits at every distance.
    near, far = (mesh.lo[1], mesh.hi[1]) if side == 1 else (-mesh.hi[1], -mesh.lo[1])
    spot = side * (crown[1] + 0.36 * axis[1])
    shoulder = 1.15 * radius + 0.12 * abs(axis[1])
    crown[1] += side * (np.clip(spot, near + shoulder, far - 0.334 - shoulder) - spot)
    axis *= min(1.0, (crown[2] - mesh.lo[2] - 0.0016) / -axis[2])
    group = mesh.mature.get(tuple(root), ())
    origin = root
    # On a heavy truss the first fruit peels off before the lower fork.
    # All siblings meet at a zero-weight branch until their springs diverge.
    if len(group) > 2 and j in group[1:]:
        origin = root + np.array([0.004, -0.021 * side, -0.030])
        if j == group[1]:
            elbow = root + np.array([0.008, -0.020 * side, 0.001])
            branch = _clear_path(mesh, [root, elbow, origin + 0.013 * Z, origin], 0.023)
            _stem(mesh, j, branch, 0.00232, 0, fuzz=1450)
            if mesh.lod < 2:
                angles = (np.arange(3) * tau / 3 + seed)[:, None, None, None]
                _bracts(mesh, j, origin, _unit(origin - root), 0.013, angles, 0)
    d = crown - origin
    # A heavy ripe berry pulls the last tangent down toward its crown.
    handle = np.linalg.norm(d) * 0.32
    start = (
        origin
        + 0.46 * d * [1, 1, 0]
        - Y * side * 0.013
        + Z * rng.uniform(-0.007, 0.008)
    )
    # The middle pedicel also arches out before its fruit pulls it down.
    reach = np.sign(d[0]) if abs(d[0]) > 0.01 else rng.choice((-1, 1))
    arc = min(0.021, 0.55 * handle) * reach * rng.uniform(0.55, 1.08)
    lower = len(group) > 2 and j in group[1:]
    if lower and j == group[1]:
        start[2] += 0.26 * d[2]
        arc *= 0.44
    if tile in ("greenfruit", "whitefruit") and abs(d[0]) > 0.009:
        start += Y * side * 0.008 + Z * 0.006
        arc += reach * min(0.012, handle * 0.55)
    start += arc * X
    end = crown + handle * Z + 0.12 * d * [1, 1, 0] + 0.36 * arc * X
    points = _clear_path(mesh, [origin, start, end, crown], 0.055, arc)
    # A long truss often carries a younger fruit, bud or secondary flower.
    stage = seed % 5
    paired = len(group) >= 2 and j in group
    fork = (paired or stage != 0) and crown[2] - root[2] < -0.047
    node = (7 + seed % 7) / 24 if fork else None
    if fork and j in group[1:-1]:
        node = (11 + seed % 4) / 24
    thickness = 0.00144 + min(0.00063, 0.038 * radius)
    _stem(mesh, j, points, thickness, 1, hairs=rng, node=node)
    if node is not None:
        flower = j == group[-1] if j in group else stage >= 3
        _sprig(mesh, j, points, node, root, tip, side, seed, flower)
    mesh.add(
        *berry_mesh(
            crown,
            axis,
            radius,
            tile,
            j,
            root,
            tip,
            lod=mesh.lod,
            seed=seed,
            clustered=paired,
        )
    )


def _inner_petioles(mesh):
    """Let the inner petioles rise through gaps in the open leaves."""
    from embreex.mesh_construction import TriangleMesh
    from embreex.rtcore_scene import EmbreeScene

    if not mesh.rear_stems:
        return
    if mesh.profile is None:
        v = np.concatenate(mesh.vertices)
        f = np.concatenate(mesh.faces).reshape(-1, 3)
        tile = (v[f[:, 0], 6:8] * 8).astype(int) @ [1, 8]
        blades = f[tile != TILES.index("stalk")]
        mesh.leaves, mesh.routes = EmbreeScene(), {}
        TriangleMesh(mesh.leaves, np.ascontiguousarray(v[:, :3]), blades.astype("i4"))
    for j, points, radius in mesh.rear_stems:
        if mesh.profile is None:
            a, b, c, d = _clear_path(mesh, points, 0.054)
            mesh.poses.append((b, c))
            mesh.pose_joints.append(j)
        else:
            b, c = next(mesh.profile)
            a, d = points[0], points[-1]
        _stem(mesh, j, [a, b, c, d], radius, PETIOLE)


def _foliage(hall, part, lod, poses=None, alternate=None):
    """Grow foliage first so the later inflorescences can curve around it."""
    vertices, _ = hall.meshes[part.mesh]
    organs = hall.organs[part.begin : part.begin + part.count]
    roots = np.float32([o[1] - part.center for o in organs])
    tips = np.float32([o[2] - part.center for o in organs])
    mesh = _Patch(vertices, lod, roots, tips, organs, poses)
    side = 1 if part.center[1] > 0 else -1
    # The crop envelope extends 38 cm behind the aisle edge in factory.crops.
    contact = (side * vertices[:, 1]).max() - 0.38
    mesh.side, mesh.contact = side, contact
    front_row = min(
        side * r[1]
        for r, o in zip(roots, organs, strict=True)
        if o[0] in ("leaf", "small")
    )
    tiles = (vertices[:, 6:8] * 8).astype(int) @ [1, 8]
    if alternate is None:
        alternate = np.zeros(part.count, dtype=bool)
    shoots, runners = [], {}
    for j, (kind, _, _, normal, area) in enumerate(organs):
        selected = vertices[:, 8] == j
        source, index = vertices[selected], tiles[selected]
        seed = part.mesh * 128 + j
        rng = np.random.default_rng(seed)
        root, tip = roots[j].astype(float), tips[j].astype(float)
        if kind in ("fruit", "flower"):
            shoots.append((j, kind, normal, area, source, index, seed))
        elif kind in ("leaf", "small"):
            change = (
                alternate[j] and kind == "leaf" and side * root[1] - front_row > 0.008
            )
            if change:
                rng = np.random.default_rng(seed + 65536)
            _compound(mesh, j, root, tip, source, index, side, contact, rng, change)
            if (
                side * root[1] - front_row < 0.004
                and root[0] - tip[0] > 0.055
                and rng.random() < 0.97
            ):
                _daughter(mesh, j, root, side, contact, rng)
            elif side * root[1] - contact > 0.245:
                runners.setdefault(tuple(root), []).append(j)
        else:
            raise ValueError(f"未知植株器官 {kind}")
    for anchor, joints in runners.items():
        rng = np.random.default_rng(part.mesh * 4096 + joints[0])
        _runner(mesh, joints, np.array(anchor), side, contact, rng, alternate)
    _inner_petioles(mesh)
    return mesh, roots, tips, side, shoots


@lru_cache(maxsize=1)
def _obstacles(hall, prototype):
    """Plan all LODs against the same foliage, at rest and under estimated downwash."""
    from embreex.mesh_construction import TriangleMesh
    from embreex.rtcore_scene import EmbreeScene

    part = next(p for p in hall.parts if p.mesh == prototype)
    patch, roots, tips, side, _ = _foliage(hall, part, 0)
    v, i = patch.bind(roots, tips)
    xyz = np.ascontiguousarray(v[:, :3])
    faces = i.reshape(-1, 3).astype("i4")
    scene, swept = EmbreeScene(), EmbreeScene()
    TriangleMesh(scene, xyz, faces)

    # Only the lower leaves on the aisle side can meet a hanging fruit.
    # These alternate poses guide growth only. Runtime motion remains solely
    # the original 120 Hz joint stream, with no added wind or timed offsets.
    depth = side * xyz[:, 1]
    near = (
        (v[:, 9] > 0.39)
        & (xyz[:, 2] < 0.10)
        & (depth < (side * hall.meshes[prototype][0][:, 1]).max() - 0.18)
    )
    used, inverse = np.unique(faces[near[faces[:, 0]]].ravel(), return_inverse=True)
    joint = v[used, 8].astype(int)
    for fraction, drift, twist in (
        (0.50, 0.008, -0.10),
        (0.96, 0.010, -0.18),
        (0.96, -0.010, 0.10),
    ):
        offset = fraction * patch.push[joint] + v[used, 10:13] * twist
        offset[:, 0] += drift
        bent = np.float32(xyz[used] + v[used, 9:10] * offset)
        TriangleMesh(swept, bent, inverse.reshape(-1, 3).astype("i4"))
    return scene, swept, patch.poses, {}


def plant_mesh(hall, part, lod=0):
    """Sample one indexed crop prototype without changing its local physics IDs."""
    if not part.count or lod not in (0, 1, 2):
        raise ValueError("需要具有器官绑定的植株块，LOD 应为 0、1 或 2")
    scene, swept, poses, routes = _obstacles(hall, part.mesh)
    mesh, roots, tips, side, shoots = _foliage(hall, part, lod, poses)
    mesh.leaves, mesh.swept, mesh.routes = scene, swept, routes
    mesh.mature = {}
    for j, kind, _, _, _, index, _ in shoots:
        if kind == "fruit" and TILES.index("ripe") in index:
            mesh.mature.setdefault(tuple(roots[j]), []).append(j)
    for j, kind, normal, area, source, index, seed in shoots:
        rng = np.random.default_rng(seed)
        root, tip = roots[j].astype(float), tips[j].astype(float)
        if kind == "fruit":
            _fruit(mesh, j, root, tip, source, index, side, seed, rng)
        else:
            bud = TILES.index("bud") not in index
            _flower(
                mesh,
                j,
                root,
                tip,
                _unit(np.array(normal)),
                np.sqrt(area / pi),
                bud,
                rng,
            )
    return mesh.bind(roots, tips)


@lru_cache(maxsize=1)
def _alternative(hall, prototype):
    """Reject an alternate shoot if it would grow through a fixed flower or fruit."""
    from embreex.mesh_construction import TriangleMesh
    from embreex.rtcore_scene import EmbreeScene

    part = next(p for p in hall.parts if p.mesh == prototype)
    organs = hall.organs[part.begin : part.begin + part.count]
    alternate = np.ones(part.count, dtype=bool)
    patch, roots, tips, side, _ = _foliage(hall, part, 0, alternate=alternate)
    leaves, ids = patch.bind(roots, tips)
    # The middle level retains the original branch paths and berry shoulders.
    fixed, triangles = plant_mesh(hall, part, 1)
    faces = triangles.reshape(-1, 3)
    flowering = np.array([o[0] in ("fruit", "flower") for o in organs])
    use = flowering[fixed[faces[:, 0], 8].astype(int)]
    scene = EmbreeScene()
    TriangleMesh(scene, np.ascontiguousarray(fixed[:, :3]), faces[use].astype("i4"))
    # Exclude the back row and the common origin buried in the substrate.
    aisle = (side * hall.meshes[prototype][0][:, 1]).max() - 0.38
    near = (side * leaves[:, 1] - aisle < 0.196) & (leaves[:, 9] > 0.15)
    faces = ids.reshape(-1, 3)
    faces = faces[near[faces].any(axis=1)]
    edges = np.stack((faces, np.roll(faces, -1, axis=1)), axis=2).reshape(-1, 2)
    start, end = edges[edges[:, 0] < edges[:, 1]].T
    joint = leaves[:, 8].astype(int)
    for load, twist in ((0, 0), (0.88, -0.15), (0.88, 0.15)):
        push = patch.push[joint] * load + leaves[:, 10:13] * twist
        xyz = np.float32(leaves[:, :3] + leaves[:, 9:10] * push)
        rays = xyz[start]
        hit = scene.run(
            rays, xyz[end] - rays, dists=np.ones(len(rays), "f4"), query="OCCLUDED"
        )
        alternate[joint[start[hit >= 0]]] = False
    # Reuse the blade poses and rear petiole controls of each whole organ.
    _, _, original, _ = _obstacles(hall, prototype)
    poses = [
        b if alternate[j] else a
        for j, a, b in zip(patch.pose_joints, original, patch.poses, strict=True)
    ]
    return poses, alternate


def leaf_mesh(hall, part, lod=0, variant=1):
    """Return just the compound leaves and rooted runners for one half-metre patch layout."""
    if not part.count or lod not in (0, 1, 2) or variant not in (0, 1):
        raise ValueError("需要植株块、0 至 2 的 LOD 和 0 或 1 的叶片变体")
    if variant:
        poses, alternate = _alternative(hall, part.mesh)
    else:
        _, _, poses, _ = _obstacles(hall, part.mesh)
        alternate = None
    patch, roots, tips, _, _ = _foliage(hall, part, lod, poses, alternate)
    return patch.bind(roots, tips)
