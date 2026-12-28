"""Full-hall planting modules in local ENU metres, facing the negative Y aisle.

The tray lip is Z=0. The same crown, flower and fruit anchors feed every
screen size. Only the tessellation and subpixel details change with distance.
These are presentation assets. The simulator supplies the organ states.
"""

from functools import cache
from math import atan2, cos, floor, pi, sin, tau

import numpy as np

from .botany import TILES, PlantMesh, X, Y, Z, _curve, _flower, _leaf_uv, _tube, _unit, strawberry_blade
from .fruit import berry_mesh

SOIL = -0.006
_HANGING_CLEARANCE = 0.052
GOLDEN_ANGLE = pi * (3 - 5**0.5)
SPACING = {"strawberry": 0.20, "lettuce": 0.25, "tomato": 0.25}


def _ray(angle):
    return np.array([sin(angle), -cos(angle), 0.0])


@cache
def _samples(size, lod, detailed_edges=True, rounded=False):
    # Keep both shoulders at the farthest level. A single interior section
    # would turn each rounded leaf into a narrow diamond.
    full = size[0] if size[1] != 7 else (size[0] + 1) // 2
    rows = (full, min(10, (full + 1) // 2), 5, 4)[lod]
    cols = (size[1], 3, 3, 2)[lod]
    r = np.rint(np.linspace(0, full - 1, rows)).astype(int)
    # A uniform half-rate sample hits only the troughs of the saw teeth.
    # Keep consecutive crests and notches around the widest shoulders.
    if size[1] == 7:
        if detailed_edges and lod == 1:
            r = np.arange(full)
            # A folded shoulder needs an intermediate sample between
            # the midrib and each notch. Use the outer (69%) section:
            # the inner one leaves a long chord across the rolled edge.
            if rounded:
                return np.ix_(2 * r, [0, 1, 3, 5, 6])
        r = np.arange(size[0]) if detailed_edges and lod == 0 else 2 * r
    c = np.rint(np.linspace(0, size[1] - 1, cols)).astype(int)
    return np.ix_(r, c)


@cache
def _probe_edges(rows, cols):
    """Trace the silhouette and both diagonals of each cell at every level."""
    grid = np.arange(rows * cols).reshape(rows, cols)
    probes = []
    for lod, rounded in ((0, False), (1, False), (1, True), (2, False), (3, False)):
        p = grid[_samples(grid.shape, lod, rounded=rounded)]
        for a, b in ((p[:-1], p[1:]), (p[:, :-1], p[:, 1:]), (p[:-1, :-1], p[1:, 1:]), (p[:-1, 1:], p[1:, :-1])):
            probes.append(np.column_stack((a.ravel(), b.ravel())))
    return np.unique(np.concatenate(probes), axis=0).T


@cache
def _blade_probes(shape):
    blocks = []
    grid = np.arange(np.prod(shape)).reshape(shape)
    for lod, rounded in ((0, False), (1, False), (1, True), (2, False), (3, False)):
        p = grid[_samples(shape, lod, rounded=rounded)]
        a, b, c, d = p[:-1, :-1], p[:-1, 1:], p[1:, :-1], p[1:, 1:]
        for tri in ((a, b, d), (a, d, c)):
            blocks.append(np.stack(tri, axis=-1).reshape(-1, 3))
    return np.concatenate(blocks).astype("i4")


class _Trusses:
    """Reserve the actual berries, blossoms and pedicels before placing leaves."""

    def __init__(self, meshes, flowers, buds, berries):
        from embreex.mesh_construction import TriangleMesh
        from embreex.rtcore_scene import EmbreeScene

        mesh = meshes[0]
        v = np.concatenate(mesh.vertices)
        faces = np.concatenate(mesh.faces).reshape(-1, 3)
        tile = np.floor(v[:, 6:8] * 8) @ [1, 8]
        stalk = tile == TILES.index("stalk")
        # Leave room for leaf thickness, the coarser mesh and small deformations.
        xyz = v[:, :3] + v[:, 3:6] * np.where(stalk, 0.0032, 0.0024)[:, None]
        self.lower, self.upper = xyz.min(axis=0), xyz.max(axis=0)
        # Include the actual coarser shapes too. Per-surface bounds leave
        # free space between trusses where the leaf interior can be reduced.
        parts = [part for level in meshes for part in level.vertices]
        starts = np.cumsum([0] + [len(part) for part in parts[:-1]])
        positions = np.concatenate([part[:, :3] for part in parts])
        self.part_lo = np.minimum.reduceat(positions, starts) - .0032
        self.part_hi = np.maximum.reduceat(positions, starts) + .0032
        self.limits = [(np.asarray(f["center"]), 0.023) for f in flowers]
        self.limits.extend((p, 0.012) for p in buds)
        self.limits.extend((np.asarray(b["center"]), 0.020) for b in berries)
        self.scene = EmbreeScene()
        TriangleMesh(self.scene, np.ascontiguousarray(xyz, dtype="f4"), faces.astype("i4"))
        self.importance = np.where(stalk[faces[:, 0]], 0.45, 8.0)

        # The large triangles of the distant leaf can contain an entire
        # pedicel, including its cross section, between two sample edges.
        branch = faces[stalk[faces[:, 0]] & (v[faces[:, 0], 9] > 0.1)]
        edges = np.stack((branch, np.roll(branch, 1, axis=1)), axis=2).reshape(-1, 2)
        indices = np.unique(np.sort(edges, axis=1), axis=0)
        # The coarsest blossom or berry can cut across a broad leaf cell
        # even when the inflated near mesh and its probe edges are clear.
        far = meshes[-1]
        fv = np.concatenate(far.vertices)
        ff = np.concatenate(far.faces).reshape(-1, 3)
        ft = np.floor(fv[ff[:, 0], 6:8] * 8) @ [1, 8]
        organs = ff[(fv[ff[:, 0], 13] == 4) | (ft == TILES.index("petal"))]
        edges = np.stack((organs, np.roll(organs, 1, axis=1)), axis=2).reshape(-1, 2)
        outer = np.unique(np.sort(edges, axis=1), axis=0)
        self.organ_start = len(indices)
        self.ends = np.concatenate((v[indices, :3], fv[outer, :3]))
        self.lo = self.ends.min(axis=1)
        self.hi = self.ends.max(axis=1)

    def clear_for_lod(self, xyz):
        lo, hi = xyz.min(axis=(0, 1)), xyz.max(axis=(0, 1))
        return not ((hi >= self.part_lo) & (lo <= self.part_hi)).all(axis=1).any()

    def crosses(self, blade, shape, *, organs_only=False):
        from embreex.mesh_construction import TriangleMesh
        from embreex.rtcore_scene import EmbreeScene

        overlap = (self.hi >= blade.min(axis=0)) & (self.lo <= blade.max(axis=0))
        if organs_only:
            overlap[:self.organ_start] = False
        edges = self.ends[overlap.all(axis=1)]
        if not len(edges):
            return False
        scene = EmbreeScene()
        TriangleMesh(scene, np.ascontiguousarray(blade, dtype="f4"), _blade_probes(shape))
        a, b = edges.transpose(1, 0, 2)
        return (scene.run(np.ascontiguousarray(a, dtype="f4"), np.ascontiguousarray(b - a, dtype="f4"),
                          dists=np.full(len(edges), .999, "f4"), query="OCCLUDED") >= 0).any()

    def cost(self, poses, grid):
        a, b = _probe_edges(*grid)
        start = np.ascontiguousarray(poses[:, a].reshape(-1, 3), dtype="f4")
        delta = np.ascontiguousarray(poses[:, b].reshape(-1, 3) - start, dtype="f4")
        hits = self.scene.run(start, delta, dists=np.ones(len(start), "f4"), query="INTERSECT")
        score = np.where(hits < 0, 0.0, self.importance[hits]).reshape(len(poses), -1)
        penalty = score.max(axis=1) + 0.045 * score.sum(axis=1)
        if len(poses) > 4:
            viable = np.flatnonzero(penalty < penalty.min() + 4)
        else:
            viable = np.arange(len(poses))
        points = poses[viable]
        # Also sample the broad cells of the two distant leaves. A tiny
        # blossom can lie entirely inside a coarse triangle.
        coarse = np.arange(np.prod(grid)).reshape(grid)[_samples(grid, 2)]
        left = points[:, coarse[:, :-1].ravel()]
        right = points[:, coarse[:, 1:].ravel()]
        samples = np.concatenate((points, (left + right) * 0.5), axis=1)
        for center, radius in self.limits:
            # Leave the pollen dome and its approach clear even if a whole
            # petal would fit inside an unusually wide cell.
            r2 = np.sum((samples - center) ** 2, axis=2).min(axis=1)
            penalty[viable] += 8.0 * np.maximum(0, 1 - r2 / radius**2)
        return penalty


class _Canopy:
    """Soft clearance against unfolded mid-surfaces in this planting module."""

    def __init__(self):
        self.panels = []
        # A coarse sheet follows the folds without scoring teeth or veins.
        grid = np.arange(11 * 5).reshape(11, 5)
        a, b, c, d = grid[:-1, :-1], grid[:-1, 1:], grid[1:, :-1], grid[1:, 1:]
        self.faces = np.stack((a, b, d, a, d, c), axis=-1).reshape(-1, 3)
        edges = np.stack((self.faces, np.roll(self.faces, 1, axis=1)), axis=2).reshape(-1, 2)
        self.edges = np.unique(np.sort(edges, axis=1), axis=0).T

    def crosses(self, shape, best):
        from embreex.mesh_construction import TriangleMesh
        from embreex.rtcore_scene import EmbreeScene

        grid = np.arange(np.prod(shape)).reshape(shape)
        rows = np.rint(np.linspace(0, shape[0] - 1, 11)).astype(int)
        self.sample = grid[np.ix_(rows, [0, 1, 3, 5, 6])].ravel()
        if not self.panels:
            return False
        sheets = np.stack(self.panels)
        lo, hi = sheets.min(axis=1), sheets.max(axis=1)
        if not np.any(np.all((lo < best.max(axis=0)) & (hi > best.min(axis=0)), axis=1)):
            return False
        xyz = sheets.reshape(-1, 3)
        faces = self.faces + np.arange(len(sheets))[:, None, None] * sheets.shape[1]
        self.scene = EmbreeScene()
        TriangleMesh(self.scene, np.ascontiguousarray(xyz, dtype="f4"), faces.reshape(-1, 3).astype("i4"))
        return self.cost(best[None])[0] > 0.

    def add(self, best):
        self.panels.append(best[self.sample])

    def cost(self, poses, overhang=0.):
        a, b = self.edges
        grid = poses[:, self.sample]
        start = np.ascontiguousarray(grid[:, a].reshape(-1, 3), dtype="f4")
        delta = np.ascontiguousarray(grid[:, b].reshape(-1, 3) - start, dtype="f4")
        hits = self.scene.run(start, delta, dists=np.ones(len(start), "f4"), query="INTERSECT")
        # Count distinct neighbours and crossed edges. Repeated rays
        # through the same folded tip count less.
        panels = np.sort(hits.reshape(len(poses), -1) // len(self.faces), axis=1)
        contacts = np.count_nonzero(np.diff(panels, axis=1, prepend=-1), axis=1)
        # A raised fruit truss leaves little room to escape sideways.
        # Prefer clearing more neighbours when the shoot can hang freely.
        reach = min(1., overhang / _HANGING_CLEARANCE)
        return (.085 + .14 * reach) * contacts + (.057 + .008 * reach) * (panels >= 0).sum(axis=1)


_SEAM_SLOPE = .16
_SEAM_HEIGHT = .026


def _corner_cost(tips, side, edge):
    """Keep the low terminal leaflet over the exposed front corner."""
    inward = np.maximum(0., edge - .006 - side * tips[:, 0])
    behind = np.maximum(0., tips[:, 1] - .14)
    raised = np.maximum(0., tips[:, 2] - .02)
    return 30 * (inward + behind + raised)


def _fan_cost(tip, ray, lateral):
    """Score the actual tip bearing after the shelf has compressed the blade."""
    forward = tip @ ray
    turn = np.abs(np.arctan2(tip[:, 0] * ray[1] - tip[:, 1] * ray[0], forward))
    # A terminal turn carries both side blades with it. The short lateral
    # stalks can flex, but should not pivot across the central midrib.
    if lateral:
        return .40 * turn + 7 * np.maximum(0., turn - .23)**2
    return .16 * turn**2


def _fit_blade(xyz, half, depth, overhang, height, trusses, canopy, sheltered, corner=False, raised=False,
               lateral=0):
    """Keep a whole blade curved at the slot, upright and supply pipe."""
    anchor = xyz[0, xyz.shape[1] // 2].copy()
    span = xyz - anchor
    # Adjacent strawberry modules share a seam. Fit the unfolded blade
    # around its petiolule before scoring fruit and neighbour clearance.
    # Leave room for the shell and raised midrib at every detail level.
    module = canopy is not None and half in (.125, .25)
    edge = half - .001 if module else half + .044
    rear = depth - .001 if module else depth + .026
    lo = np.array([-edge, -overhang + 0.001, -0.086])
    hi = np.array([edge, rear, height - 0.001])
    if sheltered:
        # The basal fan stays behind the feed line. A small positive
        # stand-off above the rim also clears the top of that pipe.
        lo[1:] = .083, .006
        if module and half == .25:
            if anchor[0] < 0:
                lo[2] = .020
                if corner:
                    span[..., 2] *= .48
            elif corner:
                # The lower fan of this tray passes under the next one.
                # Keep the upper fan free to meet the same seam from above.
                edge = hi[0] = half + .035
    elif raised:
        # When avoiding a neighbour, turn a high fan sideways before
        # letting its tips descend to the same height as the supply pipe.
        lo[2] = .64 * anchor[2]
    elif xyz[..., 2].min() < 0.022 and xyz[..., 1].min() < 0.082:
        # Rotate the hanging blade above the lip. Lifting it by sample
        # index would fold the closely spaced rows at the tip backwards.
        across = _unit(np.cross(Z, span[-1, xyz.shape[1] // 2]))
        forward = np.cross(across, Z)
        a = np.linspace(0, 1.32, 17)[:, None, None]
        s, c = np.sin(a), np.cos(a)
        along, z = span @ forward, span[..., 2]
        turn = (along * (c - 1) - z * s)[..., None] * forward + (along * s + z * (c - 1))[..., None] * Z
        trial = xyz + turn
        floor_z = 0.022 + 3.35 * np.minimum(0, trial[..., 1] + 0.006)
        penalty = np.maximum(0, floor_z - trial[..., 2]).max(axis=(1, 2))
        span += turn[np.argmin(penalty + a.ravel() * 0.001)]
    # A shoot on the seam can open sideways behind a post. Try the cheapest
    # turn first. Only test additional pitch angles on intersecting blades.
    paths, cost, scales = _turns(span, anchor, half, lo, hi, np.zeros(1))
    tip = -(xyz.shape[1] // 2 + 1)
    if canopy:
        ray = _unit(span[-1, xyz.shape[1] // 2] * [1, 1, 0])
        cost += _fan_cost(paths[:, tip] - anchor, ray, lateral)
    if sheltered:
        # A broad leaflet can fit more easily by pivoting all the way
        # back into the tray. Keep the outward blade over the front corner.
        aim = span[-1, xyz.shape[1] // 2]
        if aim[0] * anchor[0] > 0 and aim[1] < 0:
            cost += 7 * np.maximum(0., paths[:, tip, 1] - anchor[1])
            cost += 7 * np.maximum(0., np.sign(anchor[0]) * (anchor[0] - paths[:, tip, 0]))
        if corner:
            cost += _corner_cost(paths[:, tip], np.sign(anchor[0]), edge)
    pick = cost.argmin()
    best = paths[pick]
    crowded = canopy and canopy.crosses(xyz.shape[:2], best)
    fruit = (trusses and (best.min(axis=0) < trusses.upper).all() and
             (best.max(axis=0) > trusses.lower).all() and trusses.cost(best[None], xyz.shape[:2])[0])
    if fruit or crowded:
        elevations = np.array([0, -.06, .06, -.12, .12, -.25, .25, -.40, .40, -.65, .65, -.93, .93])
        low = best[:, 2].min()
        paths, cost, scales = _turns(span, anchor, half, lo, hi, elevations)
        if canopy:
            cost += _fan_cost(paths[:, tip] - anchor, ray, lateral)
        if sheltered:
            # A slight overlap is preferable to exposing a whole tray end.
            cost += .9 * np.linalg.norm(paths[:, tip] - best[tip], axis=1) / .1
            if corner:
                cost += _corner_cost(paths[:, tip], np.sign(anchor[0]), edge)
        if low < 0:
            # Keep a hanging trifoliate over the lip whenever a clear pose
            # exists there, instead of lifting all lower blades into a row.
            cost += 0.52 * np.clip((paths[:, :, 2].min(axis=1) - low) / 0.045, 0, 1)
        if crowded:
            cost += canopy.cost(paths, overhang) * (.22 if sheltered else 1.)
            if 0 < low and anchor[2] < .072 and anchor[1] >= .10:
                cost += .25 * np.abs(paths[:, :, 2].mean(axis=1) - best[:, 2].mean()) / .05
        if fruit:
            cost += trusses.cost(paths, xyz.shape[:2])
        elif trusses:
            # Avoid testing the entire lattice when the preferred pose is clear.
            rank = np.argsort(cost, kind="stable")
            # Include the original clear pose even if it overlaps several leaves.
            preferred = np.unique(np.append(rank[:6], pick))
            checked = cost[preferred] + trusses.cost(paths[preferred], xyz.shape[:2])
            cost.fill(np.inf)
            cost[preferred] = checked
        pick = cost.argmin()
        best = paths[pick]
        # A tightly packed fan may have no pose clear of every thin
        # stalk. Prefer keeping the petals and fruit clear in that case.
        if trusses and (raised or overhang >= _HANGING_CLEARANCE) and trusses.crosses(best, xyz.shape[:2]):
            clear_organs = None if trusses.crosses(best, xyz.shape[:2], organs_only=True) else pick
            for alt in np.argsort(cost, kind="stable")[1:40]:
                if cost[alt] > cost[pick] + 3.2:
                    break
                if not trusses.crosses(paths[alt], xyz.shape[:2]):
                    clear_organs = alt
                    break
                if clear_organs is None and not trusses.crosses(paths[alt], xyz.shape[:2], organs_only=True):
                    clear_organs = alt
            if clear_organs is not None:
                pick = clear_organs
                best = paths[pick]
    if canopy:
        canopy.add(best)
    return best.reshape(xyz.shape), scales[pick]


def _turns(span, anchor, half, lo, hi, elevations):
    """Bound rotations of the blade as a whole, leaving its petiolule attached."""
    angles = np.array([0, -.25, .25, -.55, .55, -.86, .86, -1.22, 1.22, -1.65, 1.65, -2.1, 2.1])
    if len(elevations) > 1:
        # Try a small sidestep between two neighbouring blades before
        # breaking the spread of the trifoliate to get around a neighbour.
        angles = np.r_[angles, -.12, .12]
    s, c = np.sin(angles), np.cos(angles)
    turns = np.tile(np.eye(3), (len(angles), 1, 1))
    turns[:, 0, 0], turns[:, 0, 1], turns[:, 1, 0], turns[:, 1, 1] = c, s, -s, c
    tangent = span[-1, span.shape[1] // 2]
    direction = _unit(tangent * [1, 1, 0])
    a = elevations[:, None]
    s, c = np.sin(a), np.cos(a)
    points = span.reshape(-1, 3)
    along, z = points @ direction, points[:, 2]
    rise = (along * (c - 1) - z * s)[..., None] * direction + (along * s + z * (c - 1))[..., None] * Z
    paths = ((points + rise)[:, None] @ turns).reshape(-1, len(points), 3)
    upper = (hi - anchor) / np.maximum(1e-9, paths.max(axis=1))
    lower = (anchor - lo) / np.maximum(1e-9, -paths.min(axis=1))
    limit = np.minimum(1.0, np.minimum(upper, lower))
    sloped = half == .25 and hi[0] < half
    if sloped:
        limit[:, 0] = 1.
    gap = 0.067 if half < 0.19 else 0.041
    front = 0.092 if half < 0.19 else 0.078
    near = paths[:, :, 1] * limit[:, 1:2] + anchor[1] < front
    if near.any():
        x = np.where(near, paths[:, :, 0], 0)
        if abs(anchor[0]) < half - gap - 0.005:
            limit[:, 0] = np.minimum(limit[:, 0], (half - gap - anchor[0]) / np.maximum(1e-9, x.max(axis=1)))
            limit[:, 0] = np.minimum(limit[:, 0], (half - gap + anchor[0]) / np.maximum(1e-9, -x.min(axis=1)))
        else:
            limit[:, 1] = np.minimum(limit[:, 1], (anchor[1] - front) / np.maximum(1e-9, -paths[:, :, 1].min(axis=1)))
    if lo[2] < 0 and anchor[2] > 0.023 and paths[:, :, 2].min() + anchor[2] < 0.022:
        # The turn around a post may bring a hanging tip back over the pipe.
        y = paths[:, :, 1] * limit[:, 1:2] + anchor[1]
        floor_z = 0.022 + 3.35 * np.minimum(0, y + 0.006)
        lower = (anchor[2] - floor_z) / np.maximum(1e-9, -paths[:, :, 2])
        limit[:, 2] = np.minimum(limit[:, 2], lower.min(axis=1))
    if sloped:
        # Match the right face of one cell to the left face of the next.
        # The sloping plane lets leaves overlap in plan without crossing
        # in 3D. Use final heights, after the upright and pipe constraints.
        z = anchor[2] + paths[:, :, 2] * limit[:, 2:3]
        center = _SEAM_SLOPE * (z - _SEAM_HEIGHT) - anchor[0]
        x = paths[:, :, 0]
        right = (hi[0] + center) / np.maximum(1e-9, x)
        left = (-lo[0] - center) / np.maximum(1e-9, -x)
        limit[:, 0] = np.minimum(limit[:, 0], np.minimum(left, right).min(axis=1))
    distortion = (1 - limit) ** 2 / np.maximum(0.02, limit)
    if hi[0] < half:
        # Prefer turning a broad blade to compressing it at the seam.
        distortion[:, 0] *= 2.
    cost = (0.19 * abs(angles) + 0.32 * abs(a)).ravel() + distortion.sum(axis=1)
    poses = anchor + paths * limit[:, None]
    if half == .25 and hi[0] > half and lo[1] == .083:
        # Curl the terminal leaflet beneath the opposite 20 mm shoulder.
        # The ceiling is affine, so coarse triangles stay below it too.
        x, z = poses[:, :, 0], poses[:, :, 2]
        delta = z - anchor[2]
        # The fork can be much lower in a sparse crown. Aim at a fixed
        # clearance above the soil and keep the arch within both planes.
        slope = (anchor[2] - .008) / (hi[0] - anchor[0])
        base = anchor[2] - slope * (x - anchor[0])
        ceiling = .017 + .20 * (half - x)
        up = (ceiling - base) / np.maximum(1e-9, delta)
        down = (base - lo[2]) / np.maximum(1e-9, -delta)
        scale = np.clip(np.minimum(up, down).min(axis=1, keepdims=True), 0., .15)
        z[:] = base + scale * delta
        limit[:] = 1.
    return poses, cost, limit


# Positions along the four scanned laminae, in normalised V from tip
# to petiole. On each side, two sections cross the major veins at 31%
# and 69% of the half width.
_RIBS = {
    "foliar0": ((.081, .177, .309, .435, .565, .719, .847), (.053, .201, .315, .425, .555, .687),
                (.123, .245, .365, .499, .637, .761, .865), (.081, .165, .255, .363, .489, .635, .771)),
    "foliar1": ((.143, .267, .413, .571, .725, .851), (.127, .287, .421, .583, .755),
                (.175, .313, .463, .607, .749, .869), (.115, .211, .325, .463, .613, .771)),
    "foliar2": ((.139, .315, .459, .607, .745, .861), (.077, .211, .325, .467, .621, .779),
                (.091, .249, .377, .499, .643, .765, .869), (.043, .163, .373, .507, .647, .781)),
    "foliar3": ((.225, .369, .519, .665), (.083, .263, .379, .529),
                (.197, .335, .495, .655, .805), (.095, .239, .373, .529, .701)),
}


# Where the scanned secondaries reach the left and right edges of each
# texture. Register these to teeth without stretching the whole blade.
_MARGIN_V = {
    "foliar0": ((.022, .143, .242, .417, .612, .824), (.098, .189, .304, .406, .491, .674, .818)),
    "foliar1": ((.112, .215, .332, .472, .649, .799), (.088, .230, .386, .474, .655, .824)),
    "foliar2": ((.061, .152, .232, .337, .435, .526, .696, .793), (.106, .193, .326, .419, .499, .643, .756)),
    "foliar3": ((.096, .195, .310, .392, .594, .777), (.078, .184, .293, .427, .577, .779)),
}


def _tooth_uv(tile, side, v):
    ends = np.asarray(_MARGIN_V[tile][int(side > 0)])
    peaks = v[-3:0:-4]
    distance = abs(peaks[:, None] - ends)
    # Only snap mutual nearest neighbours. Two thin veins can approach
    # one tooth, and a broad gap in a scan can span several smaller teeth.
    i = distance.argmin(axis=1)
    keep = distance.argmin(axis=0)[i] == np.arange(len(peaks))
    return np.interp(v, np.r_[0., peaks[keep], 1.], np.r_[0., ends[i[keep]], 1.])


def _pads(tile, side, j, v):
    centers = _RIBS[tile][j - 1 + (2 if side == 1 else 0)]
    distance = np.abs(v[:, None] - centers).min(axis=1)
    return 0.32 - np.exp(-(distance / 0.027)**2)


def _leaf_width(f, shape, lateral, side):
    """Half width of an obovate leaflet, from its short stalk to the apical tooth."""
    # The outer half of a lateral leaflet opens earlier than the half next
    # to the terminal blade. A central leaflet has a broad, centred wedge.
    outer = lateral * side
    shoulder = (4 * f * (1 - f)) ** (.46 + .065 * shape)
    shoulder *= 1 + (.35 + .20 * shape) * (f - .5)
    neck = np.minimum(1., f / (.34 + .035 * shape - .075 * outer))
    base = .37 + .63 * neck * (2 - neck)
    return .008 + shoulder * base * (1 + .24 * outer * (1 - f)**2)


def _folds(xyz, row, shape, lateral, droop, tile):
    """Roll the two halves of a blade around its curved midrib.

    The scaffold already has the bent vein and its primary twist. Half rows
    round the crenations. Arc-length sections keep the shoulders broad while
    changing the inclination, rather than stretching triangles vertically.
    """
    n = len(row) * 2 - 1

    def refine(a):
        mid = np.empty((n, 3))
        mid[::2] = a
        mid[1::2] = (a[:-1] + a[1:]) * 0.5
        mid[1::2] -= (np.diff(np.gradient(a, axis=0), axis=0)) * 0.125
        return mid

    center = refine(xyz[:, 2])
    along = _unit(center[-1] - center[0])
    cross = refine(xyz[:, 3] - xyz[:, 1])
    up = _unit(np.cross(along, cross))
    right = _unit(np.cross(up, along))
    t = np.linspace(0, 1, n)
    f = np.interp(t, t[::2], row.ravel())
    # Resolve the last teeth on the rounded cap instead of connecting
    # the last wide section directly to a point with two long chords.
    f = .22 * f + .78 * (1 - (1 - t)**1.36)
    high = np.sin(pi * f)
    # Parameterize cross sections on the chord so a sharp bend never
    # sends the margin through a preceding row.
    length = np.linalg.norm(center[-1] - center[0])
    center += (length * f - (center - center[0]) @ along)[:, None] * along
    # Let the tip turn back independently of the main arch. Keep both
    # attachment and tip fixed, and leave low rosette leaves more open.
    free = np.clip((center[0, 2] - .035) / .07, 0., 1.)
    bend = high * (.031 + .038 * np.sin(tau * f + 4.7 * shape))
    center += (length * free * bend)[:, None] * up
    turn = .20 * lateral + .23 * sin(6.8 * shape)
    angle = turn * (.30 + .70 * high) + .18 * np.sin(5.8 * f + 3.4 * shape)
    angle += free * high * .19 * np.sin(8.3 * f + 5.1 * shape)
    # Limit the combined bank of the scaffold and its lateral fold. A
    # nearly vertical shoulder folds back on itself when laid over a seam.
    bank = np.arctan2(right[:, 2], up[:, 2])
    limit = .54 if center[0, 2] < .05 else 1.04
    angle = limit * np.tanh((bank + angle) / limit) - bank
    s, c = np.sin(angle)[:, None], np.cos(angle)[:, None]
    right, up = c * right + s * up, c * up - s * right

    # Fit the smooth outline through the original maximum span. The width
    # must still be evaluated at every half row near the tip and the base.
    extent = 0.5 * np.linalg.norm(xyz[::2, -1] - xyz[::2, 0], axis=1)
    # Leave about two percent of the original span for the added folds
    # so the corrugation does not introduce extra lamina area.
    radius = extent.max() * (.94 if droop else 1.)
    # Stagger the two sets of serrations, keeping the leaf tip and base fixed.
    # Secondary veins emerge at different heights on the midrib. At the
    # shoulder they run obliquely towards a tooth and then fan out.
    wave = 0.25 * tau * np.arange(n)
    skew = .32 * high * np.sin(7 * t + 2 * shape)
    lead = (.035 + .008 * sin(7.3 * shape)) * high
    rise = 0.5 + 0.5 * np.sin(5.3 * f + 3.7 * shape)
    opening = 0.26 + 0.24 * rise + 0.088 * cos(9.1 * shape)
    curl = (0.53 + 0.51 * (1 - rise) + 0.22 * sin(5.6 * shape)) * (0.49 + 0.51 * high)
    # A steeper midrib flattens across the shoulder before rolling over
    # at the margin. Integrate the angle over the same blade half-width.
    opening += free * (.10 + .12 * rise)
    curl += free * high * (.29 + .14 * rise)
    # Side veins run forward. Between neighbouring veins the tissue billows
    # up in a rounded pad. A narrow groove terminates at each tooth.
    # Limit the relief by vein spacing as well as width, so neighbouring
    # pads cannot double back on a wide, strongly curved shoulder.
    spacing = np.gradient(f)
    cuts = np.array([0.0, 0.31, 0.69, 1.])
    sweep = lead[:, None] * (1. - (1. - cuts)**1.4)
    out = np.empty((n, 7, 3))
    out[:, 3] = center
    u = .5 * (np.r_[-cuts[:0:-1], cuts][None, :] + 1)
    u, v = _leaf_uv(u, 1 - f[:, None] - np.c_[sweep[:, :0:-1], sweep], shape)
    u = np.broadcast_to(u, v.shape).copy()
    for side in (-1, 1):
        point = center.copy()
        width = radius * _leaf_width(f, shape, lateral, side)
        taper = np.minimum(np.minimum(1., width / .003), (1 - f) * 12)
        relief_scale = np.minimum(width, 13.0 * length * spacing)
        texture_side = side if u[0, -1] > .5 else -side
        edge = 3 + 3 * side
        v[:, edge] = _tooth_uv(tile, texture_side, v[:, edge])
        phase = wave + side * skew + .24 * high * np.sin(12 * f + 3 * shape)
        groove = (.5 + .5 * np.cos(phase)) ** 2
        depth = (.116 + .028 * sin(11 * shape) + .026 * np.cos(17 * f + 4 * shape + side))
        depth *= np.minimum(1., (f / .35)**2)
        for j, reach in enumerate(cuts[1:], 1):
            a = 0.5 * (reach + cuts[j - 1])
            tilt = opening - curl * a**1.6 + side * 0.12 * np.sin(4.2 * f + shape)
            tilt *= taper
            ray = right * (side * np.cos(tilt))[:, None] + up * np.sin(tilt)[:, None]
            r = width * (reach - cuts[j - 1])
            point += ray * r[:, None]
            advance = sweep[:, j] * length
            if j == 3:
                # The tooth leans towards the apex, with a longer outer
                # flank and a short return into the next incision.
                advance += length * spacing * high**.35 * (.16 * np.sin(phase) - .28 * groove * f)
            # Cut the scan at the incision too. Keeping U constant on the
            # whole edge would stretch even fine veins into a sawtooth.
            cut = depth * groove * reach**4
            u[:, 3 + side * j] -= .5 * texture_side * cut
            margin = width * cut
            if j < 3:
                # Use the same longitudinal coordinate as the surface.
                pads = _pads(tile, texture_side, j, v[:, 3 + side * j])
                # Creases follow the measured secondary veins. Let each
                # side pucker unevenly without disturbing the tooth outline.
                swell = .84 + .16 * np.sin(16 * f + 7 * shape + side)
                fold = (.074 if j == 1 else .091) * swell * pads * high**.5
            else:
                channel = (.5 - .5 * np.cos(phase))**2
                fold = (.4 - channel) * .044
                fold *= 0.92 + 0.22 * np.sin(10 * f + shape * 11 + side)
            fold += (.067 + .031 * free) * np.sin(15 * f + 4 * shape + side) * reach**4
            relief = relief_scale * fold * high**0.5
            out[:, 3 + side * j] = point + along * advance[:, None] - ray * margin[:, None] + up * relief[:, None]
    return out, f[:, None], u, v


@cache
def _shell_layout(rows, cols, skipped):
    """Bridge alternate interior sections, keeping every tooth on both margins."""
    grid = np.arange(rows * cols).reshape(rows, cols)
    keep = np.ones_like(grid, dtype=bool)
    keep[list(skipped), 1:-1] = False
    triangles = []
    row = 0
    while row < rows - 1:
        bridge = row + 1 in skipped
        end = row + (2 if bridge else 1)
        a, b = grid[row], grid[end]
        if bridge:
            left, right = grid[row + 1, [0, -1]]
            triangles.extend(((a[0], left, a[1]), (left, b[1], a[1]), (left, b[0], b[1]),
                              (a[-1], a[-2], right), (right, a[-2], b[-2]), (right, b[-2], b[-1])))
        for j in range(int(bridge), cols - 1 - int(bridge)):
            triangles.extend(((a[j], b[j], b[j + 1]), (a[j], b[j + 1], a[j + 1])))
        row = end
    remap = np.cumsum(keep, dtype="<u4") - 1
    return keep.ravel(), remap[np.ravel(triangles)]


def _thin_shell(front, back, faces, rows, cols):
    """Only collapse interior points within 0.75 mm of the bend-weight chord."""
    weights = front[:, 9].reshape(rows, cols)[:, 1:-1]
    t = (weights[1:-1:2] - weights[:-2:2]) / (weights[2::2] - weights[:-2:2])
    interior = np.stack((front[:, :3], back[:, :3])).reshape(2, rows, cols, 3)[:, :, 1:-1]
    a, b, c = interior[:, :-2:2], interior[:, 1:-1:2], interior[:, 2::2]
    delta = b - a - t[..., None] * (c - a)
    skip = np.flatnonzero((delta ** 2).sum(axis=3).max(axis=(0, 2)) <= .00075 ** 2) * 2 + 1
    if not len(skip):
        return front, back, faces
    keep, reduced = _shell_layout(rows, cols, tuple(skip))
    top, bottom = front[keep], back[keep]
    # A strongly curved blade may need a different diagonal. Keep the
    # original tessellation whenever a new triangle turns inside out.
    for sheet, sign in ((top, 1), (bottom, -1)):
        a, b, c = sheet[reduced.reshape(-1, 3), :6].transpose(1, 0, 2)
        area = np.cross(b[:, :3] - a[:, :3], c[:, :3] - a[:, :3])
        if (sign * (area * (a[:, 3:] + b[:, 3:] + c[:, 3:])).sum(axis=1) <= 0).any():
            return front, back, faces
    return top, bottom, reduced


def _midrib(mesh, joint, xyz, weight, thickness, section_axis):
    """A narrow raised rib on the shaded face follows the blade's full bend."""
    center = xyz.shape[1] // 2
    spine = xyz[:, center]
    along = np.gradient(spine, axis=0)
    outward = _unit(np.cross(xyz[:, -1] - xyz[:, 0], along))
    side = _unit(np.cross(outward, along))
    t = np.linspace(0., 1., len(spine))
    # The shoulders enter the lamina. Taper before the narrow terminal tooth.
    width = 0.00014 + 0.00054 * (1 - t)
    rise = thickness * (0.5 + 0.3 * np.sin(pi * t))
    bottom = spine - section_axis * rise[:, None]
    spread = side * width[:, None]
    foot = bottom - (0.35 * thickness) * outward
    crest = bottom + 0.63 * width[:, None] * outward
    rib = np.stack((foot - spread, crest, foot + spread), axis=1)
    mesh.grid(joint, rib[1:-2], weight[1:-2, center, None], "stalk", t[1:-2, None],
              np.array([[0.28, 0.50, 0.72]]))


class _Crop:
    def __init__(self, length, depth, overhang, height, detailed_edges):
        self.detailed_edges = detailed_edges
        self.half, self.depth = length / 2, depth
        self.overhang, self.height = overhang, height
        self.compactness = 0.
        self.setback = 0.
        # One span per selectable organ in each LOD. The reference axes
        # and blossom anchors stay identical when a branch is not shown.
        self.spans = {key: [] for key in ("basal", "berries", "flowers", "decorative_flowers")}
        self.meshes = [PlantMesh(lod) for lod in range(4)]
        self.joints = []
        self.plants = []
        self.flowers = []
        self.decorative_flowers = []
        self.berries = []
        self.buds = []
        self.trusses = None
        self.canopy = None
        self.leaf_count = 0
        self.leaf_area = 0.0

    @property
    def leaf_room(self):
        # A raised truss occupies the route over the lip. Keep the
        # blades behind it even when part of the aisle is still clear.
        if self.trusses and self.overhang < _HANGING_CLEARANCE:
            return 0.
        # A recessed rosette can still carry a truss outside the lip.
        return self.overhang - self.setback

    def mark(self, key, starts):
        self.spans[key].append([[a, m.offset] for a, m in zip(starts, self.meshes)])

    def joint(self, kind, root, tip):
        self.joints.append({"kind": kind, "root": root.tolist(), "tip": tip.tolist()})
        return len(self.joints) - 1

    def stem(self, joint, points, radius, begin, end, *, short=False, close=False):
        """Sweep the stem past both attachment centres at all distances."""
        for mesh in self.meshes:
            lod = mesh.lod
            steps = (2, 1, 1, 1)[lod] if short else (6, 4, 2, 1)[lod]
            # At the far level a straight chord to a low fork can cut the
            # tray rim. Retain the middle of that petiole over the gutter.
            if lod == 3 and not short and points[0][2] < 0 and points[-1][2] < 0.049 and points[-1][1] < 0.10:
                steps = 2
            t = np.linspace(0, 1, steps + 1)
            p = _curve(*points, t[:, None])
            weights = begin + (end - begin) * t
            r = radius * (1 - 0.32 * t + 0.17 * t**7)
            if lod >= 2 and (short or lod == 3):
                # Preserve the branch connections after the cylindrical
                # section shrinks below one screen pixel.
                chord = _unit(p[-1] - p[0])
                outward = _unit(np.cross(chord, Y if abs(chord[1]) < 0.9 else X))
                strip = p[:, None] + r[:, None, None] * np.array([-outward, outward])
                mesh.grid(joint, strip, weights[:, None], "stalk", t[:, None], np.array([0.25, 0.75]))
            else:
                _tube(mesh, joint, p, r, weights, (5, 4, 3)[lod])
                if close:
                    _stem_cap(mesh, joint, points[-1], end)

    def blade(self, joint, xyz, weight, tile, u, v, thickness, *, sheltered=False, corner=False, raised=False,
              basal=False, lateral=0):
        """Decimate the same folded blade and preserve the sampled terminal tip."""
        xyz, scale = _fit_blade(xyz, self.half, self.depth, self.leaf_room, self.height,
                                self.trusses, self.canopy, sheltered, corner, raised, lateral)
        self.leaf_count += 1
        # Only a complete sheltered leaflet may age. Hanging leaves also
        # sit low, so neither height nor the shared motion joint suffices.
        inner = basal and xyz[..., 1].min() > .024 and xyz[..., 2].max() < .142 and xyz[..., 2].mean() < .094
        if inner:
            start = [m.offset for m in self.meshes]
        size = xyz.shape[:2]
        axis = None
        if size[1] == 7:
            # Extrapolate across the teeth in the original section plane.
            # A squeezed shoot still follows that plane after fitting.
            chord = (xyz[-1, 3] - xyz[0, 3]) / scale**2
            across = xyz[:, -1] - xyz[:, 0]
            axis = _unit(np.cross(chord, across))
        # A long chord across a compressed or low shoulder can invert a tooth.
        low = xyz[..., 2].min() < .033 and (xyz[..., 1].min() < .075 or (corner and xyz[..., 0].max() > self.half))
        rounded = size[1] == 7 and (low or scale.min() < .68)
        # Around the fruit the clearance solver checked the exact original
        # edges and diagonals. Keep that same topology inside its bounds.
        clear = size[1] == 7 and (self.trusses is None or self.trusses.clear_for_lod(xyz))
        u, v, weight = (np.broadcast_to(a, size) for a in (u, v, weight))
        for mesh in self.meshes:
            lod = mesh.lod
            use = _samples(size, lod, self.detailed_edges, rounded)
            if lod == 1 and rounded and scale.min() < .25:
                # At very high compression a long diagonal can fold over
                # the next shoulder. Retain the original cross sections.
                use = _samples(size, 0)
            points = xyz[use]
            if clear and lod >= 2:
                # Sparse rows can all land on tooth valleys. Reconstruct
                # their shoulders from the adjacent flanks at no extra cost
                # in triangles. Preserve the tip, base and midrib.
                rows = use[0][1:-1]
                edges = [0, -1]
                flanks = (xyz[rows - 1, edges] + xyz[rows + 1, edges]) * .5
                wider = np.linalg.norm(flanks[:, 1] - flanks[:, 0], axis=1) > np.linalg.norm(
                    points[1:-1, -1] - points[1:-1, 0], axis=1)
                points[1:-1, edges] = np.where(wider[:, None, None], flanks, points[1:-1, edges])
            if lod == 3 and size[1] == 7:
                # Compression beside a post can make the edges approach a
                # rolled tip from opposite sides. Keep the shoulder sampled
                # at LOD2's last interior section in that case.
                left, right = np.cross(points[-1] - points[-2], points[-1, 1] - points[-1, 0])
                if left @ right < 0:
                    rows = use[0].copy()
                    rows[-2] = _samples(size, 2)[0][-2]
                    use = rows, use[1]
                    points = xyz[use]
            w, x, y = weight[use], u[use], v[use]
            normal = axis[use[0].ravel()] if axis is not None and lod < 2 else None
            surface = mesh.blade(joint, points, w, tile, x, y, thickness if lod < 2 else 0,
                                 section_axis=normal, decimate=_thin_shell if clear and lod == 1 else None)
            if lod == 0:
                if self.detailed_edges:
                    _midrib(mesh, joint, points, w, thickness, normal)
                front, faces = surface
                a, b, c = front[faces.reshape(-1, 3), :3].transpose(1, 0, 2)
                self.leaf_area += float(np.linalg.norm(np.cross(b - a, c - a), axis=1).sum() / 2)
        if inner:
            self.mark("basal", start)
        return xyz[-1, size[1] // 2] - xyz[0, size[1] // 2]

    def finish(self):
        roots = np.float32([j["root"] for j in self.joints])
        tips = np.float32([j["tip"] for j in self.joints])
        levels = [mesh.bind(roots, tips) for mesh in self.meshes]
        for f in self.flowers + self.decorative_flowers:
            j = f["joint"]
            axis = _unit(tips[j] - roots[j])
            f["lever"] = np.cross(axis, np.asarray(f["center"]) - roots[j]).tolist()
        return levels, {
            "plants": self.plants,
            "joints": self.joints,
            "flowers": self.flowers,
            "decorative_flowers": self.decorative_flowers,
            "berries": self.berries,
            "leaf_count": self.leaf_count,
            "leaf_area_m2": self.leaf_area,
            "overhang_m": max(0.0, -min(float(v[:, 1].min()) for v, _ in levels)),
        }


def _truss(crop, root, x, rng, branch, pose):
    """A loaded, forked cyme. All daughter pedicels share their parent's spring."""
    base = np.array([x, 0.017, rng.uniform(0.062, 0.096)])
    count = rng.integers(1, 5)
    phase = rng.uniform(0.37, 1.19)
    joint = crop.joint("fruit", root, base - 0.05 * Y - 0.126 * Z)
    hand = rng.choice((-1, 1))
    # Leave the spring axis fitted to this crown. The older, heavier fruits
    # draw the stalk over the gutter. With no clearance the cyme stays inboard.
    hanging = crop.overhang >= _HANGING_CLEARANCE
    limit = crop.half - 0.106
    base[0] = np.clip(root[0] + 0.23 * (x - root[0]), -limit, limit)
    if hanging:
        base[2] -= 0.008
    else:
        base += 0.070 * Y + 0.105 * Z
    forks = []
    slant = pose.uniform(-0.012, 0.012)
    stagger = pose.uniform(0.008, 0.026)
    for side in (hand, -hand):
        across = (side * branch.uniform(0.012, 0.026) + 0.34 * slant) * X
        fork = base + across + branch.uniform(-0.014, 0.001) * Z
        fork[1] = branch.uniform(-0.016, -0.007) if hanging else branch.uniform(0.052, 0.063)
        if hanging:
            fork[2] = pose.uniform(0.019, 0.044) + (0.006 if side != hand else 0)
        forks.append(fork)

    drop = branch.uniform(-0.015, 0.013) if hanging else branch.uniform(-0.011, 0.008)
    # A short inflorescence can sit just over the lip, even beside one
    # whose primary fruit already hangs below the fascia.
    if hanging:
        drop += pose.uniform(-0.003, 0.027)
        base[2] += 0.52 * max(0., drop)
    _fork_stem(crop, joint, (root, root + 0.088 * Z, base + 0.044 * Y + 0.037 * Z, base), 0.0024, 0, 0.31)
    for fork in forks:
        if hanging:
            fork[2] += 0.91 * max(0., drop)
        bend = base + 0.83 * (fork[0] - base[0]) * X - 0.023 * Y + 0.004 * Z
        _fork_stem(crop, joint, (base, bend, fork + 0.017 * Z, fork), 0.0020, 0.31, 0.51)
    previous = []
    for q in range(count + 2):
        # Only the original pedicels advance the crown RNG. Additional
        # daughter branches cannot change the leaf poses or spring table.
        draw = rng if q < count else branch
        stage = np.clip(phase - q * draw.uniform(0.145, 0.198), 0, 1)
        tile = ("greenfruit", "whitefruit", "blush", "ripe")[int(np.searchsorted([0.20, 0.68, 0.98], stage))]
        radius = (0.0104 + 0.0081 * stage**0.73) * draw.uniform(0.87, 1.08)
        side = hand if q % 2 == 0 else -hand
        spread = side * ((0.016 + 0.003 * stage, 0.045, 0.013)[q // 2] + draw.uniform(-0.003, 0.004))
        spread += (1.0, 0.42, -0.33)[q // 2] * slant
        axis = _unit([draw.uniform(-0.26, 0.26) + 0.10 * side, draw.uniform(-0.23, 0.13), -0.71 - 0.4 * stage])
        axis *= radius * draw.uniform(2.28, 2.75)
        z = -0.055 - 0.015 * stage + drop + draw.uniform(-0.007, 0.007)
        z += (0.0, 0.034, 0.069)[q // 2] + (stagger if q % 2 else 0)
        if q >= 2 and hanging:
            z -= max(0.0, drop * (0.28 if q < 4 else 0.8))
        seed = int(draw.integers(2**31))
        if hanging:
            # Stagger the youngest pair in depth, leaving a passage behind
            # them for the long, weight-bearing pedicels.
            y = (-0.025, -0.030, -0.040)[q // 2] + branch.uniform(-0.008, 0.008)
            y = np.clip(y, -crop.overhang + 0.001 + 1.33 * radius, -0.002 - 1.18 * radius)
        else:
            y = (0.051, 0.036, 0.021)[q // 2] + branch.uniform(-0.005, 0.005)
            z += 0.127
        center = np.array([base[0] + spread, y, z])
        # Ripening siblings push one another apart across a fork. Keep the
        # lower fruit where gravity placed it, lifting the lighter neighbour.
        for other, size in previous:
            gap = (radius + size) * 1.08
            distance2 = np.sum((center[:2] - other[:2]) ** 2)
            if distance2 < gap**2:
                rise = 1.23 * (gap**2 - distance2) ** 0.5
                if abs(center[2] - other[2]) < rise:
                    center[2] = other[2] + rise
        previous.append((center, radius))
        crown = center - 0.40 * axis
        fork = forks[q % 2] if q < 4 else base
        bend = fork + (crown - fork) * [0.52, 0.48, 0.19]
        bend += pose.uniform(-0.005, 0.009) * side * X + pose.uniform(0.002, 0.013) * Z
        if hanging:
            bend += (0.007 if q < 2 else -0.003) * Y
        neck = crown - 0.22 * axis + 0.006 * Z
        starts = [m.offset for m in crop.meshes]
        crop.stem(joint, (fork, bend, neck, crown), 0.00126 + radius * 0.023, 0.51 if q < 4 else 0.31, 1)
        crop.berries.append({"center": center.tolist(), "stage": tile, "joint": joint})
        for mesh in crop.meshes:
            berry, indices = berry_mesh(crown, axis, radius, tile, joint, root,
                                        np.asarray(crop.joints[joint]["tip"]), mesh.lod, seed, aisle=True)
            if hanging and count > 1 and q in (2, 3) and stage < 0.50:
                # Later fruit swell beneath the full-sized calyx. Narrow the
                # skin about its own axis and round the tip beyond the 40%
                # landmark without moving the crown or the branch.
                gap = 0.45 * (1 - stage / 0.50)
                skin = berry[:, 13] == 4
                d = berry[skin, :3] - crown
                normal = berry[skin, 3:6]
                t = (d @ axis) / (axis @ axis)
                tip = np.maximum(0., t - 0.40)
                berry[skin, :3] = crown + (1 - gap) * d + np.outer(gap * (t - 1.4 * tip**2), axis)
                # Inverse-transpose of the radial and axial shape derivatives.
                axial = (1 - 2.8 * gap * tip)[:, None]
                along = np.outer(normal @ axis, axis) / (axis @ axis)
                berry[skin, 3:6] = _unit(axial * normal + (1 - gap - axial) * along)
            mesh.add(berry, indices)
        crop.mark("berries", starts)

    # Partly opened buds on the lower fork droop between the fruit stems.
    for k in range(pose.integers(1, 3)):
        fork = forks[k]
        side = hand if k == 0 else -hand
        tip = fork + side * pose.uniform(0.012, 0.024) * X - pose.uniform(0.014, 0.022) * Y
        tip += pose.uniform(-0.004, 0.011) * Z
        normal = _unit([0.47 * side, -0.32, -1])
        _floret(crop, root, joint, fork, 0.51, tip, normal, pose.uniform(0.006, 0.009),
                pose.integers(2**31), True, False)

    # The outer orders of a mixed truss are still flowering. They move
    # with the fruit spring and are not independent bee landing targets.
    buds = branch.integers(1, 4)
    opened = branch.random() < 0.83
    for k in range(buds + int(opened)):
        bud = k >= int(opened) and not (k == 1 and count >= 3 and phase < 0.91)
        side = hand * (-1 if k % 2 else 1)
        tip = base + side * (0.027 + k * 0.011 + branch.uniform(-0.007, 0.008)) * X
        tip[1] = branch.uniform(-0.035, -0.027) if hanging else branch.uniform(0.044, 0.065)
        tip[2] += branch.uniform(0.030, 0.060) - 0.011 * (k % 3)
        normal = _unit([branch.uniform(-0.94, 0.94), -1, branch.uniform(-0.38, 0.96)])
        if bud:
            normal = _unit(normal - 0.6 * Z)
        else:
            # The two sides of a flowering spray face away from the crown
            # as well as out of the canopy, visible from either end of a row.
            outward = np.sign(tip[0] - root[0]) if not k else side
            normal = _unit([outward * pose.uniform(0.73, 1.62), -1, normal[2] + 0.22])
            if k:
                tip[2] = min(0.251, tip[2] + 0.031)
        radius = branch.uniform(0.005, 0.008) if bud else branch.uniform(0.0133, 0.0169)
        _floret(crop, root, joint, base, 0.31, tip, normal, radius, branch.integers(2**31), bud, False)

    # A late lateral bud fans out beside the hanging fruit. Use the pose
    # stream after the other florets so fruit, flowers and springs stay put.
    if hanging:
        k = pose.integers(2)
        side = hand if k == 0 else -hand
        fork = forks[k]
        tip = fork + side * pose.uniform(.036, .052) * X - pose.uniform(.014, .025) * Y
        tip[2] += pose.uniform(-.020, .009)
        normal = _unit([side * .68, -.45, -1.])
        if all(np.linalg.norm(tip - p) > r + .012 for p, r in previous):
            _floret(crop, root, joint, fork, .51, tip, normal, pose.uniform(.005, .008),
                    pose.integers(2**31), True, False)


def _stem_cap(mesh, joint, tip, end):
    """Bridge the hollow end ring to its weighted attachment point."""
    stem = mesh.vertices[-1]
    rim = stem[stem[:, 9] == np.float32(end), :3]
    center = np.broadcast_to(tip, rim.shape)
    cap = np.stack((rim, center))
    normal = _unit(np.cross(center[0] - rim[0], rim[1] - rim[0]))
    mesh.grid(joint, cap, end, "stalk", np.linspace(0, 1, len(rim))[None], np.array([[0.2], [0.8]]),
              np.broadcast_to(normal, cap.shape), pole=True)


def _fork_stem(crop, joint, points, radius, start, end):
    """Close the hollow cut at each fork under its thinner daughter stalks."""
    crop.stem(joint, points, radius, start, end)
    for mesh in crop.meshes[:3]:
        _stem_cap(mesh, joint, points[-1], end)


def _floret(crop, root, joint, node, start, tip, normal, radius, seed, bud, landing):
    """Grow a bud or open flower on a pedicel sharing its exact terminal weight."""
    if not bud:
        starts = [m.offset for m in crop.meshes]
    weight = 0.94 if landing else 0.75
    bend = node + 0.46 * (tip - node) + (0.014 if bud else 0.022) * Z
    neck = tip - (0.009 if bud else 0.016) * normal
    crop.stem(joint, (node, bend, neck, tip), 0.00093 if bud else 0.00131, start, weight, short=bud)
    if bud:
        crop.buds.append(tip + 0.55 * radius * normal)
    else:
        flower = {"center": (tip + 0.32 * radius * normal).tolist(), "normal": normal.tolist(),
                  "weight": weight, "joint": joint}
        if landing:
            crop.flowers.append(flower)
        else:
            crop.decorative_flowers.append(flower)

    for mesh in crop.meshes:
        # A green floral cup encloses the cut end of the pedicel. It bridges
        # the opening under the dome when the five sepals are simplified.
        u = _unit(np.cross(Z, normal))
        theta = np.linspace(0, tau, (8, 6, 5, 4)[mesh.lod])[:, None]
        outward = np.cos(theta) * u - np.sin(theta) * np.cross(normal, u)
        girth = np.array([0.026, 0.44, 0.0])[:, None, None]
        height = np.array([-0.26, -0.047, 0.142])[:, None, None]
        cup = tip + radius * (girth * outward + height * normal)
        cup_normals = np.stack((_unit(outward - 1.5 * normal), outward, np.broadcast_to(normal, outward.shape)))
        mesh.grid(joint, cup, weight, "stalk", theta.T / tau, (height[..., 0] + 0.26) / 0.402, cup_normals, pole=True)
        if mesh.lod < 2:
            corolla = PlantMesh(2 if bud else mesh.lod + 1)
            _flower(corolla, joint, root, tip, normal, radius / 1.12, bud, np.random.default_rng(seed), weight)
            mesh.add(np.concatenate(corolla.vertices), np.concatenate(corolla.faces))
        else:
            theta = np.linspace(0, tau, 11 if mesh.lod == 2 and not bud else 6)[:, None]
            edge = np.cos(theta) * u + np.sin(theta) * np.cross(normal, u)
            if bud:
                section = np.array([0.14, 0.49, 0.04])[:, None, None]
                h = np.array([0.0, 0.66, 1.14])[:, None, None]
                cap = tip + radius * (section * edge + h * normal)
                mesh.grid(joint, cap, weight, "foliar0", theta.T / tau, 1 - h[..., 0] / 1.14)
            else:
                rim = (0.87 + 0.13 * np.cos(5 * theta)) * edge
                p = tip + radius * (rim + 0.13 * normal)
                inner = tip + 0.002 * edge
                mesh.grid(joint, np.stack((inner, p)), weight, "petal", theta.T / tau, np.array([[0.1], [0.9]]))
                outer = tip + radius * 0.35 * edge
                pole = tip + radius * (0.018 * edge + 0.32 * normal)
                mesh.grid(joint, np.stack((pole, outer)), weight, "bud", theta.T / tau, np.array([[0.9], [0.25]]))
    if not bud:
        crop.mark("flowers" if landing else "decorative_flowers", starts)


def _bloom(crop, root, rng, branch):
    """Split the flower stalk below the bee-accessible receptacle."""
    tip = np.array([np.clip(root[0] + rng.uniform(-0.070, 0.068), -crop.half + 0.065, crop.half - 0.065),
                    rng.uniform(max(0.006, 0.022 - crop.overhang), 0.068), rng.uniform(0.117, 0.223)])
    normal = _unit([rng.uniform(-0.61, 0.61), -1, rng.uniform(0.21, 1.34)])
    joint = crop.joint("flower", root, tip)
    radius = rng.uniform(0.0118, 0.0165)
    seed = rng.integers(2**31)
    fork = 0.26 * root + 0.74 * tip - 0.013 * Z
    _fork_stem(crop, joint, (root, root + 0.079 * Z, fork + 0.017 * Y, fork), 0.00156, 0, 0.52)
    _floret(crop, root, joint, fork, 0.52, tip, normal, radius, seed, False, True)
    hand = branch.choice((-1, 1))
    for i in range(branch.integers(2, 4)):
        bud = i > 0 or branch.random() < 0.60
        side = hand * (-1 if i % 2 else 1)
        if abs(tip[0] + side * 0.043) > crop.half - 0.060:
            side = -side
        point = tip + side * branch.uniform(0.032, 0.043) * X
        point[1] = max(0.023 - crop.overhang, point[1] - branch.uniform(0.028, 0.059))
        point[2] -= 0.025 * i + branch.uniform(-0.002, 0.015)
        direction = _unit([branch.uniform(-0.69, 0.69), -1, branch.uniform(-0.80, 1.37)])
        size = branch.uniform(0.005, 0.008) if bud else branch.uniform(0.0118, 0.0159)
        _floret(crop, root, joint, fork, 0.52, point, direction, size, branch.integers(2**31), bud, not bud)


def _crown(crop, root, seed, leaf_pose):
    """Register all trusses first so a neighbouring plant can grow around them."""
    rng = np.random.default_rng(seed)
    branch = np.random.default_rng((*seed, 631))
    vigor = rng.uniform(0.84, 1.14)
    heading = rng.uniform(-0.67, 0.67)
    springs = [crop.joint("leaf", root, root + _ray(heading + k * GOLDEN_ANGLE) * 0.128 + 0.148 * Z)
               for k in range(3)]
    if rng.random() < 0.72:
        goal = root[0] - np.sign(heading) * rng.uniform(0.048, 0.092)
        _truss(crop, root, np.clip(goal, -crop.half + 0.106, crop.half - 0.106), rng, branch,
               np.random.default_rng((*seed, 907)))
    if rng.random() < 0.32:
        _bloom(crop, root, rng, branch)
    # Select once per crown. Neither the second growth pass nor fitting a
    # neighbouring plant may resample an established petiole.
    posture = np.random.default_rng((*seed, 1241 + 9 * leaf_pose))
    hanging = _hanging_shoots(np.random.default_rng((*seed, 1459, leaf_pose)), _shoots(.5, vigor))
    fans = np.random.default_rng((*seed, 1889, leaf_pose))
    return root, rng, vigor, heading, springs, posture, hanging, fans


def _shoots(growth, vigor):
    # The established whorl is complete at half growth. A mature crown
    # then produces a few more staggered outer shoots.
    count = 3.0 + 12.5 * growth - 4.0 * growth**2 + max(0., 2 * growth - 1)
    return max(3, round(count * vigor))


def _hanging_shoots(rng, established):
    """Choose which outer petioles spill over the lip, including bare intervals."""
    habit = rng.random()
    candidates = [k for k in (0, 7, 8) if k < established]
    rng.shuffle(candidates)
    # A spreading crown retains all three blades on each unused petiole.
    count = 0 if habit < .50 else 1 if habit < .78 else 2
    hanging = set(candidates[:count])
    # The later flush can add a single low fan, but keep open crowns open.
    if habit > .34 and rng.random() < .60:
        hanging.add(established + int(rng.choice((0, 2))))
    return hanging


def _strawberry(crop, full, root, rng, vigor, heading, springs, posture, hanging, fans, *, flush_only):
    established = _shoots(0.5, vigor)
    count = _shoots(full, vigor)
    for k in (range(established, count) if flush_only else range(min(count, established))):
        # Retain every established leaf in the full crown. Additional
        # trifoliates share the same springs as the original rosette.
        extra = k - established
        density = min(full, 0.5) if extra < 0 else full
        flush = max(0.0, 2 * density - 1)
        age = np.clip(0.28 + 0.74 * (1 - (1 - density)**2) + 0.85 * (vigor - 1) + 4 * (0.157 - root[1]), 0, 1)
        j = springs[k % len(springs)]
        angle = heading + k * GOLDEN_ANGLE + rng.uniform(-0.18, 0.18)
        # Outer petioles may carry a horizontal, oblique or hanging fan.
        if k == 7:
            angle = -heading + (0.40 if heading < 0 else -0.40)
        broad = k in (0, 7) or (cos(angle) > 0.74 and k % 3 == 0)
        if extra in (0, 2):
            angle = -0.45 * heading + 0.65 * cos(5 * heading + 20 * root[1] + 1.7 * extra)
            broad = True
        elif extra == 1:
            angle = 0.78 * heading + 0.55 * sin(angle)
            broad = False
        outward = _ray(angle)
        reach = rng.uniform(0.070, 0.119) * vigor
        height = rng.uniform(0.092, 0.174) * vigor
        forward = k in (5, 8) and not broad and extra < 0
        peripheral = broad or (forward and k == 8)
        if broad:
            reach = root[1] - rng.uniform(0.001, 0.020) + (density - 0.5) * 0.044 - (1 - age) * 0.081
            reach = max(0.025, reach)
            height = rng.uniform(0.064, 0.098) + (1 - age) * 0.062
        else:
            height += 0.049 + 0.042 * sin(2.4 * angle + 1.2) - 0.042 * (1 - density)**2
            height = min(0.222, height + 0.014 * flush)
            if extra >= 3:
                height = 0.217 + 0.006 * sin(7 * angle)
            if extra == 1:
                height = 0.194 + 0.031 * sin(4 * angle + 1.2)
                reach += 0.031
            if forward:
                # The outward-facing whorl sits below the upright heart.
                # Avoid concentrating every new blade under the lamps.
                reach += 0.022 * density
                height += (0.122 - height) * (0.78 * density)
        if k == 0 and density < 0.5:
            young = 1. - 2 * density
            # A sparse rosette still has a low, spreading outer whorl.
            reach += young * ((root[1] - 0.021) - reach)
            height += young * ((0.061 + 0.007 * sin(4 * heading)) - height)
        # Two older trifoliates spread over the substrate on opposite sides
        # of the crown. The outer one stays low beside the end of the tray.
        basal = k == 1 or (k == 2 and density > 0)
        sheltered = k == 1 and crop.half >= .19 and crop.overhang >= _HANGING_CLEARANCE
        if basal:
            direction = 1 if root[0] > 0 or (root[0] == 0 and heading > 0) else -1
            bend = sin(4 * angle + 2 * heading)
            if sheltered:
                angle = direction * (1.72 + .14 * bend)
                reach = .084 + .013 * bend
                height = .031 + .004 * bend
            else:
                angle = direction * ((2.02 if k == 1 else -2.08) + .27 * bend)
                reach = (.068 if k == 1 else .042) + .013 * bend
                height = (.037 if k == 1 else .083 + .05 * max(0., 1 - 2 * density)) + .004 * bend
            outward = _ray(angle)
        elif k == 2:
            angle += .28 - .3 * heading
            outward = _ray(angle)
            reach *= .3
            height = .11 + .3 * height
        if k in (4, 6) and not broad:
            height += .88 * max(0., .217 + .015 * sin(angle * 4) - height)
        # In narrow aisles the truss sits on the shelf. Carry the outer
        # whorls above it and reserve room between each fork and the lip.
        recess = max(0., 0.055 - crop.leaf_room) * min(1., 2 * density)
        if crop.half < 0.19:
            # A single crown shares its lateral clearance with the riser.
            recess *= 1.25
        if peripheral:
            height += recess * 1.2
            reach = max(0.025, reach - 0.64 * recess)
        fork = root + reach * outward + Z * height * (0.85 + 0.23 * density)
        spill = 0.
        if peripheral:
            # Spread the unused fans across the front of the bed, retaining
            # the lamina area above the gaps. Move the entire fork before
            # fitting the fruit, so the petiolules never detach.
            drift, lift, roll, drop, opening, lean, extension, sweep = posture.uniform(-1, 1, 8)
            room = np.clip((crop.leaf_room - .025) / .027, 0., 1.)
            mature = min(1., 2 * density)
            spill = room * mature if k in hanging else 0.
            fork[0] += room * (.085 * drift - .38 * fork[0]) * (.55 + .45 * mature)
            inset = .066 + .038 * sweep - spill * (.054 + .028 * sweep)
            elevation = .130 + .044 * lift - spill * (.055 + .012 * lift)
            fork[1] += mature * (inset + recess - fork[1])
            fork[2] += mature * (elevation + .65 * recess - fork[2])
        if crop.setback and not basal and not peripheral:
            # Pull the upper fan back with its petiole before solving
            # collisions. A turn at the tip alone leaves a clipped hedge.
            fork[1] += .74 * crop.setback * np.clip((.23 - fork[1]) / .16, 0., 1.)
        if crop.compactness and not basal:
            # Lower the upper petioles before solving clearance. Do not
            # scale a whole tray, its shared seam or its fruit and flowers.
            fork[2] -= .46 * crop.compactness * max(0., fork[2] - .080)
        if crop.trusses:
            # The three petiolules leave this node together. A node close
            # to a bud cannot be freed by rotating blades about their tips.
            for center, radius in crop.trusses.limits:
                delta = fork - center
                distance = np.linalg.norm(delta)
                if distance < radius + 0.015:
                    fork += _unit(delta) * (radius + 0.015 - distance)
            fork[2] = np.clip(fork[2], .029 if basal else 0.049 - 0.018 * spill, crop.height - .051)
        if basal and crop.half < .19:
            # A single-plant tray leaves little lateral space for bending.
            # Keep the rolled shoulder high enough to unfold over the rim.
            fork[2] = max(fork[2], .041)
        clearance = 0.032 if basal else (0.102 if fork[1] < 0.145 else 0.066)
        outer = sheltered and crop.half == .25 and root[0] != 0
        if outer:
            # Let the low outer leaflet open diagonally over the bare
            # corner rather than squeezing it between the fork and rim.
            clearance = .10 + .008 * bend
            fork[1] = max(fork[1], .156 + .009 * bend)
        fork[0] = np.clip(fork[0], -crop.half + clearance, crop.half - clearance)
        # A very recessed sparse crown must leave the petiolule and its
        # anchor inside the permitted volume, even before the mature flush.
        near = .012 + 1.1 * recess - .011 * spill
        fork[1] = np.clip(fork[1], max(near, .023 - crop.leaf_room), crop.depth - .062)
        d = fork - root
        points = (root, root + 0.46 * d[2] * Z, root + 0.65 * d + 0.027 * Z, fork)
        crop.stem(j, points, rng.uniform(0.0016, 0.0023), 0, 0.35, close=full < 0.5)
        tile = rng.choice(("foliar0", "foliar1", "foliar3") if broad else ("foliar0", "foliar1", "foliar2", "foliar3"))
        size = rng.uniform(0.094, 0.130) * (0.675 + 0.46 * density * (2 - density)) * vigor
        # One compound leaf has one bearing, spread, elevation and bank.
        # Fit the terminal leaflet first, then grow both petiolules from
        # its settled bearing. Keep pose draws independent of blade seeds.
        turn, spread, bank, lift, bias = fans.uniform(-1, 1, 5)
        bearing = angle + .43 * turn
        half_angle = 1.39 + .16 * spread
        if peripheral:
            bearing = .45 * sin(angle) + 1.12 * roll
            half_angle = 1.36 + .20 * opening
        elif k == 1:
            if sheltered:
                bearing = atan2(direction * (crop.half + .035) - fork[0], fork[1] - .051)
            else:
                bearing = angle - direction * .76
            half_angle = 1.62 + .09 * spread
        for lateral in (0, -1, 1):
            yaw = bearing + lateral * half_angle + abs(lateral) * .11 * bias
            ray = _ray(yaw)
            side = .88 + lateral * .055 * bias if lateral else 1.
            rise = .030 + .046 * lift + .026 * lateral * bank + .010 * flush
            rise += (.015 if not lateral else -.007) + rng.uniform(-.015, .015)
            if basal:
                tilt = sin(2.3 * lateral + 3.1 * angle + 4 * heading)
                rise = .008 * tilt if k == 1 else -.009 + .023 * tilt
                if sheltered and not lateral:
                    rise -= .052 if fork[0] < 0 else .016
                    side *= 1.16
                side *= 1.15 + 0.52 * max(0., 1 - 2 * density)
            elif k == 2:
                rise = .015 + .5 * rise
                side *= 1.5
            length = size * side
            droop = False
            if peripheral:
                # Roll the whole fan, then let only its aisle-facing blades
                # fall. A side leaflet can become the longest or lowest one.
                droop = spill > 0 and cos(yaw) > .45 + .23 * sweep
                tilt = .035 * lateral * lean + .018 * opening
                target = -.012 + .034 * drop + tilt
                if droop:
                    target += spill * (-fork[2] - .045 + .042 * drop + tilt - target)
                # Convert vertical drop to lateral span when unfolding.
                # Keep the same surface budget without adding any leaflets.
                fall = min(fork[2], .075) + age * rng.uniform(.047, .102) - (1 - age) * .12
                if broad and cos(yaw) > .25:
                    rise = -fall * mature + (1 - mature) * (-.004 + .012 * sin(3 * angle + 2 * lateral))
                chord = np.hypot(length, rise)
                rise += mature * (target - rise)
                reach_scale = 1. + mature * (.15 * extension + .105 * lateral * lean)
                # New shoots have not reached the span of the older whorl.
                reach_scale *= 1. - .10 * flush
                length = max(.65 * length, np.sqrt(max(0., chord**2 - rise**2))) * reach_scale
            scale = min(1., (0.19 - 0.004 * abs(lateral)) / np.hypot(length, rise)) if peripheral else 1.
            end = fork + scale * (length * ray + rise * Z)
            start = fork + (.005 if lateral else .008) * ray + .003 * Z
            crop.stem(j, (fork, fork + 0.002 * Z, start - 0.002 * ray, start),
                      0.00115, 0.35, 0.4, short=True, close=full < 0.5)
            xyz, row, _, _, shape = strawberry_blade(start, end, rng, droop)
            xyz, row, u, v = _folds(xyz, row, shape, lateral, droop, tile)
            if sheltered:
                # Low outer blades open flatter than the upright heart.
                xyz[..., 2] = start[2] + (.42 if not lateral else .64) * (xyz[..., 2] - start[2])
            chord = crop.blade(j, xyz, 0.4 + 0.6 * row, tile, u, v, 0.00016,
                               sheltered=sheltered, corner=outer and lateral == 0, lateral=lateral,
                               raised=peripheral and not spill and density >= .5, basal=basal)
            if not lateral:
                bearing = atan2(chord[0], -chord[1])


def _plug(crop, root, spacing, depth, nursery):
    """Taper the cell around a recessed plug and keep the tray stationary."""
    tile = "rubber" if nursery else "tray"
    for mesh in crop.meshes:
        steps = (16, 8, 4, 4)[mesh.lod]
        t = np.linspace(0, 1, steps + 1)
        angle = pi / 4 - tau * t
        radial = np.stack((np.cos(angle), np.sin(angle), np.zeros_like(t)), axis=1)
        rect = radial / np.max(np.abs(radial), axis=1, keepdims=True)
        edge = rect * [0.5 * spacing - 0.0008, 0.5 * depth - 0.0008, 0]
        lip = root + edge + 0.012 * Z
        if mesh.lod >= 2:
            # Fill the distant opening beneath the seedling.
            points = np.stack([root + edge * 0.86 - 0.049 * Z, lip, root + 0.001 * radial])
            mesh.grid(0, points, 0, tile, t, np.linspace(0, 1, 3)[:, None])
            continue
        opening = (rect if nursery else radial) * min(0.024, spacing * 0.34, depth * 0.34)
        rings = np.stack([
            root + edge * 0.82 - 0.049 * Z,
            root + edge * 0.94 + 0.005 * Z,
            lip,
            root + 1.17 * opening + 0.012 * Z,
            root + opening + 0.016 * Z,
            root + 0.86 * opening,
        ])
        # Blend equal-angle tangents at the outside bevel, whose return is
        # much shorter than the top of the tray.
        tangent = _unit(np.diff(rings, axis=0))
        along = np.vstack([tangent[:1], tangent[1:] + tangent[:-1], tangent[-1:]])
        normals = _unit(np.cross(along, np.gradient(rings, axis=1)))
        mesh.grid(0, rings, 0, tile, t, np.linspace(0, 1, len(rings))[:, None], normals)
        plug = np.stack([rings[-1], root + 0.0004 * radial + Z * 0.001])
        mesh.grid(0, plug, 0, "earth", t, np.array([[0.9], [0.1]]))


def _lettuce(crop, root, density, seed):
    """Build a rosette from splayed outer leaves to cupped inner growth."""
    rng = np.random.default_rng(seed)
    joint = crop.joint("leaf", root, root + 0.15 * Z)
    crown = root + 0.031 * Z
    crop.stem(joint, (root, root + 0.011 * Z, crown - 0.007 * Z, crown), 0.008, 0, 0.12)
    count = int(rng.integers(8, 11)) + round(6 * density)
    heading = rng.uniform(0, tau)
    size = (0.78 + 0.32 * density) * rng.uniform(0.90, 1.10)
    t = np.linspace(0, 1, 15)[:, None]
    u = np.linspace(-1, 1, 5)[None, :]
    for k in range(count):
        age = 1 - k / count
        heading += GOLDEN_ANGLE + rng.uniform(-0.18, 0.18)
        ray = _ray(heading)
        side = np.cross(Z, ray)
        length = rng.uniform(0.176, 0.204) * size * (0.54 + 0.46 * age)
        turn = (0.52 + 2.13 * age) * rng.uniform(0.92, 1.06)
        theta = turn * t
        # Constant curvature joins the thin base to the broad ruffled edge.
        centre = crown + (length / turn) * ((1 - np.cos(theta))[..., None] * ray + np.sin(theta)[..., None] * Z)
        normal = np.sin(theta)[..., None] * Z - np.cos(theta)[..., None] * ray
        lobe = (0.20 + 0.34 * t) * (0.035 + (4 * t * (1 - t)) ** 0.56)
        wave = np.sin(34 * t + 3 * u + heading) + 0.56 * np.sin(21 * t - 4 * u)
        r = length * lobe * (1 + 0.14 * wave * u**4)
        cup = 0.43 * u**2 + 0.09 * u * np.sin(6 * t + heading) + 0.16 * wave * u**4
        xyz = centre + (r * u)[..., None] * side + (r * cup)[..., None] * normal
        tile = "foliar2" if age < 0.57 or rng.random() < 0.28 else "foliar0"
        crop.blade(joint, xyz, 0.12 + 0.88 * t, tile, 0.5 + 0.5 * u, 1 - t, 0.00052)


def _tomato(crop, root, density, seed):
    """Pair smooth cotyledons below alternating, lobed true leaves."""
    rng = np.random.default_rng(seed)
    axis = np.array([*rng.uniform(-0.016, 0.016, 2), rng.uniform(0.104, 0.149)])
    size = 0.82 + density * 0.265
    stem = axis * size
    joint = crop.joint("small", root, root + axis)
    crop.stem(joint, (root, root + stem / 3, root + 2 * stem / 3, root + stem), 0.0021, 0, 1)
    heading = rng.uniform(0, tau)
    count = 2 + round(2 * density)
    t = np.linspace(0, 1, 9)[:, None]
    u = np.array([[-1, 0, 1]])
    for k in range(count + 1):
        height = 0.38 if k == 0 else 0.52 + 0.48 * k / count
        node = root + height * stem
        angle = heading + k * GOLDEN_ANGLE
        if k:
            fork = node + size * (_ray(angle) * rng.uniform(0.018, 0.030) + Z * 0.017)
            crop.stem(joint, (node, node + 0.009 * Z, fork - 0.006 * _ray(angle), fork),
                       0.0012, height, height, short=True)
            offsets = (-1.31, 0, 1.31) if k != count else (0,)
        else:
            fork = node
            offsets = (0, pi)
        for offset in offsets:
            ray = _ray(angle + offset + rng.uniform(-0.11, 0.11))
            side = np.cross(Z, ray)
            length = size * rng.uniform(0.042, 0.062)
            length *= 0.72 if k and offset else 1.0
            rise = t * rng.uniform(-0.27, 0.35) + 0.172 * np.sin(pi * t)
            if k == count:
                rise += 0.48 * t
            width = (0.022 + np.sin(pi * t) ** 0.75) * (0.306 if k else 0.164)
            if k:
                width *= 1 + 0.28 * np.cos(6 * pi * t + 0.3)
            curl = 0.20 * np.abs(u) + 0.27 * u * np.sin(7 * t + heading)
            xyz = fork + length * (t[..., None] * ray + (width * u)[..., None] * side
                                   + (rise + width * curl)[..., None] * Z)
            tile = rng.choice(("foliar1", "foliar3", "foliar0")) if k else "foliar2"
            crop.blade(joint, xyz, height + 0.40 * (1 - height) * t, tile, 0.5 + 0.5 * u, 1 - t, 0.00024)


def crop_patch(crop="strawberry", density=0.5, seed=0, length=0.5, depth=0.35, spacing=None, overhang=0.055,
               *, detailed_edges=True, leaf_pose=0, compactness=0., setback=None):
    """Build four mesh levels. leaf_pose varies only strawberry foliage, never plant identity."""
    if crop not in SPACING:
        raise ValueError(f"Unknown crop {crop}")
    spacing = SPACING[crop] if spacing is None else spacing
    if not (0 <= density <= 1 and 0 <= overhang <= 0.2 and 0.20 <= depth <= 1 and 0.25 <= length <= 2):
        raise ValueError("Invalid crop module dimensions or density")
    if not (0.05 <= spacing <= length and isinstance(seed, int) and seed >= 0):
        raise ValueError("Invalid planting distance or seed")
    if not isinstance(leaf_pose, int) or leaf_pose < 0:
        raise ValueError("Invalid leaf pose")
    if not 0 <= compactness <= 1 or (compactness and crop != "strawberry"):
        raise ValueError("Invalid strawberry crown compactness")
    if setback is None:
        setback = .61 * compactness * overhang
    if not 0 <= setback <= overhang + .024 or (setback and crop != "strawberry"):
        raise ValueError("Invalid strawberry leaf setback")
    batch = _Crop(length, depth, overhang, 0.287 if crop == "strawberry" else 0.22,
                  detailed_edges and crop == "strawberry")
    batch.compactness = compactness
    batch.setback = setback
    batch.height -= .082 * compactness
    # Two crowns and three crowns alternate at 20 cm pitch in the 50 cm kit.
    # The two neighbouring half-spacings add up exactly at a module boundary.
    count = floor(length / spacing + (0.5 if seed % 2 else 0))
    xs = (np.arange(count) - (count - 1) / 2) * spacing
    rows = 3 if crop == "tomato" else 1
    cell_depth = (depth - 0.09) / rows
    crowns = []
    for i, x in enumerate(xs):
        key = (seed, i)
        y = 0.080 + 0.5 * (depth - 0.09)
        if crop == "strawberry":
            y = np.random.default_rng([*key, 0, 273]).uniform(0.122, min(0.192, depth - 0.067))
        root = np.array([x, y, SOIL])
        batch.plants.append(root.tolist())
        if crop == "strawberry":
            crowns.append(_crown(batch, root, key, leaf_pose))
            continue
        # Nursery plants occupy only the central cell of a 3 x 3 plug
        # unit. Empty cells do not create placeholder physics joints.
        cell_width = spacing / rows
        for row in range(rows):
            for col in range(rows):
                dx = (col - rows // 2) * cell_width
                dy = (row - rows // 2) * cell_depth
                _plug(batch, root + X * dx + Y * dy, cell_width, cell_depth, crop == "tomato")
        grow = _lettuce if crop == "lettuce" else _tomato
        grow(batch, root, density, key)
    if crowns and batch.meshes[0].vertices:
        batch.trusses = _Trusses(batch.meshes, batch.flowers + batch.decorative_flowers,
                               batch.buds, batch.berries)
    if crowns:
        batch.canopy = _Canopy()
        # Resolve the established canopy before the new flush on any plant.
        # Fullness then preserves all established poses, even across crowns.
        for newer in (False, True):
            for crown in crowns:
                _strawberry(batch, density, *crown, flush_only=newer)
    levels, stats = batch.finish()
    if crop == "strawberry":
        stats.update(setback_m=setback, organ_spans=batch.spans)
    stats.update(crop=crop, density=density, seed=seed, spacing_m=spacing)
    return levels, stats
