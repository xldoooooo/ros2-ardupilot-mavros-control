"""Trace diffuse transfers from 13 dimmers through the UE factory.

One virtual rectangle can reflect several circuits. Each linear RGB entry
multiplies only its own strip's candelas per metre, colour and running level.
The optional bulk canopy has no leaf geometry, pose or per-pixel light map.
"""

import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np

from .bake import BIAS, _static

RAY_BITS = 12  # 4096 6D Sobol paths per fixture: origin, launch and first scatter.
TIERS = 6  # Each rack has six independent dimmers.
ROOF = 2 * TIERS  # The ceiling circuit follows the two racks.
OUTER_THROW = 3.2  # UE direct falloff radius in metres for the aisle-facing strips.
INNER_THROW = 1.35  # UE radius in metres for the two strips farther from the aisle.
RACK, FLOOR, WALL, CEILING, FASCIA, UNDERSIDE, END, CANOPY = range(8)
SURFACES = ("bed", "floor", "wall", "ceiling", "fascia", "underside", "end", "canopy")
# Metres per fitted area. The continuous front lip can span three rack bays.
LENGTHS = np.array([3.0, 2.0, 3.0, 3.0, 6.0, 3.0, 6.0, 2.0])
# Metres from the lip and aisle edge, approximating the measured canopy envelope.
LEAF_BOTTOM, LEAF_TOP, LEAF_DEPTH = 0.06, 0.22, 0.60
EXTINCTION = 7.66  # m^-1, fits the sample's 57.4% rack-lamp interception.
# Mean incident-weighted linear albedo, including the plant material's channel gains.
LEAF_ALBEDO = (0.0444, 0.0926, 0.0127)
LUMA = np.array([0.2126, 0.7152, 0.0722])  # Linear sRGB brightness for fitting the patch.
METAL_DIFFUSE = 0.22  # Fraction left by the alloy material's metallic channel.
SRGB = np.arange(256) / 255
LINEAR = np.where(SRGB <= 0.04045, SRGB / 12.92, ((SRGB + 0.055) / 1.055) ** 2.4)


def _surfaces(folder, manifest, slots):
    """Map the static vertex order used by bake._static to texture coordinates."""
    data = np.memmap(folder / "geometry.bin", dtype="u1", mode="r")
    uv = np.empty((len(slots), 2), "f4")
    image = np.full(len(slots), -1, "i4")
    textures = {}
    role = np.full(len(slots), RACK, "u1")
    base = folder.parent if folder.name in {"sample", "detail"} else folder
    first = 0
    for part in manifest["parts"]:
        if part["body"] or part["count"]:
            continue
        mesh = manifest["meshes"][part["mesh"]]
        count = mesh["vertices"]
        section = slice(first, first + count)
        first += count
        if not np.isin(slots[section], (0, 1, 5)).any():
            continue
        vertices = np.frombuffer(data, "<f4", 14 * count, mesh["offset"]).reshape(-1, 14)
        uv[section] = vertices[:, 6:8]
        part_name = part["name"]
        if part_name == "slab" or part_name.startswith(("rail-", "cap-")):
            role[section] = FLOOR
        elif part_name in {"north", "south"}:
            role[section] = WALL
        elif part_name in {"east", "west"}:
            role[section] = END
        elif part_name == "roof":
            role[section] = CEILING
        name = part["texture"]
        if Path(name).name != name:
            raise ValueError(f"无效贴图名 {name}")
        if name not in textures:
            fine = base / f"{Path(name).stem}-fine.png"
            path = fine if fine.is_file() else base / name
            bgr = cv2.imread(str(path), cv2.IMREAD_COLOR)
            if bgr is None:
                raise ValueError(f"无法读取静态材质 {path}")
            textures[name] = len(textures), bgr[:, :, ::-1]
        image[section] = textures[name][0]
    return (uv, image, [rgb for _, rgb in textures.values()]), role


def _reflectance(hit, ok, tri, slots, surfaces):
    """Read UV0 at each hit in linear space, excluding specular energy."""
    uv, image, textures = surfaces
    a, b, c = uv[tri].transpose(1, 0, 2)
    texel = a + hit["u"][ok, None] * (b - a) + hit["v"][ok, None] * (c - a)
    which = image[tri[:, 0]]
    diffuse = np.zeros((len(tri), 3))
    for i, rgb in enumerate(textures):
        mask = which == i
        h, w = rgb.shape[:2]
        x, y = (texel[mask] * (w, h)).astype(int).T
        diffuse[mask] = LINEAR[rgb[y.clip(0, h - 1), x.clip(0, w - 1)]]
    diffuse[slots[tri[:, 0]] == 1] *= METAL_DIFFUSE
    return diffuse


def _hemisphere(samples):
    """Cosine-weighted directions in a local frame with the normal along +Z."""
    r2, turn = samples.T
    radius, angle = np.sqrt(r2), 2 * math.pi * turn
    return np.column_stack((radius * np.cos(angle), radius * np.sin(angle), np.sqrt(1 - r2)))


def _intervals(origin, direction, limit, layout):
    """Clip a ray segment against the homogeneous layer on each growing shelf."""
    left, right, _, lip, pitch, canopy_rows = layout
    inv = 1 / np.where(direction == 0, 1e-20, direction)

    def slab(axis, a, b):
        lo = (a - origin[:, axis]) * inv[:, axis]
        hi = (b - origin[:, axis]) * inv[:, axis]
        return np.minimum(lo, hi), np.maximum(lo, hi)

    start, end = slab(0, left, right)
    start, end = np.maximum(start, 0), np.minimum(end, limit)
    # Adjacent aisles share one physical rack. Each band occurs only once in world metres.
    for near_y, far_y, tiers in canopy_rows:
        near, far = slab(1, near_y, far_y)
        a, b = np.maximum(start, near), np.minimum(end, far)
        if not np.any(a < b):
            continue
        for tier in tiers:
            z = lip + pitch * tier
            low, high = slab(2, z + LEAF_BOTTOM, z + LEAF_TOP)
            enter, leave = np.maximum(a, low), np.minimum(b, high)
            ids = np.flatnonzero(enter < leave)
            if len(ids):
                yield ids, enter[ids], leave[ids]


def _intercept(origin, direction, hit, layout, rng):
    """Sample Beer-Lambert free paths, choosing the nearest event before any rigid hit."""
    limit = hit["tfar"].copy()
    for ids, near, far in _intervals(origin, direction, limit, layout):
        t = near + rng.exponential(1 / EXTINCTION, size=len(ids))
        inside = t < far
        keep = ids[inside]
        limit[keep] = np.minimum(limit[keep], t[inside])
    return limit, limit < hit["tfar"]


def _trace(
    scene,
    fixtures,
    samples,
    faces,
    slots,
    surfaces,
    half,
    throw,
    bounces,
    canopy=None,
    inner_throw=INNER_THROW,
):
    """Scatter each path at its actual first hit, retaining the source dimmer."""
    centers, widths, heights, ranges = [], [], [], []
    for lamp in fixtures:
        centers.append(lamp["center"])
        widths.append(lamp["width"])
        heights.append(lamp["height"])
        outer = lamp.get("outer", abs(lamp["center"][1]) - half < 0.14)
        ranges.append(6 if lamp["group"] == ROOF else (throw if outer else inner_throw))
    count = len(samples)
    center = np.repeat(np.float32(centers), count, axis=0)
    origin = center.copy()
    size = np.repeat(np.float32([widths, heights]).T, count, axis=0)
    origin[:, :2] += (np.tile(samples[:, :2], (len(fixtures), 1)) - 0.5) * size
    origin[:, 2] -= BIAS
    direction = np.tile(_hemisphere(samples[:, 2:4]), (len(fixtures), 1))
    direction[:, 2] *= -1
    # pi * width lumens at 1 cd/m, divided by pi on diffuse re-emission.
    # Incidence and distance are in the hit probability, so neither is applied twice.
    power = np.repeat(widths, count)[:, None] / count
    textures, roles = surfaces
    if canopy:
        layout, albedo = canopy
        rng = np.random.default_rng([802, fixtures[0]["group"]])
    for order in range(bounces):
        hit = scene.run(origin, direction, output=1)
        face = hit["primID"]
        distance = hit["tfar"]
        foliage = np.zeros(len(face), bool)
        if canopy:
            distance, foliage = _intercept(origin, direction, hit, layout, rng)
        static = ~foliage & (face >= 0) & (slots[faces[face, 0]] != 2)
        ok = static | foliage
        tri = faces[face[static]]
        xyz = origin[ok] + direction[ok] * distance[ok, None]
        # An intercepted path cannot also illuminate the rigid surface behind it.
        rigid = static[ok]
        diffuse = np.empty_like(xyz, dtype=float)
        diffuse[rigid] = _reflectance(hit, static, tri, slots, textures)
        role = np.full(len(xyz), CANOPY, "u1")
        role[rigid] = roles[tri[:, 0]]
        normal = hit["Ng"][ok]
        if canopy:
            diffuse[~rigid] = albedo
            normal[~rigid] = 0, 0, 1
        rgb = power[ok] * diffuse
        if order == 0 and throw:
            # Match the finite, smooth UE direct light window. Zero requests
            # the unbounded reference used to audit Lambertian energy balance.
            distance2 = np.sum((xyz - center[ok]) ** 2, axis=1)
            norm2 = distance2 / np.repeat(ranges, count)[ok] ** 2
            rgb *= np.maximum(0, 1 - norm2[:, None] ** 2) ** 2
        normal /= np.linalg.norm(normal, axis=1, keepdims=True)
        normal[(normal * direction[ok]).sum(axis=1) > 0] *= -1
        origin = xyz + normal * BIAS
        yield origin, normal, rgb, role
        if order + 1 == bounces or not len(rgb):
            return
        # An independent Sobol pair drives the second segment. The first hit
        # contributes its actual RGB throughput, not an amplified fitted light.
        axis = np.zeros_like(normal)
        axis[:, 0] = 1
        axis[abs(normal[:, 0]) > 0.95] = 0, 1, 0
        tangent = np.cross(axis, normal)
        tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
        u, v, w = np.tile(_hemisphere(samples[:, 4:6]), (len(fixtures), 1))[ok].T
        direction = tangent * u[:, None] + np.cross(normal, tangent) * v[:, None] + normal * w[:, None]
        power = rgb


def _bin(patches, group, hits, layout):
    """Assign each interaction to at most one real, similarly oriented surface."""
    xyz, normal, rgb, role = hits
    left, right, half, lip, pitch = layout
    x, y, z = xyz.T
    axis = np.argmax(abs(normal), axis=1)
    up = (axis == 2) & (normal[:, 2] > 0)
    down = (axis == 2) & (normal[:, 2] < 0)
    inward = (axis == 1) & (normal[:, 1] * y < 0)
    # Exclude hidden sides and rear edges instead of transferring their
    # energy through opaque racks to the visible fronts.
    tier = np.rint((z - lip) / pitch)
    rack = role == RACK
    front = rack & inward & (abs(y) <= half + pitch / 2)
    # The top of the lamp housing and the bottom of the lowest bed turn
    # away from every growing tier. They still scatter paths in _trace.
    valid = ((rack & up) | front) & (tier >= 0) & (tier < TIERS)
    valid |= rack & down & (tier > 0) & (tier <= TIERS)
    valid |= (role == WALL) & inward
    valid |= (role == FLOOR) & up & (abs(y) <= half)
    valid |= (role == CEILING) & down
    # The upward lobe dominates. Downward events attenuate the old path
    # without introducing a second set of lights below the foliage.
    valid |= (role == CANOPY) & up
    valid &= (x >= left) & (x <= right)
    end = role == END
    valid |= end & (axis == 0) & (normal[:, 0] * (x - (left + right) / 2) < 0)
    valid &= rgb.max(axis=1) > 0
    role[front] = FASCIA
    role[rack & down] = UNDERSIDE
    # Opposite facings and individual shelves remain separate. The continuous
    # side walls use upper and lower patches. Floor and ceiling span the aisle.
    side = np.where((role == FLOOR) | (role == CEILING), 0, np.sign(y))
    side[end] = np.sign(x[end] - (left + right) / 2)
    tier[(side == 0) | end] = 0
    tier[role == WALL] = z[role == WALL] >= TIERS * pitch / 2
    columns = np.ceil((right - left) / LENGTHS[role])
    section = np.minimum(np.floor((x - left) / (right - left) * columns), columns - 1)
    section[end] = 0
    ids = np.flatnonzero(valid)
    if len(ids):
        key = np.column_stack((role[ids], side[ids], tier[ids], section[ids])).astype("i4")
        order = np.lexsort(key.T)
        boundaries = np.nonzero(np.diff(key[order], axis=0).any(axis=1))[0] + 1
        for block in np.split(order, boundaries):
            idx = ids[block]
            name = tuple(key[block[0]])
            patches.setdefault(name, []).append((group, xyz[idx], normal[idx], rgb[idx]))
    return rgb[valid].sum(axis=0)


def _rectangle(role, pieces, layout):
    """Fit a patch's size and centre, preserving every dimmer's separate power."""
    left, right, half, _, pitch = layout
    points = np.vstack([p for _, p, _, _ in pieces])
    normals = np.vstack([n for _, _, n, _ in pieces])
    rgb = np.vstack([power for _, _, _, power in pieces])
    weights = rgb @ LUMA
    centre = np.average(points, weights=weights, axis=0)
    anchor = centre if role == CANOPY else points[np.argmin(np.sum((points - centre) ** 2, axis=1))]
    normal = np.average(normals, weights=weights, axis=0)
    normal /= np.linalg.norm(normal)
    # Match the UE rectangle's local width axis, including the end walls.
    across = np.cross(normal, [0, 1, 0] if abs(normal[0]) > 0.95 else [1, 0, 0])
    across /= np.linalg.norm(across)
    axes = np.stack((np.cross(across, normal), across))
    # A uniformly emitting rectangle of width w has variance w²/12.
    variance = np.average(((points - centre) @ axes.T) ** 2, weights=weights, axis=0)
    span = (right - left) / math.ceil((right - left) / LENGTHS[role])
    width, height = np.maximum(np.sqrt(12 * variance), BIAS)
    if role != END:
        width = min(width, span)
    # Keep the local cutoffs short to limit leakage across unshadowed beds.
    # Broader patches must reach the opposite lip and half the rack height.
    reach = pitch
    if role in (WALL, FASCIA, END):
        distance = abs(anchor[1]) + half if role != END else LENGTHS[RACK]
        reach = math.hypot(distance, TIERS * pitch / 2)
    elif role in (FLOOR, CEILING):
        reach = TIERS * pitch
    margin = 1.25 if role in (RACK, UNDERSIDE, CANOPY) else math.sqrt(2)
    radius = margin * math.hypot(width / 2, height / 2, reach)
    transfer = {}
    for group, _, _, power in pieces:
        transfer[group] = transfer.get(group, 0) + power.sum(axis=0)
    return {
        "surface": SURFACES[role],
        "center": anchor.tolist(),
        "normal": normal.tolist(),
        "width": width,
        "height": height,
        "radius": radius,
        "contributors": [{"group": g, "rgb": value.tolist()} for g, value in sorted(transfer.items())],
    }


def _banks(manifest, groups, source):
    """Map physical rows and aisle centres to the common six-tier transport model."""
    half, lip, pitch = (manifest[k] for k in ("half_width", "first_lip", "pitch"))
    rows = []
    if source is None:
        if "layout_hash" in manifest:
            raise ValueError("原生 L1 回光需要 --layout 指向对应的冻结布局")
        strips = [f for f in manifest["fixtures"] if f["group"] != ROOF] or manifest["fixtures"]
        left = min(f["center"][0] - f["width"] / 2 for f in strips)
        right = max(f["center"][0] + f["width"] / 2 for f in strips)
        # Preserve the two-bank sample's random draw order and the installed tiers.
        for side in (-1, 1):
            first = TIERS if side < 0 else 0
            tiers = [i for i in range(TIERS) if first + i in groups]
            rows.append((side * half, side * (half + LEAF_DEPTH), tiers))
        centres = [0.0]
    else:
        from ..layout import aisle_specs, layout_digests, load_layout

        layout = load_layout(source)
        if any(manifest.get(k) != v for k, v in layout_digests(layout).items()):
            raise ValueError("回光布局与原生场地版本不符")
        lanes = aisle_specs(layout)
        left, right = lanes[0]["start_x_m"], lanes[0]["end_x_m"]
        centres = sorted(a["center_y_m"] for a in lanes)
        if any((a["start_x_m"], a["end_x_m"], a["width_m"]) != (left, right, 2 * half) for a in lanes):
            raise ValueError("回光模型仅支持等宽、纵向对齐的直廊")
        for rack in sorted(layout["racks"], key=lambda r: r["y"]):
            if (rack["first_lip_m"] != lip or rack["pitch_m"] != pitch or rack["levels"] != TIERS
                    or rack["depth_m"] < LEAF_DEPTH or rack["yaw_deg"]):
                raise ValueError("回光模型需要等层距的六层平行架，架深须容纳冠层")
            y = rack["y"]
            rows.append((y - LEAF_DEPTH / 2, y + LEAF_DEPTH / 2, list(range(TIERS))))
    return (left, right, half, lip, pitch), rows, np.asarray(centres)


def bake(
    folder: Path,
    *,
    bounces=2,
    throw=OUTER_THROW,
    inner_throw=INNER_THROW,
    canopy=False,
    leaf_albedo=LEAF_ALBEDO,
    layout_source=None,
):
    """Write deterministic transport beside this variant's scene.json."""
    from embreex.mesh_construction import TriangleMesh
    from embreex.rtcore_scene import EmbreeScene
    from scipy.stats import qmc

    if bounces not in (1, 2) or not 0 <= throw < math.inf:
        raise ValueError("反射次数应为 1 或 2，直射半径应为非负有限数")
    if not 0 < inner_throw < math.inf:
        raise ValueError("内排灯照射半径须为正有限数")
    if canopy and (len(leaf_albedo) != 3 or not all(0 <= c <= 1 for c in leaf_albedo)):
        raise ValueError("叶片反射率须为 0 到 1 的线性 RGB")
    manifest = json.loads((folder / "scene.json").read_bytes())
    groups = {}
    for fixture in manifest.get("fixtures", []):
        group = fixture["group"]
        w, h, center = fixture["width"], fixture["height"], fixture["center"]
        if (
            not isinstance(group, int)
            or not 0 <= group <= ROOF
            or (layout_source is not None and group != ROOF and type(fixture.get("outer")) is not bool)
            or len(center) != 3
            or not np.isfinite([w, h, *center]).all()
            or min(w, h) <= 0
        ):
            raise ValueError("无效灯组编号、位置或发光尺寸")
        groups.setdefault(group, []).append(fixture)
    points, _, slots, faces, pitch, hashes = _static(folder)
    if (not groups or not len(faces) or not np.isscalar(pitch) or not 0 < pitch < math.inf
            or not np.isfinite(points).all()):
        raise ValueError("缺少有效静态几何、灯具或层距")
    layout, rows, centres = _banks(manifest, groups, layout_source)
    boundaries = (centres[1:] + centres[:-1]) * 0.5
    surfaces = _surfaces(folder, manifest, slots)
    scene = EmbreeScene()
    TriangleMesh(scene, points, faces)
    samples = qmc.Sobol(d=6, seed=802).random_base2(RAY_BITS).astype("f4")
    layer = ((*layout, rows), leaf_albedo) if canopy else None
    patches, totals = [{} for _ in centres], []
    for group, fixtures in sorted(groups.items()):
        retained = np.zeros(3)
        energies = np.zeros((2, 3))
        rays = _trace(
            scene, fixtures, samples, faces, slots, surfaces, layout[2], throw, bounces, layer, inner_throw
        )
        for order, hits in enumerate(rays):
            energies[order] = hits[2].sum(axis=0)
            if layout_source is None:
                retained += _bin(patches[0], group, hits, layout)
                continue
            # The nearest aisle owns a hit exactly once. Keep ray origins in global
            # coordinates for the next bounce, fitting each reflector in its aisle.
            owners = np.searchsorted(boundaries, hits[0][:, 1], side="right")
            for i, centre in enumerate(centres):
                mask = owners == i
                if mask.any():
                    local = tuple(field[mask] for field in hits)
                    local[0][:, 1] -= centre
                    retained += _bin(patches[i], group, local, layout)
        totals.append(
            {
                "group": group,
                "emitted": sum(f["width"] for f in fixtures),
                "reflected": energies[0].tolist(),
                "secondary": energies[1].tolist(),
                "retained": retained.tolist(),
            }
        )
    lights = []
    for centre, lane in zip(centres, patches, strict=True):
        for key, pieces in sorted(lane.items()):
            light = _rectangle(key[0], pieces, layout)
            light["center"][1] += float(centre)
            lights.append(light)
    result = dict(
        **hashes,
        rays_per_fixture=len(samples),
        bounces=bounces,
        throw=throw,
        inner_throw=inner_throw,
        groups=totals,
        lights=lights,
    )
    if layout_source is not None:
        result["layout_hash"] = manifest["layout_hash"]
        result["aisle_centres_m"] = centres.tolist()
    if canopy:
        result["canopy"] = {
            "bottom": LEAF_BOTTOM,
            "top": LEAF_TOP,
            "depth": LEAF_DEPTH,
            "extinction": EXTINCTION,
            "albedo": list(leaf_albedo),
        }
    (folder / "bounce.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--folder", type=Path, required=True)
    parser.add_argument("--layout", dest="layout_source", type=Path, help="原生多廊的冻结 L1 布局")
    parser.add_argument("--bounces", type=int, choices=(1, 2), default=2)
    parser.add_argument("--canopy", action="store_true", help="按平均冠层截获和散射光线，不读取植株姿态")
    parser.add_argument(
        "--leaf-albedo",
        type=float,
        nargs=3,
        default=LEAF_ALBEDO,
        metavar=("R", "G", "B"),
        help="冠层反射率，线性 RGB，仅 --canopy 生效",
    )
    parser.add_argument(
        "--throw", type=float, default=OUTER_THROW, help="外排灯照射半径 (m)，0 表示无截断参考"
    )
    parser.add_argument("--inner-throw", type=float, default=INNER_THROW, help="内排两列灯的照射半径 (m)")
    result = bake(**vars(parser.parse_args()))
    print(
        f"{len(result['lights'])} 个反射面光源，{len(result['groups'])} 个独立灯组，追踪 {result['bounces']} 次反射"
    )
