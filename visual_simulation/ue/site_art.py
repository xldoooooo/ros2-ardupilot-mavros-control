"""Export the interchangeable UE display parts for both factories.

The layout and camera configuration stay outside this library. Assets use
the same metric, indexed Rig buffers and atlas packing as the six-metre bay.
"""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np

from .crops import crop_patch
from .export import SLAB, _quad_mesh, _write_geometry
from .site_floor_fuyang import fuyang_hardware
from .site_racks import DEPTH, rack_modules, soil_variants
from .site_room import room_modules
from .surface import SLAB_PPM, _concrete, _maps, _write

FINISH_SEED = {"fuyang": 802, "jiande": 219}
FARMS = tuple(FINISH_SEED)
FLOOR_SIZE = (2.8, 1.70)
SWATCH = (1024, 640)
GUTTER = 16
FINISHES = 3
VARIANTS = 6
SINGLES = 3
# Even slots carry two crowns, odd slots three. The middle four are
# vegetative and flowering-only pairs, the outer two have ripe trusses.
TRUSS_SEEDS = (14, 219, 116, 393, 112, 35)
TRUSS_COMPACTNESS = (.64, .06, .93, .72, .12, .36)
LEAF_COMPACTNESS = (.88, .56, .70, .96, .54, .80)
# Distance in metres withdrawn from the 55 mm limit. A short crown may
# reach out and a tall one can leave a strip of exposed substrate.
LEAF_SETBACK = (.015, .068, .043, .014, .074, .058)
TRUSS_SETBACK = (.003, .052, .068, .005, .000, .070)
SLAB_PIXELS = tuple(n - 2 * GUTTER for n in SWATCH)


def _smooth(t):
    t = np.clip(t, 0., 1.)
    return t * t * (3. - 2. * t)


def _border_scan(seed):
    """A common, periodic strip of real grain for any pair of neighbouring finishes."""
    # Both ends of a tile sample the same edge texel. Carry the texture through
    # that texel by wrapping a short overlap, in both directions at the corners.
    overlap = 48
    extent = tuple(n + overlap - 1 for n in SLAB_PIXELS)
    pixels = (round(m * SLAB_PPM * out / n) for m, out, n in zip(FLOOR_SIZE, extent, SLAB_PIXELS))
    sample = _concrete(np.random.default_rng([seed, FINISHES]), *pixels)
    scan = cv2.resize(sample, extent, interpolation=cv2.INTER_CUBIC).astype("f4")
    weight = _smooth(np.linspace(0, 1, overlap, dtype="f4"))[:, None, None]
    for strip in (scan, scan.swapaxes(0, 1)):
        strip[:overlap] = strip[:overlap] * weight + strip[-overlap:] * (1. - weight)
    return scan[:SLAB_PIXELS[1], :SLAB_PIXELS[0]]


def _epoxy(farm, index, border):
    """Preserve the original epoxy pigment without printing an old flight path."""
    path = Path(__file__).resolve().parents[1] / "factory" / farm / "slab.jpg"
    source = cv2.imread(str(path))
    if source is None:
        raise ValueError(f"缺少厂房地面色板 {path}")
    pigment = source[:len(source) // 5].mean(axis=(0, 1))[::-1] * np.float32((.70, .76, .80))
    rng = np.random.default_rng([FINISH_SEED[farm], index])
    width, height = (round(m * SLAB_PPM) for m in FLOOR_SIZE)
    sample = _concrete(rng, width, height)
    x, y = [abs(np.arange(n, dtype="f4") + .5 - n / 2) * m / n for n, m in zip(SLAB_PIXELS, FLOOR_SIZE)]
    dx, dy = FLOOR_SIZE[0] / 2 - x, FLOOR_SIZE[1] / 2 - y[:, None]
    distance = np.minimum(dx, dy)
    blend = _smooth((distance - .006) / .070)
    detail = cv2.resize(sample, SLAB_PIXELS, interpolation=cv2.INTER_CUBIC).astype("f4")
    disp, rough, luma = cv2.split(border + (detail - border) * blend[..., None])
    grain = (luma - 65) / 9

    def field(h, w):
        return cv2.resize(rng.standard_normal((h, w), dtype="f4"), SLAB_PIXELS, interpolation=cv2.INTER_CUBIC)

    # The transverse expansion joint remains visible. Adjacent strips along
    # the aisle share grain, height and roughness without a second joint.
    cut = np.clip((.006 - dx + .0007 * grain) / .003, 0, 1)
    seal = np.exp(-(dx / .014)**2)
    wear = blend * (field(16, 22) + .40 * field(64, 72))
    # Form closed pools inside each tile. Attenuating the runoff before
    # thresholding gives the rim and the reflective film the same contour.
    runoff = .72 * field(14, 13) + .23 * wear + .08 * grain
    wet = _smooth((distance - .040) / .110)
    water = wet * runoff - .94 - np.hypot(dy - .26 - .018 * wear, .017) / .135
    film = np.clip(4.1 * water, 0, 1)
    tide = np.exp(-((water + .09) / .12)**2)
    if farm == "fuyang":
        # The poured resin has a cooler cast than the warm rails, but the
        # aggregate is mostly buried. Keep the joint and pooled film in place.
        pigment *= (.97, .95, .865)
        tone = 2.5 * grain + 1.4 * wear - 20 * cut - 6 * seal - 14 * film + 4 * tide
        relief = .51 + (.012 * (disp - 151) + .008 * grain) * (1 - .9 * film) - .31 * cut
        finish = .54 + .009 * (rough - 173) + .012 * wear + .13 * cut - .29 * film
    else:
        tone = 6.7 * grain + 2.4 * wear - 26 * cut - 9 * seal - 16 * film + 5 * tide
        relief = .51 + (.027 * (disp - 151) + .017 * grain) * (1 - .9 * film) - .39 * cut
        finish = .56 + .013 * (rough - 173) + .016 * wear + .13 * cut - .29 * film
    # The final hardware mip is 1/32 of the base map. Protect its bilinear
    # samples from the darker Jiande row across the atlas boundary.
    return tuple(cv2.copyMakeBorder(image, GUTTER, GUTTER, GUTTER, GUTTER, cv2.BORDER_REPLICATE)
                 for image in _maps(pigment + tone[..., None], relief, finish, 0))


def _floor_material(directory):
    """Pack the two site finishes in a single mipmapped atlas."""
    fine = np.empty((len(FARMS) * SWATCH[1], FINISHES * SWATCH[0], 3), np.uint8)
    relief = np.empty_like(fine)
    for row, farm in enumerate(FARMS):
        border = _border_scan(FINISH_SEED[farm])
        for col in range(FINISHES):
            y, x = row * SWATCH[1], col * SWATCH[0]
            region = np.s_[y:y + SWATCH[1], x:x + SWATCH[0]]
            fine[region], relief[region] = _epoxy(farm, col, border)
    _write(directory, "slab", fine, relief)


def _floors():
    x, y = (v * .5 for v in FLOOR_SIZE)
    points = np.array([[-x, y, -.0003], [x, y, -.0003], [x, -y, -.0003], [-x, -y, -.0003]])
    for row, farm in enumerate(FARMS):
        for col in range(FINISHES):
            name = "floor" if row == 0 else f"floor-{farm}"
            if col:
                name += f"-{col}"
            center, (v, ids) = _quad_mesh([(points, (0, 0, 1))], SLAB)
            v[:, :3] += center
            uv = (v[:, 6:8] * (np.array(SWATCH) - 2 * GUTTER - 1) + GUTTER + .5) / SWATCH
            v[:, 6:8] = (uv + (col, row)) / (FINISHES, len(FARMS))
            yield name, [(v, ids)], {"texture": "slab.jpg"}


def _plants(*, leaf_pose=0):
    species_list = ("strawberry",) if leaf_pose else ("strawberry", "lettuce", "tomato")
    suffix = "-leaf" if leaf_pose else ""
    for species in species_list:
        for tier, density in enumerate((0., .5, 1.)):
            for seed in range(VARIANTS if leaf_pose else VARIANTS + SINGLES):
                length = .50 if seed < VARIANTS else .25
                compact = LEAF_COMPACTNESS[seed] if leaf_pose else 0.
                levels, metadata = crop_patch(crop=species, density=density, seed=seed, length=length,
                                              depth=DEPTH / 2, leaf_pose=leaf_pose, compactness=compact,
                                              setback=LEAF_SETBACK[seed] if leaf_pose else 0.)
                if species == "strawberry" and length == .50:
                    metadata["compactness"] = compact
                yield f"crop-{species}-{tier}-{seed}{suffix}", levels, metadata


def _harvest():
    for tier, density in enumerate((0., .5, 1.)):
        for slot, seed in enumerate(TRUSS_SEEDS):
            compact = TRUSS_COMPACTNESS[slot]
            levels, metadata = crop_patch(seed=seed, density=density, depth=DEPTH / 2, compactness=compact,
                                          setback=TRUSS_SETBACK[slot])
            metadata["compactness"] = compact
            yield f"crop-strawberry-{tier}-{slot}-truss", levels, metadata


def library():
    """Collect the geometry once per prototype. No physical joint table is allocated here."""
    parts, meshes = [], []
    # Append optional poses last so existing prototype indices stay stable.
    for source in (rack_modules(), room_modules(), _floors(), _plants(), fuyang_hardware(), _plants(leaf_pose=1),
                   _harvest(), soil_variants()):
        for name, levels, metadata in source:
            first = len(meshes)
            count = len(metadata.get("joints", ()))
            for v, ids in levels:
                if (v.ndim != 2 or v.shape[1] != 14 or not np.isfinite(v).all() or
                        ids.ndim != 1 or not ids.size or ids.size % 3 or ids.min() < 0 or ids.max() >= len(v)):
                    raise ValueError(f"展示件顶点或索引无效 {name}")
                if count and ((v[:, 8] < 0).any() or (v[:, 8] >= count).any() or (v[:, 8] % 1).any()):
                    raise ValueError(f"植株局部关节越界 {name}")
                meshes.append((v, ids))
            part = dict(name=name, mesh=first, lods=list(range(first + 1, len(meshes))),
                        center=[0, 0, 0], begin=0, count=count, body=False, texture="hall.jpg")
            parts.append(part | metadata)
    manifest = dict(schema_version=1, library="site-art-v1", units="m", parts=parts, meshes=[],
                    bay_length_m=2., rack_depth_m=DEPTH, patch_length_m=.5, variants=VARIANTS,
                    floor_size_m=list(FLOOR_SIZE), finishes=FINISHES, single_variants=SINGLES,
                    strawberry_leaf_poses=2, strawberry_truss_seeds=list(TRUSS_SEEDS))
    return manifest, meshes


def export_site(output):
    """Publish a complete library in a fresh data root, preserving all existing scenes."""
    base = Path(output)
    target = base / "site"
    if target.exists():
        raise FileExistsError(f"展示件目录已存在，请选择新的输出目录 {target}")
    manifest, meshes = library()
    base.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=base) as temp:
        stage = Path(temp) / "site"
        _floor_material(stage)
        _write_geometry(stage, manifest, meshes)
        stage.rename(target)
    return target / "scene.json"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="新数据根目录，展示件在下一级 site 中")
    print(export_site(**vars(parser.parse_args())))
