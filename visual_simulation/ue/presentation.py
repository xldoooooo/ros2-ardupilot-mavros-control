"""Build the short acceptance bay and the presentation meshes from the same rig.
Each camera selects the foliage and fruit LOD of each patch independently.
Only the renderer uses these assets. Solver indices refer to the original hall.
"""

import numpy as np

from .airframe import aircraft_meshes
from .botany import leaf_mesh, plant_mesh
from .industrial import SAMPLE, SAMPLE_ENDS, industrial_meshes
from .interior import interior_meshes

PATCHES = 4  # Half-metre clusters on the Fuyang rack, with no split through an organ.
# Alternate complementary patterns before reusing a pair of neighbouring patches.
OUTLINES = (0, 15, 5, 10, 9, 6, 12, 3, 2, 13, 4, 11, 8, 7, 1, 14)


def _patterns(parts):
    """Keep the same bay in the two exports while varying the repeated two-metre prototypes."""
    counters, patterns = {}, {}
    for part in sorted(parts, key=lambda p: abs(p["center"][0] - 6)):
        if part["count"]:
            proto = part["mesh"]
            n = counters.get(proto, 0)
            patterns[part["name"]] = OUTLINES[n % len(OUTLINES)]
            counters[proto] = n + 1
    return patterns


def _patches(hall, part):
    """Group entire petioles and trusses by their rest roots, including all three LODs."""
    organs = hall.organs[part.begin:part.begin + part.count]
    roots = np.array([o[1][0] for o in organs]) - part.center[0]
    bins = np.clip(np.floor((roots + 1) * (PATCHES / 2)).astype(int), 0, PATCHES - 1)
    foliage = np.array([o[0] in ("leaf", "small") for o in organs])
    # Two alternative canopies share the same trusses and their costly seed geometry.
    levels = {}
    for lod in range(3):
        for variant, generate in enumerate((plant_mesh, leaf_mesh)):
            vertices, ids = generate(hall, part, lod)
            faces = ids.reshape(-1, 3)
            joint = vertices[faces[:, 0], 8].astype(int)
            layer = foliage[joint].astype(int) * (variant + 1)
            owner = 3 * bins[joint] + layer
            for group in np.unique(owner):
                key = divmod(int(group), 3)
                used, inverse = np.unique(faces[owner == group].ravel(), return_inverse=True)
                levels.setdefault(key, []).append((vertices[used], inverse.ravel().astype("<u4")))
    if any(len(group) != 3 for group in levels.values()):
        raise ValueError(f"Inconsistent organ assignment across LODs: {part.name}")
    return levels


def build(hall, aircraft, crop, parts, meshes, *, sample):
    """Replace render geometry without moving body pivots or renumbering plant instances."""
    structure, fixtures = industrial_meshes(hall, crop, sample=sample)
    structure.update(interior_meshes(hall, sample=sample))
    body = aircraft_meshes(aircraft)
    originals = {part.name: part for part in hall.parts}
    patterns = _patterns(parts)
    blocks, linked, result, prototypes = {}, {}, [], []

    def register(mesh):
        prototypes.append(mesh)
        return len(prototypes) - 1

    for item in parts:
        name = item["name"]
        x = item["center"][0]
        if item["count"]:
            if sample and not SAMPLE[0] <= x <= SAMPLE[1]:
                continue
            proto = item["mesh"]
            if proto not in blocks:
                blocks[proto] = _patches(hall, originals[name])
            for k in range(PATCHES):
                if sample and ((x == SAMPLE[0] and k < PATCHES // 2) or (x == SAMPLE[1] and k >= PATCHES // 2)):
                    continue
                for layer in (0, 1 + ((patterns[name] >> k) & 1)):
                    patch = blocks[proto].get((k, layer))
                    if patch is None:
                        continue
                    key = (proto, k, layer)
                    if key not in linked:
                        linked[key] = [register(mesh) for mesh in patch]
                    lods = linked[key]
                    suffix = "-leaves" if layer else ""
                    result.append(dict(item, mesh=lods[0], lods=lods[1:], name=f"{name}-{k}{suffix}",
                                       foliage=bool(layer)))
            continue
        if sample and name.startswith(("post-", "fans-", "plate-", "bracket-")) and not SAMPLE[0] <= x <= SAMPLE[1]:
            continue
        if sample and name in ("west", "east"):
            # Close the short room with the original doors beyond the cut ends.
            item = dict(item, center=[SAMPLE_ENDS[0 if name == "west" else 1], *item["center"][1:]])
        if name in structure:
            mesh = structure[name]
        elif item["body"]:
            mesh = body[name]
        else:
            mesh = meshes[item["mesh"]]
        # Share repeated rack modules but never their transforms or light group IDs.
        key = id(mesh[0])
        if key not in linked:
            linked[key] = register(mesh)
        result.append(dict(item, mesh=linked[key]))
    return result, prototypes, fixtures
