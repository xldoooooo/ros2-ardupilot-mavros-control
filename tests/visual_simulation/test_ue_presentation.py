"""The alternate foliage shares the solver and never duplicates a truss."""

from collections import Counter, defaultdict

import numpy as np

from visual_simulation.factory import checked_asset
from visual_simulation.factory.rig import Rig
from visual_simulation.ground import Ground
from visual_simulation.ue.presentation import OUTLINES, _patches, _patterns


def test_outline_selection_and_patch_ownership():
    """Verify a reused bay and the local joint sets at every screen-size threshold."""
    world = Ground("strawberry_fuyang").scene["world"]
    hall = Rig(checked_asset(world, "hall"), world["origin"])
    parts = [p for p in hall.parts if p.count]
    assignments = _patterns([vars(p) for p in parts])
    patterns = defaultdict(set)
    for part in parts:
        patterns[part.mesh].add(assignments[part.name])
    for mesh, count in Counter(p.mesh for p in parts).items():
        assert len(patterns[mesh]) == min(count, len(OUTLINES))

    part = next(p for p in parts if p.name == "crop-north-4-3")
    patches = _patches(hall, part)
    organs = hall.organs[part.begin:part.begin + part.count]
    changed = False
    for lod in range(3):
        for variant in (1, 2):
            seen = []
            for (k, layer), levels in patches.items():
                if layer not in (0, variant):
                    continue
                v, indices = levels[lod]
                local = np.unique(v[indices, 8]).astype(int)
                assert all((organs[j][0] in ("leaf", "small")) == bool(layer) for j in local)
                if layer == 2:
                    other = patches[k, 1][lod][0]
                    changed |= not np.array_equal(v[:, :3], other[:, :3])
                    np.testing.assert_array_equal(np.unique(other[:, 8]), local)
                seen.extend(local)
            assert sorted(seen) == list(range(part.count))
    assert changed
