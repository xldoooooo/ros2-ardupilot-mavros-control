"""Inspect only the display troughs, without generating a farm or starting UE."""

import numpy as np
import pytest
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components

from visual_simulation.factory.textures import crop_palette
from visual_simulation.ue.site_racks import POTS, _trough, soil_variants
from visual_simulation.ue.soil import grade

TILES = np.array(list(crop_palette()))
MIX = ("earth", "bin", "wrap", "wood", "oldleaf", "petal")


@pytest.fixture(scope="module")
def beds():
    base = {name: [_trough(i, lod) for lod in range(3)] for i, name in enumerate(("bed", "bed-1", "bed-2"))}
    return base | {name: levels for name, levels, _ in soil_variants()}


def _tiles(v):
    return TILES[np.floor(v[:, 6:8] * 8).astype(int) @ [1, 8]]


def _hardware(v, ids):
    faces = ids.reshape(-1, 3)
    return v[faces[~np.isin(_tiles(v)[faces[:, 0]], MIX)]]


def _check_mound(tri, x):
    # Compare regions across the actual triangle planes. A central spike
    # or the lowered end walls alone should not count as a broad rise.
    u, v = np.meshgrid(np.linspace(-1, 1, 41), np.linspace(-1, 1, 21))
    z = grade(tri, np.stack((x + .221 * u, .2235 + .101 * v), axis=2))
    centre = z[(abs(u) <= .33) & (abs(v) <= .33)].mean()
    for axis in (u, v):
        rise = centre - z[abs(axis) > .8].mean()
        assert .0004 < rise < .003


def test_mix_changes_only_soil_and_keeps_coarse_levels_light(beds):
    for base in ("bed", "bed-1", "bed-2"):
        for mix in range(4):
            name = f"{base}-soil-{mix}" if mix else base
            for lod, (v, ids) in enumerate(beds[name]):
                np.testing.assert_array_equal(_hardware(v, ids), _hardware(*beds[base][lod]))
                assert len(ids) // 3 <= (7000, 432, 256)[lod]
                tiles = _tiles(v)
                if lod:
                    assert not np.isin(tiles, MIX[1:]).any()
                    faces = ids.reshape(-1, 3)
                    for x in POTS:
                        soil = (tiles == "earth") & (abs(v[:, 0] - x) < .24)
                        _check_mound(v[faces[soil[faces[:, 0]]], :3].astype(float), x)
                else:
                    assert len(v) < 7000
                    assert set(MIX[:4]) <= set(tiles)
    for a, b in zip(_trough(2, 0, 3), beds["bed-2-soil-3"][0]):
        np.testing.assert_array_equal(a, b)


def test_distinct_surfaces_support_crowns_and_each_piece_of_litter(beds):
    profiles, counts = set(), []
    for levels in beds.values():
        v, ids = levels[0]
        tiles = _tiles(v)
        faces = ids.reshape(-1, 3)
        # Group by actual connectivity, independent of the number of sides on a grain.
        edges = (faces.ravel(), np.roll(faces, 1, axis=1).ravel())
        graph = csr_matrix((np.ones(len(ids)), edges), shape=(len(v), len(v)))
        _, group = connected_components(graph, directed=False)
        for x in POTS:
            inside = (abs(v[:, 0] - x) < .24) & np.isin(tiles, MIX)
            assert v[inside, 2].max() < -.002
            bed = np.bincount(group[inside & (tiles == "earth")]).argmax()
            tri = v[faces[group[faces[:, 0]] == bed], :3].astype(float)
            assert np.ptp(tri[..., 2]) > .004
            _check_mound(tri, x)
            profiles.add(tri[..., 2].tobytes())
            roots = np.stack(np.meshgrid(x + np.arange(-2, 3) * .1, np.linspace(.122, .192, 15)), axis=2)
            assert grade(tri, roots).min() >= -.006001
            loose = inside & (group != bed)
            gap = v[loose, 2] - grade(tri, v[loose, :2])
            pieces, indices = np.unique(group[loose], return_inverse=True)
            bottom, top = np.full(len(pieces), np.inf), np.full(len(pieces), -np.inf)
            np.minimum.at(bottom, indices, gap)
            np.maximum.at(top, indices, gap)
            assert (bottom <= 0).all() and (top > 0).all()
            counts.append([len(np.unique(group[loose & (tiles == name)])) for name in MIX])
    assert len(profiles) == 48
    assert np.ptp(counts, axis=0).min() > 0
