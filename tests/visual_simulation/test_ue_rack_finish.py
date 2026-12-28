"""The exhibition finish follows formed parts without adding geometry or emitter data."""

import numpy as np

from visual_simulation.factory.textures import crop_palette
from visual_simulation.ue.hard_surface import Mesh
from visual_simulation.ue.industrial import _fold, _slot_row
from visual_simulation.ue.site_racks import BANKS, _fan, _lamps, _trough


def _tiles(v):
    return np.array(list(crop_palette()))[np.floor(v[:, 6:8] * 8).astype(int) @ [1, 8]]


def test_pressed_steel_preserves_sample_and_only_marks_the_reveal():
    def stamp(formed):
        m = Mesh(formed=formed)
        _slot_row(m, 0., .014, .064, "post", 0., 0, 1)
        return m.finish()

    original, faces = stamp(False)
    v, new_faces = stamp(True)
    np.testing.assert_array_equal(faces, new_faces)
    assert not original[:, 10:12].any()
    np.testing.assert_array_equal(v[:, :10], original[:, :10])
    np.testing.assert_array_equal(v[:, 12:], original[:, 12:])
    tiles = _tiles(v)
    assert not v[tiles == "post", 10:12].any()
    assert v[tiles == "metal", 10].max() > .9
    assert v[tiles == "duct", 11].max() > .8


def test_fold_follows_the_section_through_reflection_and_uv_seams():
    for across in (False, True):
        m = Mesh(formed=True)
        _fold(m, -1, 1, (0, 0), [(0, 0), (4, 0), (4, 3), (8, 3)], "tray", across=across)
        v, _ = m.finish()
        raised = np.isclose(v[:, 0 if across else 1], .004) & np.isclose(v[:, 2], 0)
        recessed = np.isclose(v[:, 0 if across else 1], .004) & np.isclose(v[:, 2], .003)
        np.testing.assert_array_equal(raised, v[:, 10] > .99)
        np.testing.assert_array_equal(recessed, v[:, 11] > .99)


def test_blower_intake_socket_and_tray_keep_their_material_boundaries():
    v, _ = _fan()
    tiles = _tiles(v)
    ring = np.hypot(v[:, 1], v[:, 2] - .184)
    assert v[(tiles == "icefan") & np.isclose(ring, .160), 10].min() > .8
    assert v[(tiles == "board") & np.isclose(ring, .056), 11].min() > .5
    bed, _ = _trough(0, 0)
    tiles = _tiles(bed)
    assert bed[(tiles == "shell") & np.isclose(bed[:, 2], -.002), 10].max() > .8
    assert not bed[np.isin(tiles, ("earth", "wood", "bin", "petal", "label")), 10:12].any()
    lights, _, _ = _lamps(*BANKS[0][1:])
    for vertices, _ in lights:
        assert not vertices[vertices[:, 13] == 2, 10:12].any()
        assert np.all((vertices[:, 10:12] >= 0.) & (vertices[:, 10:12] <= 1.))
