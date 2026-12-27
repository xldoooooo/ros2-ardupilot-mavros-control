"""Rack-end hardware clearances and intake profile in the display kit."""

import numpy as np

from visual_simulation.factory.textures import crop_palette
from visual_simulation.ue.site_racks import _fan


def test_blower_face_and_shutter_are_round_and_recessed():
    vertices, indices = _fan()
    uv = np.floor(vertices[:, 6:8] * 8).astype(int)
    tiles = uv[:, 0] + 8 * uv[:, 1]

    def points(name):
        return vertices[tiles == list(crop_palette()).index(name), :3]

    def radius(p):
        return np.linalg.norm(p[:, 1:] - [0, .184], axis=1)

    body = points("icefan")
    mouth = points("board")
    shutter = points("offwhite")
    # A frontal square ventilator would have four corners outside the drum.
    assert .155 <= radius(body).max() <= .161
    assert .09 <= radius(mouth).max() <= .095
    assert .054 <= radius(mouth).min() <= .058
    assert mouth[:, 0].min() < shutter[:, 0].min() < shutter[:, 0].max() < body[:, 0].min()
    assert len(shutter) > 0 and radius(shutter).max() < .058
    # Several distinct horizontal blades across the mouth, with air gaps.
    heights = np.unique(shutter[:, 2])
    assert np.sum(np.diff(heights) > .005) >= 4
    assert np.ptp(shutter[:, 1]) > .10 and np.ptp(heights) > .09
    assert indices.size // 3 <= 3940  # The previous square fan in R76.


def test_blower_fits_between_decks_and_inside_the_existing_west_clearance():
    vertices, indices = _fan()
    lo, hi = vertices[:, :3].min(axis=0), vertices[:, :3].max(axis=0)
    assert -.28 <= lo[0] < -.26 and hi[0] == 0
    np.testing.assert_allclose([lo[1], hi[1]], [-.2025, .2025], atol=1e-6)
    assert hi[2] - lo[2] < .478
    assert np.isfinite(vertices).all()
    np.testing.assert_allclose(np.linalg.norm(vertices[:, 3:6], axis=1), 1, atol=1e-6)
    a, b, c = vertices[indices.reshape(-1, 3), :3].transpose(1, 0, 2)
    normal = vertices[indices.reshape(-1, 3), 3:6].mean(axis=1)
    assert np.all((np.cross(b - a, c - a) * normal).sum(axis=1) > 0)
    uv = vertices[:, 6:8] * 8
    assert np.all(np.ptp(np.floor(uv[indices.reshape(-1, 3)]), axis=1) == 0)
    assert abs(uv % 1 - .5).max() <= .475001
