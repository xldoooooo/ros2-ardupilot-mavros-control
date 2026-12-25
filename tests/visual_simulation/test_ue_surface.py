"""Close-up fruit must retain the same seeded pockets across cylindrical UV0 seams."""

import numpy as np
import pytest

from visual_simulation.ue.surface import TILE, _pockets, refine


def test_fruit_wraps_across_uv_seam():
    axis = np.linspace(0, 1, TILE)
    pit, dome, seed, gold = _pockets(*np.meshgrid(axis, axis), np.random.default_rng(854))
    assert np.any(seed[:, 0])  # Exercise a seed that actually straddles U=0.
    for channel in (pit, dome, seed, gold):
        np.testing.assert_allclose(channel[:, 0], channel[:, -1], atol=np.finfo("f4").eps)


def test_invalid_source_keeps_previous_atlas(tmp_path):
    prior = tmp_path / "hall-fine.png"
    prior.write_bytes(b"existing")
    with pytest.raises(ValueError, match="8×8"):
        refine(b"not an image", tmp_path)
    assert prior.read_bytes() == b"existing"
