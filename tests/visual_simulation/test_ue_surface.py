"""Check the physical channels and registration of the UE surface atlases."""

import cv2
import numpy as np
import pytest

from visual_simulation.factory.textures import crop_palette
from visual_simulation.ue.surface import (
    CALYX,
    FOLIAGE,
    FRUIT,
    PAD,
    SLAB_PPM,
    TILE,
    TUBS,
    UV,
    ZINC,
    _berry,
    _calyx,
    _diodes,
    _leaf,
    _maps,
    _pockets,
    _pvc,
    _receptacle,
    _scans,
    _slot_wear,
    _steel,
    _substrate,
    _window,
    achene_positions,
    refine,
    refine_berries,
    refine_slab,
)


def test_fruit_wraps_across_uv_seam():
    axis = np.linspace(0, 1, TILE)
    pit, dome, seed, gold = _pockets(*np.meshgrid(axis, axis), np.random.default_rng(854))
    assert np.any(seed[:, 0])  # Exercise a seed that actually straddles U=0.
    for channel in (pit, dome, seed, gold):
        np.testing.assert_allclose(channel[:, 0], channel[:, -1], atol=np.finfo("f4").eps)


def test_fruit_colour_front_wraps_and_ripens_unevenly():
    axis = np.linspace(0, 1, TILE, dtype="f4")
    x, y = np.meshgrid(axis, axis)
    for name in FRUIT:
        rng = np.random.default_rng(802 + tuple(crop_palette()).index(name))
        channels = _berry(name, x, y, rng)
        for channel in channels:
            np.testing.assert_allclose(channel[:, 0], channel[:, -1], atol=.001)
        if name == "blush":
            # Ignore individual achenes and compare the two cheeks at the
            # same height, between the ivory shoulder and the red nose.
            green = channels[0][..., 1]
            bands = np.median(green.reshape(16, TILE // 16, 8, TILE // 8), axis=(1, 3))
            assert np.ptp(bands[6]) > 35
            assert bands[1].min() > bands[-2].max() + 100


@pytest.mark.parametrize("name", FRUIT)
def test_fruit_skin_colour_and_gloss(name):
    x, y = np.meshgrid(UV, UV)
    rng = np.random.default_rng(802 + tuple(crop_palette()).index(name))
    colour, height, rough, light = _berry(name, x, y, rng)
    skin = (y > .04) & (y < .96) & (height > .48) & (light > .29)
    low, median, high = np.percentile(rough[skin], (5, 50, 95))
    assert low > .33 and high - low > .07
    if name in ("greenfruit", "whitefruit"):
        assert .46 < median < .54
        # Both stages are light green, with a lighter second stage.
        green = np.median(colour[..., 1][skin])
        assert (175 < green < 195) if name == "greenfruit" else (195 < green < 215)
        for band in (y < .3, (y >= .3) & (y <= .7), y > .7):
            red, green, blue = colour[skin & band].T
            assert np.percentile(green - red, 5) > 22
            assert np.median(green - blue) > 60
    else:
        assert .38 < median < .45


def test_invalid_source_keeps_previous_atlas(tmp_path):
    prior = tmp_path / "hall-fine.png"
    prior.write_bytes(b"existing")
    with pytest.raises(ValueError, match="8×8"):
        refine(b"not an image", tmp_path)
    assert prior.read_bytes() == b"existing"


def test_close_atlas_matches_geometric_achenes(tmp_path):
    """Each kernel is higher than its contact and has its own cuticle finish."""
    refine_berries(tmp_path)
    colour = cv2.imread(str(tmp_path / "berries-fine.png"))
    relief = cv2.imread(str(tmp_path / "berries-relief.png"))
    assert colour.shape == relief.shape == (4096, 8192, 3)
    tile_h, tile_w = colour.shape[0] // 2, colour.shape[1] // 2
    # The pale shoulder of a turning berry transitions through coral to red.
    rows = ((PAD + (1 - 2 * PAD) * np.array([0.08, 0.40, 0.75])) * tile_h).astype(int)
    shoulder, blush, tip = np.median(colour[rows, tile_w:, ::-1], axis=1)
    assert shoulder[1] > shoulder[0] and blush[0] > max(shoulder[0], tip[0])
    assert shoulder[1] > blush[1] > tip[1]
    for index, name in enumerate(("ripe", "blush", "greenfruit", "whitefruit")):
        u, v, width, height, tilt, _ = achene_positions(name).T
        # In this frame the kernel ends near 0.42, the floor is just outside it
        # and the shoulder of the socket is beyond one radius.
        y = ((index // 2 + PAD + (1 - 2 * PAD) * (v + 0.11 * height)) * tile_h).astype(int)
        x = (u + width * (np.array([[0.0], [0.5], [1.08]]) - 0.11 * tilt)) % 1
        x = ((index % 2 + PAD + (1 - 2 * PAD) * x) * tile_w).astype(int)
        seed, pit, rim = relief[y, x]
        assert np.all(seed[:, 0] < pit[:, 0])
        assert np.all(seed[:, 2] > pit[:, 2])
        assert np.all(rim[:, 2] > pit[:, 2])
        # Ripening changes gloss on the fruit but leaves the dry seed intact.
        if name in ("ripe", "blush"):
            assert seed[:, 1].mean() > pit[:, 1].mean()
        else:
            assert seed[:, 1].mean() < pit[:, 1].mean()
            # Both immature tiles stay green from the shoulder to the tip.
            left = (index % 2) * tile_w
            bands = colour[tile_h + rows, left:left + tile_w]
            blue, green, red = np.median(bands, axis=1).T
            assert np.all(green > red + 22) and np.all(green > blue + 60)


def test_leaf_blades_transmit_more_light_than_midribs():
    """The midrib is in the centre of all the UV islands, including older blades."""
    x, y = np.meshgrid(UV, UV)
    scans = _scans(x, y)
    for name in FOLIAGE:
        _, _, _, light = _leaf(name, scans[name], x, y, np.random.default_rng(0))
        assert light[:, TILE // 2].mean() < light[:, TILE // 4].mean()
        assert light[:, TILE // 2].mean() < light[:, 3 * TILE // 4].mean()


def test_leaf_relief_tapers_at_converging_uvs():
    """Keep the raised tissue glossy without projecting ridges into a single vertex."""
    x, y = np.meshgrid(UV, UV)
    scans = _scans(x, y)
    for name in FOLIAGE:
        if name == "oldleaf":
            continue
        _, height, rough, _ = _leaf(name, scans[name], x, y, np.random.default_rng(0))
        assert np.ptp(height[y <= 0]) == np.ptp(height[y >= 1]) == 0
        low, high = np.percentile(height, [10, 90])
        assert rough[height > high].mean() < rough[height < low].mean()


def test_sepal_midrib_and_margins():
    """Both reserved hall slots have a raised midrib and translucent margins."""
    x, y = np.meshgrid(UV, UV)
    scans = _scans(x, y)
    slots = [tuple(crop_palette()).index(name) for name in CALYX]
    assert slots == [18, 19]
    green = []
    for name, index in zip(CALYX, slots):
        colour, relief = _maps(*_calyx(name, scans, x, y, np.random.default_rng(802 + index)))
        edge, rib = np.argmin(abs(UV)), TILE // 2
        centre = relief[:, rib]
        blade = relief[:, TILE // 4]
        assert centre[:, 2].mean() > blade[:, 2].mean()
        assert centre[:, 0].mean() < blade[:, 0].mean() < relief[:, edge, 0].mean()
        assert colour[:, rib, 1].mean() > colour[:, TILE // 4, 1].mean()
        green.append(colour[..., 1].mean())
    assert green[0] < green[1]


def test_inspection_glass_keeps_reflections_out_of_the_atlas():
    """The polished core reflects the room while condensation softens the edges."""
    cell = tuple(crop_palette()).index("window")
    assert cell == 12  # Only this hall tile can go below the general 0.13 roughness floor.
    x, y = np.meshgrid(UV, UV)
    colour, relief = _maps(*_window(x, y, np.random.default_rng(802 + cell)))
    assert not relief[..., 0].any()
    rough = relief[..., 1] / 255
    # Compare the centre with a 16 mm mineral line and the seal at the top of the pane.
    u = TILE // 2
    line = np.argmin(abs(UV * 819 - 16))
    edge = np.argmin(abs(UV))
    assert np.median(rough[u // 2:-u // 2, u // 2:-u // 2]) < 0.13 < np.median(rough[line])
    assert np.median(rough[line]) < np.median(rough[edge])
    # Ten mm in from both sides is still inside the rounded gasket, unlike a straight edge.
    i, j = np.argmin(abs(UV * 819 - 10)), np.argmin(abs(UV * 681 - 10))
    np.testing.assert_array_equal(colour[i, j], colour[edge, u])
    assert colour[i, j].mean() < colour[i, u].mean()


def test_strip_lens_coverage_matches_the_sixteen_chips():
    """A 200 mm grow light has fourteen white and two pink emitters."""
    colour, relief = _maps(*_diodes(*np.meshgrid(UV, UV)))
    row = TILE // 2
    mask = relief[row, (UV >= 0) & (UV <= 1), 0]
    assert np.count_nonzero(np.diff(mask > 0)) == 32
    positions = (np.arange(16) + 0.5) / 16
    centres = ((PAD + (1 - 2 * PAD) * positions) * TILE).astype(int)
    assert np.all(relief[row, centres, 0] == 255)
    assert not relief[[0, -1], :, 0].any()
    blue, green, red = colour[row, centres].T
    np.testing.assert_array_equal(np.flatnonzero((red > blue) & (blue > green)), [3, 11])


def test_flower_receptacle_has_one_colour_and_height_at_the_pole():
    """The top fan of triangles shares one physical point at V = 0.96."""
    u = np.linspace(0, 1, 64, dtype="f4")
    v = np.array([0.56, 0.96], "f4")
    for channel in _maps(*_receptacle(*np.meshgrid(u, v), np.random.default_rng(0))):
        assert np.any(np.ptp(channel[0], axis=0))
        assert not np.any(np.ptp(channel[1], axis=0))


def test_punched_steel_and_tub_samples():
    """Two mirrored 8 mm slots taper to 4 mm necks. Panels have no punch marks."""
    assert [tuple(crop_palette()).index(name) for name in ZINC] == [2, 1, 10, 11]
    for sign in (-1, 1):
        for row in (0, 50):
            u = 0.5 + sign * np.array([0, 8, 13, 19]) / 80
            v = (row + np.array([[24], [36]])) / 100
            head, neck = _slot_wear(u, v)
            assert head[1] == head[2] == neck[2] == 1
            assert neck[1] < head[1]
            assert head[0] < head[3] < head[2]

    x, y = np.meshgrid(UV, UV)
    scans = _scans(x, y)
    rng = np.random.default_rng(802)
    for name in ZINC:
        colour, relief = _maps(*_steel(name, scans[name], scans["rust"], x, y, rng))
        assert not relief[..., 0].any()
        assert np.ptp(relief[..., 2])
        # The brighter crystalline regions retain the lower scanned roughness.
        green = colour[..., 1]
        bright = green > green.mean()
        assert relief[..., 1][bright].mean() < relief[..., 1][~bright].mean()
    fresh, stained = [_pvc(name, scans[name], y, rng)[0][..., 2] for name in TUBS]
    assert stained.mean() < fresh.mean()
    # Mineral trails begin below the feed line and fade before the lower lip.
    top = (y >= 0) & (y < 0.25)
    lower = (y >= 0.5) & (y < 0.75)
    assert stained[top].std() > fresh[top].std()
    assert stained[top].std() > stained[lower].std()


def test_wet_pores_scatter_less_than_raised_substrate():
    """The bottom of a damp pore is smoother than the surrounding dry fibres."""
    scans = _scans(*np.meshgrid(UV, UV))
    _, height, rough, _ = _substrate("earth", scans, np.random.default_rng(859))
    low, high = np.percentile(height, [10, 90])
    assert rough[height < low].mean() < rough[height > high].mean()


def test_slab_omits_baked_spill_and_keeps_metric_joint(tmp_path):
    """Changing light bands in the old floor must not leave a permanent reflection."""
    scene = {"background": {"bounds": [-1, -1, 1, 1]},
             "world": {"crop": {"aisle_width_m": 1, "seed": 802}}}
    path = tmp_path / "slab.jpg"
    source = np.full((160, 160, 3), (159, 147, 138), "u1")
    assert cv2.imwrite(str(path), source)
    refine_slab(tmp_path, scene)
    fine = (tmp_path / "slab-fine.png").read_bytes()
    source[64:96] = 255
    assert cv2.imwrite(str(path), source)
    original = path.read_bytes()
    refine_slab(tmp_path, scene)
    assert path.read_bytes() == original
    assert (tmp_path / "slab-fine.png").read_bytes() == fine
    blue, green, red = cv2.imread(str(tmp_path / "slab-fine.png")).mean(axis=(0, 1))
    assert red < green < blue < source[0, 0, 0]
    relief = cv2.imread(str(tmp_path / "slab-relief.png"))
    assert relief.shape == (2 * SLAB_PPM, 2 * SLAB_PPM, 3)
    assert not relief[..., 0].any()
    height = relief[..., 2].mean(axis=0)
    # The joint begins at x=0 and ends 9 mm further east.
    assert 0 < (height.argmin() - SLAB_PPM + 0.5) / SLAB_PPM < 0.009
    rough = relief[..., 1].mean(axis=1)
    for sign in (-1, 1):
        assert rough[round((1 + sign * 0.19) * SLAB_PPM)] < rough[SLAB_PPM]
