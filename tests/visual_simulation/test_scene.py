"""Ground coordinates, editable layers and deliberately uneven tape intervals."""

from copy import deepcopy
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml

from visual_simulation.camera import Renderer, map_image, tag_image
from visual_simulation.scene import (
    generate_lines,
    geometry_signature,
    line_paths,
    load_scene,
    save_scene,
    tag_corners,
)


def test_exact_broken_intervals_and_controls():
    """Look straight down at every tape/gap midpoint on the requested 13 m track."""
    scene = load_scene("broken")
    expected = [(0.4, 1.2), (4.0, 4.15), (7.2, 11.6)]
    paths = line_paths(scene)
    assert np.allclose(paths, [[[a, 0], [b, 0]] for a, b in expected])
    cases = [(scene["lines"], [False, True, False, True, False, True, False]),
             ([], [False] * 7), ([0, 13], [True] * 7)]
    for lines, dark in cases:
        renderer = Renderer(dict(scene, lines=lines), "standard")
        for x, present in zip([0.2, 0.8, 2.6, 4.075, 5.6, 9.4, 12.3], dark, strict=True):
            pixel = renderer.render([x, 0, 1.5, 0, 0, 0])[240, 320, 0]
            assert (pixel < 100) == present
    # At this scale the map has 100 pixels per metre. Both edges fall on
    # integer pixel boundaries, including the 15-pixel short interval.
    image = map_image(scene, [0, -0.05, 13, 0.05], 1300, 10)
    columns = (np.min(image[:, :, 0], axis=0) < 100).astype(int)
    assert np.array_equal(np.flatnonzero(np.diff(np.r_[0, columns, 0])),
                          [40, 120, 400, 415, 720, 1160])


def test_directed_legs_curvature_and_outbound_return_overlap():
    """Distance grows along the directed chain. Positive offset points left."""
    scene = load_scene("broken")
    lines = [{"segment": 0, "start": 2, "end": 6, "offset": 0.1, "bend": -0.02},
             {"segment": 1, "start": 0.1, "end": 2.5, "offset": 0.1},
             {"segment": [0, 1], "start": 11, "end": 14},
             {"start": [5.0, 0.1], "end": [5.001, 0.1]},
             {"points": [[0, 0], [0, 1], [2, 1]]}]
    paths = line_paths(dict(scene, lines=lines))
    assert np.allclose(paths[0][[0, 16, -1]], [[2, 0.1], [4, 0.08], [6, 0.1]])
    assert np.allclose(paths[1], [[12.9, -0.1], [10.5, -0.1]])
    assert np.allclose(paths[2], [[11, 0], [13, 0], [12, 0]])
    assert np.isclose(np.linalg.norm(paths[3][1] - paths[3][0]), 0.001)
    assert np.array_equal(paths[4], lines[4]["points"])
    repeat = dict(scene, lines=[{"segment": [0, 1], "start": 0, "end": 26}])
    pose = [4, 0, 1.5, 0, 0, 0]
    assert np.array_equal(Renderer(repeat, "standard").render(pose),
                          Renderer(dict(scene, lines=[0, 13]), "standard").render(pose))


def test_generated_geometry_has_exact_coverage_and_replays(tmp_path):
    scene = load_scene("broken")
    options = {"coverage": 0.6, "length_range": (0.35, 2.1), "gap_range": (0.14, 1.2)}
    first = generate_lines(scene, **options, seed=1)
    assert first == generate_lines(scene, **options, seed=1)
    assert first != generate_lines(scene, **options, seed=2)
    starts, ends = np.array([(line["start"], line["end"]) for line in first]).T
    assert np.isclose((ends - starts).sum(), 13 * 0.6)
    assert np.all((ends - starts >= 0.35 - 1e-10) & (ends - starts <= 2.1 + 1e-10))
    gaps = starts[1:] - ends[:-1]
    assert np.all((gaps >= 0.14 - 1e-10) & (gaps <= 1.2 + 1e-10))
    assert starts[0] >= 0 and ends[-1] <= 13
    scene["lines"] = first
    path = tmp_path / "copy.json"
    save_scene(scene, path)
    assert load_scene(path) == scene
    with pytest.raises(ValueError, match="覆盖率"):
        generate_lines(scene, coverage=0.95, length_range=(1, 2), gap_range=(1, 2), seed=1)


def test_empty_layers_are_independent_and_tags_have_official_axes():
    assert not Renderer({}, "standard").annotations([0, 0, 1, 0, 0, 0])["lines"]
    tag = {"id": 2, "x": 2, "y": 1, "yaw_deg": 90, "size": 0.2}
    # Printed top points north. On the map its top-right is northeast.
    assert np.allclose(tag_corners(tag), [[1.9, 1.1, 0], [2.1, 1.1, 0],
                                          [2.1, 0.9, 0], [1.9, 0.9, 0]])
    scene = load_scene({"tags": [tag], "configured_tags": [dict(tag, id=1, x=99)]})
    pose = [2, 1, 1, 0, 0, 0]
    renderer = Renderer(scene, "standard")
    assert renderer.annotations(pose)["tags"][0]["id"] == 2
    scene["configured_tags"] = []
    assert np.array_equal(renderer.render(pose), Renderer(scene, "standard").render(pose))


def test_mosaic_switches_to_clean_texture_when_editing_any_feature(tmp_path):
    """Exercise automatic removal on a self-contained miniature photo mosaic."""
    clean = np.full((500, 500, 3), 198, np.uint8)
    bounds = [-0.5, -0.5, 0.5, 0.5]
    clear_path, baked_path = tmp_path / "clean.png", tmp_path / "mosaic.png"
    assert cv2.imwrite(str(clear_path), clean)
    scene = load_scene({"background": {"texture": str(clear_path), "bounds": bounds},
                        "tags": [{"id": 0, "x": 0, "y": 0, "size": 0.15}],
                        "lines": [{"start": [-0.4, 0], "end": [-0.2, 0]}]})
    baked = map_image(scene, bounds, 500, 500)
    assert cv2.imwrite(str(baked_path), baked)
    scene["background"].update(baked=True, texture=str(baked_path), editable_texture=str(clear_path),
                               baked_geometry=geometry_signature(scene))
    path = tmp_path / "elsewhere" / "scene.yaml"
    save_scene(scene, path)
    saved = yaml.safe_load(path.read_text())
    assert not Path(saved["background"]["editable_texture"]).is_absolute()
    original = load_scene(path)
    assert original["background"]["baked"]
    assert np.array_equal(map_image(original, bounds, 500, 500), baked)
    edited = deepcopy(original)
    edited["tags"][0]["x"] = 0.3
    edited["lines"] = []
    image = map_image(edited, bounds, 500, 500)
    assert np.array_equal(image[:, :330], clean[:, :330])
    assert image[:, 330:].min() < 20
    edited["tags"] = []
    assert np.array_equal(map_image(edited, bounds, 500, 500), clean)
    assert original["background"]["baked"]  # A separate comparison stays unchanged.


def test_changing_tag_identity_never_reuses_the_old_photograph(tmp_path):
    path = tmp_path / "print.png"
    photo = np.full((40, 40, 3), 123, np.uint8)
    assert cv2.imwrite(str(path), photo)
    tag = {"id": 0, "texture": path, "texture_id": 0, "texture_family": "tag36h11",
           "border_cells": 1}
    assert np.array_equal(tag_image(tag), photo)
    for update in ({"id": 1}, {"id": 0, "family": "tag16h5"}):
        assert np.array_equal(tag_image(dict(tag, **update)), tag_image(update))


def test_line_visibility_is_split_at_the_paper_and_the_occluder():
    scene = {
        "lines": [{"start": [-1, 0], "end": [1, 0]}],
        "tags": [{"id": 0, "x": 0, "y": 0, "size": 0.16}],
        "occluders": [{"points": [[0.3, -0.1], [0.4, -0.1], [0.4, 0.1], [0.3, 0.1]]}],
    }
    pose = [0, 0, 2, 0, 0, 0]
    labels = Renderer(scene, "standard").annotations(pose)
    # Width 0.16 m = eight cells. One quiet cell on each side covers ±0.10 m.
    assert np.allclose([np.array(line["points"])[:, 0] for line in labels["lines"]],
                       [[-0.75, -0.1], [0.1, 0.3], [0.4, 0.75]])
    scene["tags"][0]["occlusion"] = 1
    label = Renderer(scene, "standard").annotations(pose)["tags"][0]
    assert label["occlusion"] == 1 and not label["visible"]


@pytest.mark.parametrize("changes", [
    {"lines": [[0, 14]]}, {"lines": [[0, 0]]}, {"lines": [{"segment": 9, "start": 0, "end": 1}]},
    {"tags": [{"id": 587, "x": 0, "y": 0, "size": 0.1}]},
    {"background": {"texture": "scene.png", "bounds": [1, 0, 0, 1]}},
    {"ground_z": float("nan")}, {"occluders": [{"points": [[0, 0], [1, 0]]}]},
])
def test_unusable_geometry_rejected_at_load(changes):
    with pytest.raises(ValueError):
        load_scene(dict(load_scene("broken"), **changes))
