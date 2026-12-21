"""Regression tests for surveyed geometry and nonuniform video timestamps.

Use generated media so the test suite never needs the private recordings.
"""

from concurrent.futures import ThreadPoolExecutor
from fractions import Fraction
from pathlib import Path

import cv2 as cv
import numpy as np
import pytest

from visual_simulation.field import FlightReplay
from visual_simulation.field import mosaic as floor
from visual_simulation.field.mosaic import BOUNDS, print_texture
from visual_simulation.field.survey import markers, measure, recipe
from visual_simulation.scene import load_scene, save_scene


def test_field_layers_switch_without_accessing_private_material(tmp_path):
    scene = load_scene("field-original")
    assert scene["background"]["baked"]
    assert scene["background"]["bounds"] == list(BOUNDS)
    assert [w["tag_id"] for w in scene["waypoints"]] == [0, 1, 2, 1, 0]
    assert [w["continue_window"] for w in scene["waypoints"]] == [False, True, True, False, True]
    assert [t["x"] for t in scene["tags"]] == [0.0, 5.06, 13.22]
    assert all(t["texture_id"] == t["id"] and t["texture_family"] == t["family"] for t in scene["tags"])
    assert [row["end"][0] for row in scene["lines"]] == [4.89, 10.92]
    variant = load_scene("field-short-gap")
    assert variant["tags"] == scene["tags"] and variant["waypoints"] == scene["waypoints"]
    assert 13.22 - variant["lines"][-1]["end"][0] == pytest.approx(1.60)
    save_scene(scene, tmp_path / "copy.yaml")
    assert load_scene(tmp_path / "copy.yaml")["background"]["baked"]
    for layer in ("lines", "tags"):
        edited = load_scene(dict(scene, **{layer: []}))
        assert edited["background"]["texture"] == load_scene("field")["background"]["texture"]
        assert not edited["background"]["baked"]


def test_measure_known_tag_axes_and_four_grout_joints():
    # 1000 px/m with +X up, +Y left, regardless of camera translation.
    corners = np.float32([[345, 545], [495, 545], [495, 695], [345, 695]])
    view = {
        "label": "known",
        "axes": [[0, 1200, 0, 0]] * 3,
        "tape": [[418, 460], [409, 790], [408, 480]],
        "terminal": [405, 1050],
        "floor": [[1, 725, 225], [2, 800, 200], [3, 850, 250], [4, 1340, 740]],
    }
    result = measure(view, [corners] * 3)
    np.testing.assert_allclose(
        result["start_stop_restart_xy_m"], [[0.16, 0.002], [4.89, 0.011], [5.20, 0.012]], atol=1e-6
    )
    assert result["gap_local_scale_m"] == pytest.approx(2.31)
    assert result["terminal_x_m"] == pytest.approx(10.91)
    assert result["yaw_from_floor_joint_deg"] == [0, 0, 0]
    views = recipe()["views"]
    assert [np.argsort(v["tag_frames"]).tolist() for v in views] == [
        [2, 1, 0],
        [0, 1, 2],
        [0, 1, 2],
        [2, 1, 0],
    ]


def test_rotated_photograph_uses_official_print_top():
    aruco = cv.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
    draw = getattr(aruco, "generateImageMarker", None) or aruco.drawMarker
    raw = cv.rotate(draw(dictionary, 2, 200), cv.ROTATE_90_CLOCKWISE)
    photo = cv.copyMakeBorder(raw, 80, 80, 80, 80, cv.BORDER_CONSTANT, value=255)
    texture = print_texture(photo, 2)
    assert texture.shape == (225, 225)
    # Boundaries of the 150 mm black square inside 37.5 mm margins.
    np.testing.assert_allclose(markers(texture)[2], [[37, 37], [187, 37], [187, 187], [37, 187]], atol=0.5)


def test_clean_layer_removes_prints_and_tape_but_preserves_neighbouring_floor(monkeypatch):
    # Use a narrow 300 mm strip of the same 1 mm grid. A bare vertical
    # joint through the strip should still cross the restored tape area.
    monkeypatch.setattr(floor, "BOUNDS", (-0.9, -0.15, 14.1, 0.15))
    bare = np.full((300, 15000, 3), 128, np.uint8)
    bare[:, 2800:2803] = 64
    photo = bare.copy()
    for x in (900, 5960, 14120):
        photo[75:225, x - 75 : x + 75] = 0
    photo[138:153, 1057:5790] = 0
    photo[134:149, 6102:11820] = 0
    mask = np.full(bare.shape[:2], floor.MEASURED, np.uint8)
    clean = floor.clean_background(photo, mask)
    np.testing.assert_array_equal(clean, bare)
    assert np.all(mask[photo[:, :, 0] == 0] == floor.RESTORED)
    assert np.all(mask[0] == floor.MEASURED)


@pytest.mark.integration
def test_replay_respects_pts_and_raw_metadata_across_seeks(tmp_path):
    import av

    path = tmp_path / "flight.mkv"
    pts = [0, 8, 25, 36, 54, 72]
    with av.open(str(path), "w") as video:
        stream = video.add_stream("mjpeg", rate=60)
        stream.width, stream.height = 64, 48
        stream.pix_fmt = "yuvj422p"
        stream.time_base = stream.codec_context.time_base = Fraction(1, 1000)
        for i, stamp in enumerate(pts):
            image = np.full((48, 64, 3), 40 * i, np.uint8)
            frame = av.VideoFrame.from_ndarray(image, format="bgr24")
            frame.pts, frame.time_base = stamp, stream.time_base
            for packet in stream.encode(frame):
                video.mux(packet)
        for packet in stream.encode():
            video.mux(packet)
    with FlightReplay(path) as replay:
        np.testing.assert_allclose(replay.times * 1000, pts)
        assert replay.metadata(2)["pts"] == 25
        with ThreadPoolExecutor(max_workers=2) as workers:
            result = [frame.mean() for frame in workers.map(replay.read, [5, 0, 3, 4])]
        np.testing.assert_allclose(result, [200, 0, 120, 160], atol=1)
        with pytest.raises(IndexError):
            replay.read(-1)
    csv_path = Path(tmp_path, "flight-frames.csv")
    header = "frame_0based,pts_ms,session_ms\n"
    csv_path.write_text(
        header + "".join(f"{i},{t},{t + 990}\n" for i, t in enumerate(pts)), encoding="utf-8-sig"
    )
    with FlightReplay(path) as replay:
        assert replay.metadata(2)["session_ms"] == "1015"
        assert replay.read(2).mean() == pytest.approx(80, abs=1)
    csv_path.write_text(header + "0,0,990\n1,0,990\n")
    with pytest.raises(ValueError, match="PTS"):
        FlightReplay(path)
    csv_path.write_text(header + "0,0,990\n1,7,997\n")
    with FlightReplay(path) as replay, pytest.raises(ValueError, match="PTS"):
        replay.read(1)
    csv_path.write_text("frame_0based,time\n0,8\n")
    with pytest.raises(ValueError, match="pts_ms"):
        FlightReplay(path)
