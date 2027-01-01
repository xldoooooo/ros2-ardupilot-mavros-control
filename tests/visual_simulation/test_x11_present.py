"""Offline marker and timing checks. No X11 connection, viewer, ROS or graphics device."""

import pytest

from tests.visual_simulation.x11_present import _decode, pair_pixels, summarize


@pytest.mark.parametrize(("width", "counter"), [(1920, 0), (1920, 65535), (1280, 0x2A05)])
def test_counter_row(width, counter):
    """Use an independently encoded row and reject a changed prefix or a colored cell."""
    bits = "1010" + f"{counter:016b}"[::-1] + "1100"
    colors = {"0": b"\0\0\0\xff", "1": b"\xff\xff\xff\xff"}
    cell = width // 320 * 4
    row = b"".join(colors[bit] * (width // 320) for bit in bits)
    assert _decode(row, width) == counter
    assert _decode(bytes(cell) + row[cell:], width) is None
    assert _decode(row[:-cell], width) is None
    assert _decode(row[:4 * cell] + b"\xff\0\0\xff" * (cell // 4) + row[5 * cell:], width) is None


def test_counter_gaps_are_not_presentations():
    """Do not invent Pixmap events from a changing counter, Damage, unreadable cells or wrap."""
    values = (65535, 65535, None, 0, 3, 3, 2)
    samples = [[i * 10_000_000, value, 20_000] for i, value in enumerate(values)]
    damage = [[0, 0xFFFFFFF6, 2, 3, 1], [50_000_000, 40, 1, 1, 1]]
    data = {"pixels": samples, "damage": damage, "events": []}
    result = summarize(data, 0, 50_000_000)
    assert result["presented"] == 0 and "fps" not in result
    assert result["window_updates"]["hz"] == 20
    pixels = result["window_pixels"]
    assert (pixels["invalid"], pixels["repeats"], pixels["changes"]) == (1, 2, 2)
    assert (pixels["counter_gaps"], pixels["backwards"]) == (2, 0)
    assert pixels["sample_hz"] == 100 and pixels["hz"] == 40
    assert summarize(data, 0, 60_000_000)["window_pixels"]["backwards"] == 1


def test_match_only_unambiguous_counter_and_session():
    """Missing or repeated low bits and an inverted local clock cannot supply a latency."""
    data = {"pixels": [[n * 1_000_000, value, 1] for n, value in enumerate((0, 1, 1, 2, 3, 4), 4)]}
    trace = [{"session_id": "flight", "source": "sitl", "rendered_frames": value,
              "sent_mono_ns": 1_000_000, "viewport_mono_ns": stamp * 1_000_000}
             for value, stamp in ((65536, 2), (65537, 3), (2, 4), (65538, 5), (4, 10))]
    result = pair_pixels(data, 0, 9_000_000, trace, "flight")
    assert (result["matched"], result["ambiguous"], result["missing"], result["clock_order_errors"]) == (2, 1, 1, 1)
    assert result["viewport_to_pixel_ms"]["max"] == 2
    with pytest.raises(ValueError, match="会话"):
        pair_pixels(data, 0, 9_000_000, trace, "another")


def test_visible_truth_deduplicates_held_pose_and_omits_stale():
    """A repeated rendered position can have the same source sample across several frames."""
    data = {"pixels": [[n * 10_000_000, n, 1] for n in range(1, 5)]}
    trace = [{"session_id": "flight", "source": "sitl", "rendered_frames": n, "valid": "1",
              "stale": "1" if n == 3 else "0", "source_frame": seq, "sent_mono_ns": 3_000_000,
              "viewport_mono_ns": n * 10_000_000 - 1}
             for n, seq in enumerate((7, 7, 8, 9), 1)]
    result = pair_pixels(data, 0, 40_000_000, trace, "flight", {7: 1_000_000, 8: 2_000_000, 9: 2_500_000})
    assert result["matched"] == 4 and result["visible_truth_samples"] == 2
    assert result["visible_truth_hz"] == pytest.approx(100 / 3)
    assert result["tap_to_pixel_ms"]["samples"] == 3
    assert result["tap_to_pixel_ms"]["max"] == 37.5
