"""Check multi-camera preflight estimates without creating recordings or mounts."""

from types import SimpleNamespace

import pytest

from visual_simulation import capacity
from visual_simulation.experiment import load_experiment


def test_fixed_sample_and_manual_single_camera_use_distinct_time_bases(tmp_path):
    cfg = load_experiment({"sample": {"hold_s": .5}, "video": {"fps": 10}})
    spec = {"scene": {"waypoints": []}, "experiment": cfg, "mode": "sample",
            "camera": {"width": 1920, "height": 1200}}
    span, size = capacity._payload(spec, False)
    assert "PNG" in span and size == {"frames": 5 * 1920 * 1200 * 3}
    spec["mode"] = "sitl"
    description = capacity.storage_summary(spec, tmp_path, manual=True)
    assert "手动时长未定" in description and "JPEG" in description and "录像" not in description


def test_archive_budget_follows_retention_selection_video_and_rounds(tmp_path):
    cfg = load_experiment("inspection04")
    plan = {"route_length_m": 100, "waypoints": [{}, {}], "checkpoints": [{}, {}]}
    spec = {"scene": {"inspection_plan": plan}, "experiment": cfg}
    _, full = capacity._payload(spec, False)
    cfg["rig_retention"] = "events"
    _, events = capacity._payload(spec, False)
    cfg["rig_retention"] = "checkpoints"
    _, points = capacity._payload(spec, False)
    assert full["."] == events["."] == points["."] > 0
    assert full["frames"] == events["frames"] > points["frames"] > 0
    assert full["rig_frames"] > events["rig_frames"] == points["rig_frames"] > 0
    cfg["inspection_rounds"] = ["normal", "normal"]
    _, twice = capacity._payload(spec, False)
    assert twice["."] == pytest.approx(2 * full["."])
    assert twice["rig_frames"] == 2 * points["rig_frames"]

    spec["experiment"] = load_experiment({"camera_rig": "04", "sensors": "down", "video": {"backend": "egl"}})
    root = tmp_path / "fresh" / "record"
    text = capacity.storage_summary(spec, root, manual=True)
    assert "手动时长未定" in text and "frames" in text and "rig_frames" not in text
    assert "可用" in text and not root.parent.exists()
    assert capacity.capture_summary(SimpleNamespace(manifest={}, streams={})) == ""


def test_shared_archive_mount_has_one_capacity_and_warns_without_blocking(tmp_path, monkeypatch):
    cfg = load_experiment("inspection04-ue")
    spec = {"scene": {}, "experiment": cfg}
    _, size = capacity._payload(spec, False)
    # Each lane group fits separately. Their combined space exceeds the single archive device.
    free = max(size["frames"], size["rig_frames"])
    monkeypatch.setattr(capacity, "_volume", lambda p: (0, 2**40) if p == tmp_path else (1, free))
    text = capacity.storage_summary(spec, tmp_path)
    assert "frames+rig_frames" in text and text.count("空间不足") == 1
    assert text.count("可用") == 2

    def unavailable(path):
        raise OSError("mounted archive unavailable")

    monkeypatch.setattr(capacity, "_volume", unavailable)
    assert "可用空间未知" in capacity.storage_summary(spec, tmp_path)
