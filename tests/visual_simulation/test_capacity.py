"""Check multi-camera preflight estimates without creating recordings or mounts."""

from types import SimpleNamespace

import pytest

from visual_simulation import capacity
from visual_simulation.experiment import load_experiment


def test_fixed_sample_and_manual_single_camera_use_distinct_time_bases(tmp_path):
    cfg = load_experiment({"sample": {"hold_s": .5}, "video": {"fps": 10}})
    spec = {"scene": {"waypoints": []}, "experiment": cfg, "mode": "sample",
            "camera": {"width": 1920, "height": 1200}}
    span, size, rates = capacity._payload(spec, False)
    assert "PNG" in span and size == {"frames": 5 * 1920 * 1200 * 3}
    assert rates["frames"] == 2 * size["frames"]
    spec["mode"] = "sitl"
    description = capacity.storage_summary(spec, tmp_path, manual=True)
    assert "手动时长未定" in description and "JPEG" in description and "录像" not in description


def test_archive_budget_follows_retention_selection_video_and_rounds(tmp_path):
    cfg = load_experiment("inspection04", rig_retention="full")
    plan = {"route_length_m": 100, "waypoints": [{}, {}], "checkpoints": [{}, {}]}
    spec = {"scene": {"inspection_plan": plan}, "experiment": cfg}
    _, full, full_rates = capacity._payload(spec, False)
    cfg["rig_retention"] = "events"
    _, events, event_rates = capacity._payload(spec, False)
    cfg["rig_retention"] = "checkpoints"
    span, points, point_rates = capacity._payload(spec, False)
    assert "2 次抓拍" in span
    assert full["."] == events["."] == points["."] > 0
    assert full["frames"] == events["frames"] > points["frames"] > 0
    assert full["rig_frames"] > events["rig_frames"] == points["rig_frames"] > 0
    assert full_rates["frames"] == event_rates["frames"] > point_rates["frames"] == 0
    assert full_rates["rig_frames"] > event_rates["rig_frames"] == point_rates["rig_frames"] == 0
    cfg["inspection_rounds"] = ["normal", "normal"]
    _, twice, rates = capacity._payload(spec, False)
    assert rates == point_rates and rates["."] == full_rates["."] > 0
    assert twice["."] == pytest.approx(2 * full["."])
    assert twice["rig_frames"] == 2 * points["rig_frames"]

    spec["experiment"] = load_experiment({"camera_rig": "04", "sensors": "down", "video": {"backend": "egl"}})
    root = tmp_path / "fresh" / "record"
    text = capacity.storage_summary(spec, root, manual=True)
    assert "手动时长未定" in text and "frames" in text and "rig_frames" not in text
    assert "可用" in text and not root.parent.exists()
    assert capacity.capture_summary(SimpleNamespace(manifest={}, streams={})) == ""


def test_shared_archive_mount_has_one_capacity_and_warns_without_blocking(tmp_path, monkeypatch):
    cfg = load_experiment("inspection04-ue", rig_retention="full")
    spec = {"scene": {}, "experiment": cfg}
    _, size, rates = capacity._payload(spec, False)
    # Each lane group fits separately. Their combined space exceeds the single archive device.
    free = max(size["frames"], size["rig_frames"])
    monkeypatch.setattr(capacity, "_volume", lambda p: (0, 2**40) if p == tmp_path else (1, free))
    text = capacity.storage_summary(spec, tmp_path)
    assert "frames+rig_frames" in text and text.count("空间不足") == 1
    assert text.count("可用") == 2
    assert "暂存峰值" in text and f"{(rates['frames'] + rates['rig_frames']) / 2**20:.2f} MiB/s" in text

    def unavailable(path):
        raise OSError("mounted archive unavailable")

    monkeypatch.setattr(capacity, "_volume", unavailable)
    assert "可用空间未知" in capacity.storage_summary(spec, tmp_path)
    estimate = capacity.storage_estimate(spec, tmp_path)
    assert "未计入分盘汇总" in capacity.batch_storage_summary([estimate], jobs=1)


def test_batch_peak_uses_combined_rates_per_case_and_device(tmp_path, monkeypatch):
    """Three ten-second cases share two devices. No single case exceeds available space."""
    def payload(spec, manual):
        return "10 秒", {folder: rate * 10 for folder, rate in spec.items()}, spec

    monkeypatch.setattr(capacity, "_payload", payload)
    monkeypatch.setattr(capacity, "_volume", lambda p: (0, 100) if p.parent == tmp_path else (1, 250))
    # The two busiest cases on the archive device write 10 and 9 B/s, across both folders.
    cases = [{".": 1, "frames": 8, "rig_frames": 1}, {".": 4, "frames": 1, "rig_frames": 7},
             {".": 2, "frames": 5, "rig_frames": 5}]
    estimates = [capacity.storage_estimate(case, tmp_path / str(i)) for i, case in enumerate(cases)]
    text = capacity.batch_storage_summary(estimates, jobs=2)
    assert "累计新增 70 B，并发写入峰值约 6 B/s，可用 100 B" in text
    assert "累计新增 270 B，并发写入峰值约 19 B/s，可用 250 B" in text
    assert text.count("空间不足") == 1 and not list(tmp_path.iterdir())
    assert "无新增" in capacity.batch_storage_summary([], jobs=2)
