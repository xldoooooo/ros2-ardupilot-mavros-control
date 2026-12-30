"""Check per-drive estimates and resident session grants without starting a simulation."""

import sqlite3
from contextlib import closing
from threading import Event
from types import SimpleNamespace

import pytest

from visual_simulation import capacity
from visual_simulation.experiment import load_experiment


def _headless():
    cfg = load_experiment({"video": {"backend": "none"}, "timed_calibration": True})
    return {"scene": {"waypoints": [{"x": 100, "y": 0, "z": 1, "tag_id": 0}]},
            "experiment": cfg, "mode": "sitl", "camera": None}


def test_no_image_keeps_standby_timeline_bin_and_timed_holds(tmp_path):
    spec = _headless()
    report = capacity.storage_summary(spec, tmp_path, manual=True)
    assert "待机" in report and "BIN" in report and "时间线" in report
    assert all(name not in report for name in ("JPEG", "原片", "frames", "录像"))
    _, manual, rates = capacity._payload(spec, True)
    assert set(rates) == {"."} and manual["."] == rates["."] * capacity._MANUAL_S > 0
    _, timed, _ = capacity._payload(spec, False)
    spec["experiment"]["timed_calibration"] = False
    _, ordinary, _ = capacity._payload(spec, False)
    assert timed["."] - ordinary["."] == pytest.approx(5 * rates["."])
    assert not list(tmp_path.iterdir())


def _grants():
    with closing(sqlite3.connect(capacity.storage_guard.DB)) as db:
        return [row[0] for row in db.execute("SELECT bytes FROM leases")]


def test_session_renews_once_for_live_bytes_then_releases_after_archive(tmp_path, monkeypatch):
    clock = SimpleNamespace(now=0)
    monkeypatch.setattr(capacity, "time", SimpleNamespace(monotonic=lambda: clock.now))
    spec = _headless()
    _, sizes, rates = capacity._payload(spec, True)
    # Simulate a long standby without allocating the actual files.
    live = SimpleNamespace(used=0)
    monkeypatch.setattr(capacity.storage_guard, "usage", lambda *a: (live.used, 2**40))
    with capacity.session_storage(spec, tmp_path) as budget:
        assert _grants() == [(sizes["."] + capacity._LOG_BYTES) * 5 // 4]
        clock.now = capacity._MANUAL_S - 2 * capacity._CLOSE_S
        live.used = clock.now * rates["."]
        budget.refresh()
        assert len(_grants()) == 2 and sum(_grants()) == (2 * sizes["."] + capacity._LOG_BYTES) * 5 // 4
        live.used = 0  # An intermediate was consumed; don't count every past write as current use.
        budget.refresh()
        assert len(_grants()) == 2
        budget.check(next_round=True)
    assert not _grants()


def test_session_denied_increment_preserves_original_grant_and_reports_failure(tmp_path, monkeypatch):
    guard = capacity.storage_guard
    spec = _headless()
    _, sizes, rates = capacity._payload(spec, True)
    with capacity.session_storage(spec, tmp_path) as budget:
        original = _grants()
        with monkeypatch.context() as patch:
            # A near-full session has room to close, but not for a new 30 min grant.
            now = budget.started + capacity._MANUAL_S - 2 * capacity._CLOSE_S
            patch.setattr(capacity, "time", SimpleNamespace(monotonic=lambda: now))
            used = sizes["."] - rates["."] * 1.5 * capacity._CLOSE_S
            patch.setattr(guard, "usage", lambda *a: (used, 2**40))
            patch.setattr(guard, "_policy", lambda *a: (0, sum(original), []))
            entered, resume = Event(), Event()
            admit = guard._admit

            def delayed(*args):
                entered.set()
                resume.wait()
                return admit(*args)

            patch.setattr(guard, "_admit", delayed)
            try:
                budget.check(next_round=True)
                assert entered.wait(5)
                budget.check()
                with pytest.raises(ValueError, match="仅供收尾"):
                    budget.check(next_round=True)
            finally:
                resume.set()
            budget.thread.join(timeout=5)
            with pytest.raises(ValueError, match="容量复核失败.*临时数据预算"):
                budget.check(next_round=True)
            assert _grants() == original
    assert not _grants()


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
    cfg.update(shared_camera=True, shared_recording=True)
    _, size, rates = capacity._payload(spec, True)
    assert size["downcam"] == size["frames"] and rates["downcam"] == rates["frames"]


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
