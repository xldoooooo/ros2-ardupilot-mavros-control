"""自由飞行离线验证。检查解析峰值、重定时、控制回放以及 Qt 两图同步与降级。"""

import math
import sys

import numpy as np
import pytest
from PySide6.QtWidgets import QApplication

from ground_station_core.config import PROJECT_ROOT
from ground_station_core.free_flight import Mark, Options, Preview
from ground_station_core.qt_ui.free_flight_preview import DEMO, FreeFlightPreview
from ground_station_core.waypoint_io import Waypoint
from trajectory_validation.limits import check_limits
from trajectory_validation.profile import load_profile
from trajectory_validation.tracking import predict

# 03 档案下两段各五米的直角转弯。经过点只约束几何，不要求贴上原拐点。
CORNER = (Mark(Waypoint(0, 0, 1.25, 0)), Mark(Waypoint(5, 0, 1.25, 0), False), Mark(Waypoint(5, 5, 1.25, 0)))


@pytest.fixture
def profile():
    return load_profile(PROJECT_ROOT / "config/aircraft/uav003/control.yaml")


def test_vertical_limits_and_time_scaling_preserve_holds_and_path(profile):
    marks = tuple(Mark(Waypoint(0, 0, z, 0)) for z in (1, 3, 2))
    options = Options(hold=0.8)
    raw = Preview(marks, options)
    checks = check_limits(raw, profile)
    assert {p.name for p in checks.violations} == {"垂直速度", "垂直加速度", "垂直减速度", "垂直Jerk"}
    assert checks.scale == pytest.approx(0.7 / 0.2)
    slow = Preview(marks, options, time_scale=checks.scale)
    assert not check_limits(slow, profile).violations
    assert slow.intervals[1].begin - slow.times[1] == pytest.approx(options.hold)
    assert slow.duration == pytest.approx((raw.duration - options.hold) * checks.scale + options.hold)
    for a, b in zip(raw.intervals, slow.intervals):
        t = np.linspace(0.0, a.path.duration, 37)
        assert b.path.sample_many(t * checks.scale) == pytest.approx(
            a.path.sample_many(t) / np.repeat([1, checks.scale, checks.scale**2], 3), abs=1e-10
        )
    assert predict(slow, profile).cross_track == 0.0


def test_shortest_yaw_and_analytic_jerk(profile):
    start = Mark(Waypoint(0, 0, 0, math.radians(179)))
    end = Mark(Waypoint(0.01, 0, 0, math.radians(-179)))
    p = Preview((start, end), Options())
    peaks = {item.name: item for item in check_limits(p, profile).peaks}
    assert peaks["偏航角速度"].value == pytest.approx(2 / p.duration)
    assert peaks["水平加速度"].value == pytest.approx(0.35)
    assert peaks["水平减速度"].value == pytest.approx(0.4)
    assert peaks["水平Jerk"].value == pytest.approx(6 * p.peak_speed / (1.5 * p.peak_speed / 0.4) ** 2)
    assert predict(p, profile, 0, False).angular_rate < 180 / p.duration


def test_aggressive_command_contact_and_retiming(profile):
    marks = (Mark(Waypoint(0, 0, 0, 0)), Mark(Waypoint(12, 0, 25, math.pi)))
    options = Options(speed=20, acceleration=30, deceleration=30)
    p = Preview(marks, options)
    checks = check_limits(p, profile)
    assert {"倾角", "需求油门", "向下加速度", "偏航角速度"} <= {v.name for v in checks.violations}
    assert not check_limits(Preview(marks, options, time_scale=checks.scale), profile).violations
    q = predict(p, profile, 0, False)
    assert q.limited_ticks > 0 and q.tilt <= profile["max_tilt_degrees"] + 1e-9
    assert q.points[-1].settled is None


def test_close_bends_no_fictitious_jerk(profile):
    rng = np.random.default_rng(102)
    for _ in range(20):
        xyz = np.cumsum(rng.normal(size=(8, 3)), axis=0)
        marks = tuple(Mark(Waypoint(*point, 0), i in (0, 7)) for i, point in enumerate(xyz))
        options = Options(radius=rng.uniform(0, 2))
        p = Preview(marks, options)
        scale = check_limits(p, profile).scale
        for _, dt, v0, v1 in p.intervals[0].path.ramps:
            assert dt > np.spacing(p.duration)
            assert np.array_equal(v0, v1) or np.linalg.norm(v1 - v0) > np.spacing(options.speed)
        slower = Preview(marks, options, time_scale=scale)
        assert not check_limits(slower, profile).violations
        assert slower.radii == p.radii


@pytest.mark.parametrize(
    "delay,pulse,peak",
    [(0, False, 0.000543742), (60, False, 0.006326315), (0, True, 0.084720908), (60, True, 0.088672464)],
)
def test_replay_corner_against_standalone_controller(profile, delay, pulse, peak):
    p = Preview(CORNER, Options())
    q = predict(p, profile, delay, pulse)
    # 独立 100 Hz 回放的峰值含终点观察期。窗口将其与在途误差分开。
    assert max(q.peak, q.terminal_peak) == pytest.approx(peak, abs=1e-8)
    assert q.times[-1] == p.duration and np.all(np.diff(q.times) > 0)
    assert q.errors[-1] == pytest.approx(q.points[-1].error)
    assert q.points[1].distance > q.points[1].error
    assert q.points[1].settled is None and q.points[2].settled >= profile["waypoint_hold_seconds"]
    assert q.peak_index in q.display_indices()
    assert q.peak == pytest.approx(math.dist(q.position(q.peak_time), p.sample(q.peak_time).pose[:3]))
    if pulse and delay:
        assert q.peak_time == 7.12 and q.cross_track == pytest.approx(0.046635134)
        assert q.limited_ticks == 0


def test_hold_not_restarted_and_prediction_budget(profile):
    for hold in (0.2, 0.3):
        p = Preview(DEMO, Options(hold=hold))
        q = predict(p, profile)
        assert (q.points[4].settled is not None) == (hold >= profile["waypoint_hold_seconds"])
        for i in np.flatnonzero((q.times >= p.times[4]) & (q.times < p.times[4] + hold)):
            assert q.reference[i] == pytest.approx(DEMO[4].point[:3])
        assert q.points[4].error > 0
    with pytest.raises(ValueError, match="缩短航线"):
        predict(Preview(CORNER, Options(), time_scale=1000), profile)


def test_incomplete_profile_only_disables_affected_check(profile):
    p = Preview(CORNER, Options())
    missing_gain = dict(profile, trajectory_wn_xy=None)
    assert check_limits(p, missing_gain).peaks
    with pytest.raises(ValueError, match="trajectory_wn_xy"):
        predict(p, missing_gain)
    missing_limit = dict(profile, s_curve_max_jerk_z=None)
    with pytest.raises(ValueError, match="s_curve_max_jerk_z"):
        check_limits(p, missing_limit)
    assert predict(p, missing_limit).peak > 0


def test_validation_window_sync_and_fallback(monkeypatch):
    app = QApplication.instance() or QApplication([])
    w = FreeFlightPreview()
    w.resize(1150, 650)
    w.show()
    app.processEvents()
    v = w.validation
    q = v.prediction
    bounds = w.canvas.rect().adjusted(12, 12, -12, -12)
    assert all(bounds.contains(w.canvas.camera.project(*m.point[:3]).toPoint()) for m in DEMO)
    assert v.aircraft.currentText() == "uav003" and q is w.canvas.prediction is w.plot.prediction
    v.jump.click()
    assert w.time == w.plot.time == q.peak_time
    w.amplify.click()
    assert w.canvas.amplify and w.canvas.predicted == pytest.approx(q.position(w.time))
    assert not w.grab().isNull()
    before = w.preview.duration
    v.stretch.click()
    assert w.preview.duration > before and "未发现超限" in v.status.text()
    assert v.prediction.times[-1] == w.preview.duration
    v.stretch.click()
    assert w.preview.duration == before
    v.pulse.click()
    v.delay.setValue(0)
    assert v.prediction.peak < q.peak
    for name in ("uav001", "uav002", "simulation"):
        v.aircraft.setCurrentText(name)
        assert v.prediction and v.points.rowCount() == len(DEMO)
    monkeypatch.setitem(sys.modules, "trajectory_validation._tracking", None)
    w.regenerate()
    assert w.preview and v.peaks.rowCount() and "预测模块不可用" in v.summary.text()
    assert w.canvas.prediction is w.plot.prediction is v.prediction is None
    assert not v.jump.isEnabled() and w.graph.currentIndex() == 1
    w.table.item(1, 0).setText("nan")
    assert not v.peaks.rowCount() and not v.points.rowCount() and not w.preview
    w.close()
