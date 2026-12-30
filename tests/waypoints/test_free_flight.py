"""离线生成器、航点分段和预览隔离回归，不连接 ROS。"""

import math

import numpy as np
import pytest
from PySide6.QtWidgets import QApplication, QFileDialog

from free_flight import plan
from ground_station_core.free_flight import Mark, Options, Preview, load_draft
from ground_station_core.qt_ui.free_flight_preview import DEMO, FreeFlightPreview
from ground_station_core.qt_ui.waypoint_panel import WaypointPanel
from ground_station_core.waypoint_io import (
    Waypoint,
    load_route_file,
    save_waypoint_file,
)

# 03 机现场的 5 m 中间点与 10.22 m 终点，只用于构造离线输入。
LINE = [(0, 0, 1.25), (5, 0, 1.25), (10.22, 0, 1.25)]


def test_straight_mark_does_not_restart_or_slow_profile():
    full = plan(LINE, 0.7, 0.35, 0.4, 0.5)
    plain = plan(LINE[::2], 0.7, 0.35, 0.4, 0.5)
    assert plain.breaks == full.breaks
    state = full.sample(full.times[1])
    assert state.position == pytest.approx(LINE[1])
    assert state.velocity == pytest.approx((0.7, 0, 0))
    assert state.acceleration == pytest.approx((0, 0, 0))


@pytest.mark.parametrize(
    "points",
    [
        [(0, 0, 0), (5, 0, 0), (5, 5, 0)],
        [(0, 0, 0), (1, 0, 0), (1, 0.2, 0), (2, 0.2, 0), (2, 0.2, 3)],
        [(0, 0, 0), (0, 0, 1), (0, 0, 0.5)],
        [(0, 0, 0), (2, 2, 0.2), (3, 1, 0.1), (8, 1, 0.1)],
    ],
)
def test_path_derivatives_and_limits(points):
    path = plan(points, 0.7, 0.35, 0.4, 0.5)
    assert np.all(np.diff(path.times) > 0)
    for t, expected in [(-1, points[0]), (path.duration + 1, points[-1])]:
        frame = path.sample(t)
        assert frame.position == pytest.approx(expected)
        assert frame.velocity == pytest.approx((0, 0, 0))
        assert frame.acceleration == pytest.approx((0, 0, 0))
    for a, b in zip(path.breaks, path.breaks[1:]):
        for t in np.linspace(a, b, 11):
            frame = path.sample(t)
            assert math.hypot(*frame.velocity) <= 0.7 + 1e-10
            assert math.hypot(*frame.acceleration) <= 0.4 + 1e-10
        if b - a > 1e-5:
            mid = path.sample((a + b) / 2)
            before = path.sample((a + b) / 2 - 1e-6)
            after = path.sample((a + b) / 2 + 1e-6)
            assert (after.position - before.position) / 2e-6 == pytest.approx(mid.velocity, abs=1e-8)
            assert (after.velocity - before.velocity) / 2e-6 == pytest.approx(mid.acceleration, abs=1e-8)
        left, right = path.sample(b - 1e-9), path.sample(b + 1e-9)
        for field in ("position", "velocity", "acceleration"):
            assert getattr(left, field) == pytest.approx(getattr(right, field), abs=1e-7)


def test_turn_radius_short_edge_reversal_and_invalid_inputs():
    corner = [(0, 0, 0), (5, 0, 0), (5, 5, 0)]
    for requested in (0.1, 0.5, 10.0):
        path = plan(corner, 0.7, 0.35, 0.4, requested)
        mid = path.sample(path.times[1])
        radius = math.hypot(*mid.velocity) ** 2 / math.hypot(*mid.acceleration)
        assert radius == pytest.approx(path.radii[1])
        if requested < 1:
            assert radius == pytest.approx(requested)
        else:
            assert 0 < radius < requested
        assert 0 < mid.position[0] < 5 and 0 < mid.position[1] < 5
    for points, radius in [(corner, 0), (LINE[:2] + LINE[:1], 0.5)]:
        path = plan(points, 0.7, 0.35, 0.4, radius)
        assert path.sample(path.times[1]).velocity == pytest.approx((0, 0, 0))
    for points, speed in [(corner, 0), (LINE[:1], 1), (LINE[:1] * 2, 1), (LINE, math.nan)]:
        with pytest.raises(ValueError):
            plan(points, speed, 0.35, 0.4, 0.5)


def test_only_stops_split_paths_and_insert_waits():
    p = Preview(DEMO, Options(hold=0.8))
    assert [(s.first, s.last) for s in p.intervals] == [(0, 4), (4, 6)]
    assert p.sample(p.times[2]).speed > 0
    stop = p.sample(p.times[4] + 0.4)
    assert stop.holding and stop.pose == pytest.approx(DEMO[4].point[:4])
    assert stop.speed == 0 and stop.acceleration == 0
    assert p.sample(p.times[4] + 0.9).speed > 0
    assert p.duration == pytest.approx(p.times[-1])
    assert p.sample(p.duration).pose[:3] == pytest.approx(DEMO[-1].point[:3])
    with pytest.raises(ValueError):
        Preview((DEMO[0], Mark(DEMO[0].point)), Options())


def test_ground_preview_is_a_copy_and_never_submits(tmp_path, monkeypatch):
    app = QApplication.instance() or QApplication([])
    panel = WaypointPanel()
    original = tuple(Waypoint(*xyz, 0, True, True) for xyz in LINE)
    panel.replace_waypoints(original, "CSV")
    sent = []
    panel.send_requested.connect(lambda *args: sent.append(args))
    panel.free_flight_button.click()
    app.processEvents()
    w = panel.findChild(FreeFlightPreview)
    assert w and w.isVisible()
    assert len(w.preview.intervals) == 2
    w.table.cellWidget(1, 4).setCurrentIndex(1)
    assert len(w.preview.intervals) == 1
    w._select(1)
    assert w.canvas.frame.speed == pytest.approx(0.7)
    w.play.click()
    assert w.timer.isActive()
    w.fields["speed"].setValue(0.5)
    assert not w.timer.isActive() and w.preview.peak_speed == pytest.approx(0.5)
    w.table.item(1, 1).setText("2")
    w.canvas.set_view("3D")
    assert not w.grab().isNull()
    draft = tmp_path / "offline.csv"
    monkeypatch.setattr(QFileDialog, "getSaveFileName", lambda *args: (str(draft), ""))
    w._save()
    assert load_draft(draft) == w.marks()
    with pytest.raises(ValueError):
        load_route_file(draft)
    w.table.item(1, 1).setText("nan")
    assert w.preview is w.canvas.preview is w.plot.preview is None
    assert not w.play.isEnabled()
    legacy = tmp_path / "legacy.csv"
    save_waypoint_file(legacy, tuple(Waypoint(*xyz, 0) for xyz in LINE))
    assert all(m.stop for m in load_draft(legacy))
    assert panel.waypoints == original and not sent
    w.close()
    panel.close()
