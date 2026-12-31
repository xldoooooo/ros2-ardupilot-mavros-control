"""显式运行原窗口、隔离 SITL 与私有 WS/RTSP/FTP 的两轮巡检验收。"""

import json
import time

import pytest

from ground_station_core.event_log import EventLog
from ground_station_core.qt_ui.main_window import GroundStationWindow
from tests.support.qt import _application
from tests.support.simulation_peer import simulation_peer
from visual_simulation import station_settings
from visual_simulation.recording import iter_streams

pytestmark = pytest.mark.integration


def _check_flight(session, runs):
    """用机载时间戳验证先拍后等，区分抓拍证据和宿主交付的样例。"""
    path = session.path
    manifest = json.loads((path / "manifest.json").read_text())
    assert manifest["station_id"] == session.id
    assert manifest["status"] == manifest["archive_status"] == "complete"
    assert manifest["landed"] and not manifest["disconnected"]
    events = list(iter_streams(path, {"events"}))
    captures = [event for event in events if event["stage"] == "gimbal_capture"]
    waits = [event for event in events if event["stage"] == "calibration" and "等待" in event["detail"]]
    assert len(captures) == 4 and len(waits) == 8
    assert len({event["mission_sequence"] for event in captures}) == 2
    for i, (staged, run, profile) in enumerate(runs):
        first, second = captures[2 * i:2 * i + 2]
        assert [(e["point_no"], e["photo_no"]) for e in (first, second)] == [(2, "photo-A"), (97, "photo-B")]
        for event in (first, second):
            assert event["session_id"] == session.id and event["kind"] == 2
            assert (event["staged_command_id"], event["command_id"], event["profile_version"]) == (staged, run, profile)
        begin, end, hold, resume = waits[4 * i:4 * i + 4]
        assert end["t"] < first["t"] <= hold["t"] < resume["t"] < second["t"]
        # 两个边沿均从 10 Hz 权威状态采样。
        assert [end["t"] - begin["t"], resume["t"] - hold["t"]] == pytest.approx([5, 5], abs=.2)


def test_two_inspections_on_one_station(monkeypatch):
    """仅替代选项弹窗，使用真实预检、控制客户端、命令投递与结算。"""
    app = _application()
    with simulation_peer() as peer:
        for key, value in peer.env.items():
            monkeypatch.setenv(key, value)
        monkeypatch.setenv("UPSTREAM_INSPECTION_STANDBY_DELAY_SECONDS", "1")
        options = {"scene": "fuyang", "calibration": "timed", "business": True, "media_source": "sample", "seed": 42}
        root = peer.root / "records"
        session = station_settings.prepare_session(root, options)
        monkeypatch.setattr(station_settings, "select_session", lambda *a, **kw: (session, options))
        window = GroundStationWindow(
            event_log=EventLog(), isolated_start=True, simulation_root=root,
            startup_preferences_path=peer.root / "startup.json",
        )

        def wait(predicate):
            """超时只停止测试，退出仍等待会话自行归档。"""
            deadline = time.monotonic() + 90
            while not predicate():
                app.processEvents()
                if session.error or time.monotonic() > deadline:
                    pytest.fail(session.error or str(window.event_log.snapshot()[-8:]))
                time.sleep(.02)

        def status(uid, code):
            return [r for r in peer.reports if r.get("id") == uid and r.get("uavStatus") == code]

        runs = []
        try:
            window.show()
            wait(lambda: window._ros is session and window._availability.takeoff)
            worker = session.worker
            manifest = json.loads((session.path / "manifest.json").read_text())
            assert manifest["preflight"]["devices"] == ["lo"] and session.domain_id == 231
            assert window._environment is session and session.calibration_mode == "timed"
            assert not window._upstream.snapshot().desired_connected
            window._upstream.connect(peer.url, peer.client)
            wait(peer.connected.is_set)
            # 编辑后第一次 02 必须保存手动草稿，后续换线不得把上位机点号写入草稿。
            window.operations.takeoff_altitude_input.setValue(1.2)
            window.waypoints.replace_waypoints(((.55, 0., 1.2, 0.),), "仿真草稿")
            manual = [list(point) for point in window.waypoints.waypoints]
            invalid = peer.send("02", taskPoints=[])
            wait(lambda: status(invalid, "0D"))
            # WS 可收的合法 02 仍可能超过 UNIX 顺序包上限。拒绝必须在任何起飞票之前。
            staged = peer.send("02", taskPoints=[
                {"index": index, "x": x, "y": 0., "z": 1.25, "forwardAngle": 0, "cameraAngle": 0, "photoNo": photo}
                for index, x, photo in [(1, -.6, "plain"), (2, .5, "X" * 300_000)]
            ])
            wait(lambda: status(staged, "02") or status(staged, "0D"))
            assert status(staged, "02")
            oversized = peer.send("03")
            wait(lambda: status(oversized, "0D") or session.number)
            assert len(status(oversized, "0D")) == 1 and not session.number
            assert any("数据包过大" in event.message for event in window.event_log.snapshot())
            for _ in range(2):
                assert session.worker is worker and window._ros is session and worker.poll() is None
                staged = peer.send("02")
                wait(lambda staged=staged: status(staged, "02"))
                profile = window._upstream_route.profile_version
                run = peer.send("03")
                peer.send("03", id=run)
                runs.append((staged, run, profile))
                wait(lambda run=run: status(run, "0D") or peer.stream_ready())
                wait(lambda run=run: status(run, "0D") or status(run, "08"))
                assert not status(run, "0D")
                terminal, = status(run, "08")
                assert len(status(run, "07")) == 1
                assert peer.download(terminal["data"]["videoPath"]) == peer.video.read_bytes()
                photos = status(run, "09")
                assert [r["data"]["pointNo"] for r in photos] == ["2", "97"]
                for picture in photos:
                    assert peer.download(picture["data"]["pointPic"]) == peer.picture.read_bytes()
                wait(lambda terminal=terminal: window._availability.takeoff and window._upstream_sequence is None and any(
                    r.get("uavStatus") == "01" for r in peer.reports[peer.reports.index(terminal) + 1:]
                ))
                assert session.snapshot().on_ground and not session.snapshot().armed
            assert [r.command for r in session.results_after(0) if r.final and r.success] == [
                "takeoff", "waypoints", "land",
            ] * 2
        finally:
            report = window.finalize_process_exit()
            window.hide()
            window.deleteLater()
        assert report.success and not session.worker and not session._pending
        saved = json.loads(window._simulation.preferences.read_text())["drafts"]["fuyang"]
        assert saved["points"] == manual and saved["altitude"] == 1.2
        _check_flight(session, runs)
