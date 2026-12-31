"""Exercise ground_station option gates, receipts and operator lifetime with no vehicle or ROS worker."""

import json
import socket
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from ground_station_core.config import INTERFACE_VERSION
from ground_station_core.models import FlightMode, VehicleSnapshot
from ground_station_core.upstream.sequence import ExecutionPlan
from ground_station_core.waypoint_io import RouteTag, Waypoint
from visual_simulation import session
from visual_simulation.sitl import isolation
from visual_simulation.sitl import station_link as link

_GRANT = {"client_instance": 23, "connection_generation": 4, "lease_generation": 63, "navigation": ["odom", ""]}


def _snapshot(strategy):
    return VehicleSnapshot(
        onboard_available=True, interface_version=INTERFACE_VERSION,
        line_follow_protocol=1, tag_search_protocol=1, armed=True, control_authority=True,
        lease_owner=session.Session.source_id, lease_client_instance=23, lease_generation=63, lease_active=True,
        waypoint_configuration_locked=True, flight_strategy=link.Strategy(strategy),
        locked_reference_generator=link.Generator.TRAPEZOIDAL_PROFILE,
        locked_tracking_controller=link.Tracker.TRAJECTORY_PD_DOB, avoidance_ready=True,
    )


def _controller(mission):
    mission.ctrl.source_id = session.Session.source_id
    mission.ctrl.command_context.side_effect = lambda: (mission.ctrl.snapshot(), 23, 4, 63)


def test_visual_inspection_checks_the_live_cache_before_takeoff(tmp_path, monkeypatch):
    """An ID-only 03 must use the current service configuration before takeoff."""
    from correction_service import INTERFACE_VERSION as correction_version

    visual = session.Session(tmp_path)
    visual.id = "visual"
    mission = Mock(options=visual.options)
    _controller(mission)
    mission.ctrl.snapshot.return_value = replace(_snapshot(0), armed=False, connected=True)
    mission.ctrl.preview_samples.return_value = []
    mission.rec.seconds.return_value = 0.
    mission.node.feed.rig = mission.node.feed.last = mission.node.tag = None
    mission.node.count_publishers.return_value = 1
    status = SimpleNamespace(
        interface_version=correction_version, service_available=True, service_instance_id="sim",
        config_fingerprint="current", window_size=2, configured_tag_ids=[2], tag_search_protocol=1,
        application_state_text="none",
    )
    point = Waypoint(1, 0, 1.25, 0, is_calibration=True, calibration_tag_id=2)
    plan = ExecutionPlan(waypoints=(point,), tag_search=True, strategy=link.Strategy.LINE_FOLLOW)
    local, worker = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with local, worker:
        visual.channel = local
        server = link._Link(mission, worker, visual.id)

        def display(tag):
            mission.node.tag = tag
            server._display()
            visual._accept(link.station_packets.receive(local, socket.MSG_DONTWAIT))

        display(None)
        with pytest.raises(ValueError, match="校准服务"):
            visual.validate_inspection(plan)
        visual.validate_inspection(ExecutionPlan(waypoints=(Waypoint(1, 0, 1.25, 0),)))
        display(status)
        visual.validate_inspection(plan)
        missing = replace(plan, waypoints=(point._replace(calibration_tag_id=4),))
        with pytest.raises(ValueError, match="Tag 4"):
            visual.validate_inspection(missing)
        visual.validate_inspection(replace(missing, route_tags=((4, RouteTag(0, 0, 0, 0, .2)),)))
        with pytest.raises(ValueError, match="窗口"):
            visual.validate_inspection(replace(plan, waypoints=(point, point._replace(continue_window=True))))

        # Display refresh is not a new correction heartbeat.
        with monkeypatch.context() as clock:
            clock.setattr(time, "monotonic", Mock(return_value=time.monotonic() + 4.))
            display(status)
            with pytest.raises(ValueError, match="超时"):
                visual.validate_inspection(plan)
        display(SimpleNamespace(**dict(vars(status), application_state_text="unknown")))
        with pytest.raises(ValueError, match="结果未知"):
            visual.validate_inspection(plan)
        display(SimpleNamespace(**dict(vars(status), tag_search_protocol=0)))
        with pytest.raises(ValueError, match="寻码"):
            visual.validate_inspection(plan)
        display(SimpleNamespace(interface_version=correction_version))
        with pytest.raises(ValueError, match="缺少必要字段"):
            visual.validate_inspection(plan)
        mission.ctrl.snapshot.return_value = replace(_snapshot(0), armed=False, connected=False)
        display(status)
        with pytest.raises(ValueError, match="机载状态"):
            visual.validate_inspection(missing)
        assert not visual.number and not visual._pending
        with pytest.raises(BlockingIOError):
            worker.recv(1, socket.MSG_DONTWAIT)


def test_manual_stop_and_previous_driver_names(tmp_path):
    from ground_station_core.startup import APP_NAME
    from visual_simulation.sitl import STATION_DRIVER, STATION_DRIVERS

    mission = Mock(options=session.Session(tmp_path).options)
    mission.node.feed.error = mission.telemetry.error = mission.rec.timeline_error = None
    mission.ctrl.snapshot.return_value = VehicleSnapshot(armed=False)
    mission.ctrl.results_after.return_value = []
    left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with left, right:
        right.send(json.dumps({"session": "test", "number": 1, "op": "stop"}).encode())
        assert link.serve(mission, left, "test") == ("complete", None)
    assert STATION_DRIVER == APP_NAME
    assert {APP_NAME, "v5"}.issubset(STATION_DRIVERS)


def test_observer_clock_belongs_to_one_coherent_draft(tmp_path):
    from visual_simulation.station import _read_preview

    visual = session.Session(tmp_path)
    visual.id, visual.path = "run", tmp_path
    visual.elapsed, visual.draft, visual.revision = 3.25, None, 0
    visual.observe([], None, (0, 2, 1), {}, search=False)
    first = (tmp_path / "draft.json").read_text()
    visual.observe([], None, (3, 2, 1), {}, search=True)
    draft, view = _read_preview(tmp_path, "run", 1)
    assert draft["revision"] == view["revision"] == 2 and view["time"] == 3.25
    assert draft["search"] and not visual.number
    with pytest.raises(ValueError, match="会话"):
        _read_preview(tmp_path, "other", 0)
    (tmp_path / "draft.json").write_text(first)
    assert _read_preview(tmp_path, "run", 0) is None
    (tmp_path / "view.json").write_text(json.dumps(dict(view, revision=1)))
    assert _read_preview(tmp_path, "run", 2) is None


def test_preview_cannot_open_a_host_client_on_a_stale_mode(tmp_path, monkeypatch):
    from ground_station_core.config import HARDWARE_DOMAIN_ID
    from ground_station_core.qt_ui import preview_tags
    from visual_simulation.station import _Tags

    client = Mock()
    monkeypatch.setattr(preview_tags, "_client_for_hardware", client)
    visual = session.Session(tmp_path)
    visual._received_at, visual._snapshot = time.monotonic(), _snapshot(0)
    tags = _Tags(visual)
    tags.source, tags.table = "previous", {4: object()}
    tags.refresh(replace(_snapshot(0), connected=True), "hardware", HARDWARE_DOMAIN_ID)
    assert not tags.source and not tags.table
    client.assert_not_called()


def test_only_native_lidar_sessions_may_select_planner_controls(tmp_path):
    with pytest.raises(ValueError, match="原生规划"):
        session.Session(tmp_path, "aisle", {"strategy": "hover_on_obstacle", "correction": "multi"})
    native = {"strategy": "hover_on_obstacle", "native_planner": True}
    with pytest.raises(ValueError, match="lidar"):
        session.Session(tmp_path, "tag13", native)
    allowed = session.Session(tmp_path, "aisle", native).strategies
    assert set(allowed) == {"straight", "avoid", "hover_on_obstacle"}
    assert link.check_profile([0, 2, 1], allowed, _snapshot(0), armed=True) == link.Strategy.STRAIGHT
    for strategy in (1, 2):
        snapshot = _snapshot(strategy)
        assert link.check_profile([strategy, 2, 1], allowed, snapshot, armed=True) == strategy
        for bad in ((3, 2, 1), (strategy, 0, 1), (strategy, 2, 0), (strategy, 4, 1)):
            with pytest.raises(ValueError):
                link.check_profile(bad, allowed, snapshot)
        with pytest.raises(ValueError, match="就绪"):
            link.check_profile([strategy, 2, 1], allowed, replace(snapshot, avoidance_ready=False))
    visual = session.Session(tmp_path, "aisle", native)
    mission = Mock(options=visual.options)
    mission.rec.manifest = {"scene": visual.scene, "planner": {"backend": "cpu"}}
    mission.stack.processes = {"planner": object()}
    mission.node.lidar.fresh = False
    with pytest.raises(ValueError, match="扫描"):
        link._ready(mission, [1, 2, 1], _snapshot(1))
    mission.node.lidar.fresh = True
    link._ready(mission, [1, 2, 1], _snapshot(1))


def test_private_scan_displays_a_confirmed_pole_and_only_the_current_execution(tmp_path):
    """Task-frame GUI data must disappear on expiry, source changes or missing files."""
    import numpy as np

    from ground_station_core.qt_ui.preview_scene import CLOUD_LIMIT
    from visual_simulation.station import _LocalScene

    client = session.Session(tmp_path, "cylinder", {"native_planner": True, "strategy": "avoid"})
    client.path, client.elapsed, client._received_at = tmp_path, 1., time.monotonic()
    snapshot = client._snapshot = replace(_snapshot(1), avoidance_state=2, connected=True, status_age_seconds=0.)
    np.save(tmp_path / "scan.npy", np.ones((5_000, 3), dtype=np.float32))
    np.save(tmp_path / "path.npy", np.eye(3, dtype=np.float32))
    client.scan = {
        "t": 1., "path": "scan.npy", "count": 5_000, "anchor": [0, 0, 0],
        "execution": {"t": .9, "count": 3, "path": "path.npy"},
        "cylinder": {"center": [1.5, 0, 1.6], "size": [.36, .36, 3.75]},
    }
    scene = _LocalScene(client)
    frame = scene.refresh(snapshot, "simulation", client.domain_id, cloud=True)
    assert len(frame.path) == 3 and frame.obstacles[0].radius == .18 and 0 < len(frame.cloud) <= CLOUD_LIMIT
    waiting = scene.refresh(replace(snapshot, avoidance_state=1), "simulation", client.domain_id)
    assert not waiting.cloud and not waiting.path and waiting.obstacles == frame.obstacles
    assert not scene.refresh(snapshot, "hardware", client.domain_id, cloud=True).obstacles
    (tmp_path / "scan.npy").unlink()
    assert "读取失败" in scene.refresh(snapshot, "simulation", client.domain_id, cloud=True).reason
    client.elapsed = 2.
    expired = scene.refresh(snapshot, "simulation", client.domain_id, cloud=True)
    assert expired.reason and not expired.cloud and not expired.obstacles and not expired.path


def test_visual_waypoints_recheck_search_availability_and_lock(tmp_path, monkeypatch):
    visual = session.Session(tmp_path)
    assert set(visual.strategies) == {"straight", "line"}
    snapshot = _snapshot(3)
    mission = Mock(options=visual.options)
    mission.rec.manifest = {"scene": visual.scene, "line_sources": {"worker.py": "test"}}
    mission.rec.update.side_effect = mission.rec.manifest.update
    mission.node.tag = SimpleNamespace(
        service_available=True, application_state=0, APPLICATION_UNKNOWN=9, active=False,
        automatic_owner="", tag_search_protocol=1, configured_tag_ids=[4],
    )
    mission.node.count_services.return_value = 1
    _controller(mission)
    mission.ctrl.snapshot.return_value = snapshot
    command = {
        **_GRANT,
        "op": "waypoints", "number": 3, "profile": [3, 2, 1], "search": True, "photo_nos": [], "tags": {},
        "points": [list(Waypoint(1, 0, 1.25, 0, is_calibration=True, calibration_tag_id=4))],
    }
    monkeypatch.setattr(link, "verify_sockets", lambda *_: None)
    left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with left, right:
        with pytest.raises(ValueError, match="锁定"):
            link._dispatch(mission, dict(command, profile=[0, 2, 1]), left)
        mission.node.tag.tag_search_protocol = 0
        with pytest.raises(ValueError, match="寻码"):
            link._dispatch(mission, command, left)
        mission.node.tag.tag_search_protocol = 1
        mission.node.count_services.return_value = 0
        with pytest.raises(ValueError, match="校准服务"):
            link._dispatch(mission, command, left)
        mission.ctrl.request_waypoints.assert_not_called()
        mission.node.count_services.return_value = 1
        link._dispatch(mission, command, left)
        assert mission.ctrl.request_waypoints.call_args.kwargs["tag_search"] is True
        assert mission.rec.manifest["executions"][0]["points"][0]["tag_id"] == 4


def test_layout_dispatch_checks_the_actual_pose_after_tag_readback(tmp_path, monkeypatch):
    """A start moved into the other aisle must not take a shortcut through the racks."""
    from visual_simulation.layout import LAYOUTS

    visual = session.Session(tmp_path, LAYOUTS / "pair-closed.json")
    mission = Mock(options=visual.options)
    mission.rec.manifest = {"scene": visual.scene}
    mission.rec.update.side_effect = mission.rec.manifest.update
    before = replace(_snapshot(0), task_position=(0, 0, 1.25))
    _controller(mission)
    command = {
        **_GRANT,
        "op": "waypoints", "number": 3, "profile": [0, 2, 1], "search": False, "photo_nos": [],
        "tags": {"0": [1, 0, 0, 0, .15]},
        "points": [list(Waypoint(3, 0, 1.25, 0, is_calibration=True, calibration_tag_id=0))],
    }
    monkeypatch.setattr(link, "verify_sockets", lambda *_: None)
    monkeypatch.setattr(link, "_configure", Mock())
    left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with left, right:
        mission.ctrl.snapshot.side_effect = [before, replace(before, task_position=(3, 1.7, 1.25))]
        with pytest.raises(ValueError, match="净空"):
            link._dispatch(mission, command, left)
        mission.ctrl.request_waypoints.assert_not_called()
        mission.ctrl.snapshot.side_effect = [before, replace(before, task_position=(.02, 0, 1.25))]
        mission.ctrl.request_waypoints.return_value = 7
        assert link._dispatch(mission, command, left) == 7
        checked = mission.rec.manifest["executions"][0]["path_preflight"]
        assert checked["start"]["x"] == .02 and checked["layout_hash"] == visual.scene["layout_hash"]
        assert checked["result"]["clearance_m"] > 0


def test_disconnect_during_preflight_rejects_buffered_takeoff(tmp_path):
    visual = session.Session(tmp_path)
    mission = Mock(options=visual.options)
    mission.rec.manifest = {"scene": visual.scene}
    _controller(mission)
    mission.ctrl.snapshot.return_value = replace(_snapshot(0), armed=False)
    left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with left, right:
        mission.poll_control = link._Link(mission, left, "test").poll
        mission._gate.side_effect = right.close
        with pytest.raises(ConnectionError, match="断开"):
            link._dispatch(mission, {**_GRANT, "op": "takeoff", "profile": [0, 2, 1], "height": 1.25}, left)
        mission.ctrl.request_takeoff.assert_not_called()


def test_active_stop_signals_a_pending_gate_and_reaches_the_command_loop_once(tmp_path):
    visual = session.Session(tmp_path)
    visual.id, visual.worker = "test", Mock()
    left, right = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with left, right:
        visual.channel = left
        assert visual.cleanup().success and visual.cleanup().success
        assert not visual.worker.stdin.close.called
        assert json.loads(right.recv(1024)) == {"session": "test", "number": 1, "op": "stop"}
        assert right.recv(1024) == b""
        right.send(b"final receipts still accepted")
        assert left.recv(1024) == b"final receipts still accepted"


@pytest.mark.parametrize("phase", ["versions", "popen", "write"])
def test_stop_is_visible_while_station_launch_is_blocked(tmp_path, monkeypatch, phase):
    """Pause each launch boundary. STOP must reach the socket before the blocked call returns."""
    visual = session.Session(tmp_path, experiment="timed")
    monkeypatch.setattr(session, "session_storage", lambda *_: nullcontext(Mock()))
    monkeypatch.setattr(isolation, "CONTROL_LOCK", tmp_path / "control.lock")
    blocked, resume, sent = threading.Event(), threading.Event(), threading.Event()
    worker, done = Mock(), Mock()
    peer = None

    def pause(step):
        if step == phase:
            blocked.set()
            assert resume.wait(5)

    def paths(_backend):
        pause("versions")
        return tmp_path, {}, []

    def create(*_args, pass_fds, **_kwargs):
        nonlocal peer
        peer = socket.fromfd(pass_fds[0], socket.AF_UNIX, socket.SOCK_SEQPACKET)
        peer.settimeout(3)
        pause("popen")
        return worker

    def write(_spec):
        with peer:
            pause("write")
            assert visual.worker is worker
            assert json.loads(peer.recv(4096))["op"] == "stop" and peer.recv(4096) == b""
        visual.path.mkdir()
        data = {"station_id": visual.id, "status": "cancelled", "archive_status": "complete"}
        (visual.path / "manifest.json").write_text(json.dumps(data))

    def send_stop(op):
        number = session.Session._send(visual, op)
        sent.set()
        return number

    worker.stdin.write.side_effect = write
    worker.wait.return_value = 130
    monkeypatch.setattr(visual, "_send", send_stop)
    monkeypatch.setattr(isolation, "runtime_paths", paths)
    monkeypatch.setattr(isolation.subprocess, "Popen", create)
    assert visual.initialize_simulation(Mock(), done) and blocked.wait(3)
    with ThreadPoolExecutor(max_workers=1) as executor:
        final = executor.submit(visual.cleanup)
        try:
            assert sent.wait(3)
            assert not visual.ready and not visual.initialize_simulation(Mock(), Mock())
        finally:
            resume.set()
        report = final.result(timeout=3)
    assert report.success and report.managed_stopped == int(phase != "versions")
    assert (peer is None) == (phase == "versions")
    assert worker.wait.call_count == int(phase != "versions")
    assert not visual.worker and not visual.channel and not visual._budget
    worker.kill.assert_not_called()
    done.assert_not_called()


def test_station_spec_pipe_failure_reaps_registered_worker_once(tmp_path, monkeypatch):
    visual = session.Session(tmp_path, experiment="timed")
    worker, done = Mock(), Mock()
    worker.stdin.write.side_effect = worker.stdin.close.side_effect = BrokenPipeError("spec pipe closed")
    worker.wait.return_value = 1
    monkeypatch.setattr(session, "session_storage", lambda *_: nullcontext(Mock()))
    monkeypatch.setattr(isolation, "CONTROL_LOCK", tmp_path / "control.lock")
    monkeypatch.setattr(isolation, "runtime_paths", lambda _: (tmp_path, {}, []))
    monkeypatch.setattr(isolation.subprocess, "Popen", Mock(return_value=worker))
    assert visual.initialize_simulation(Mock(), done)
    visual.thread.join(3)
    worker.wait.assert_called_once()
    done.assert_called_once_with(False, visual.error)
    assert "spec pipe closed" in visual.error and not visual.cleanup().success
    assert not visual.worker and not visual.channel and not visual._budget


def test_standby_capacity_failure_requests_stop_and_drains_peer(tmp_path, monkeypatch):
    """The receiver owns the budget even before the first display packet."""
    visual, worker, budget, done = session.Session(tmp_path, experiment="timed"), Mock(), Mock(), Mock()
    budget.check.side_effect = ValueError("仿真容量复核失败")
    monkeypatch.setattr(session, "session_storage", lambda *_: nullcontext(budget))
    ready = threading.Event()
    peer = None

    def spawn(spec, *, control, register):
        nonlocal peer
        register(worker)
        peer = control.dup()
        peer.settimeout(3)
        ready.set()
        visual.path.mkdir()
        data = {"station_id": spec["station_id"], "status": "cancelled", "archive_status": "complete"}
        (visual.path / "manifest.json").write_text(json.dumps(data))
        worker.wait.return_value = 130
        return worker

    monkeypatch.setattr(session, "spawn", spawn)
    assert visual.initialize_simulation(Mock(), done)
    assert ready.wait(3)
    with peer:
        assert json.loads(peer.recv(4096))["op"] == "stop"
        assert peer.recv(4096) == b""
    visual.thread.join(3)
    done.assert_called_once_with(False, "仿真容量复核失败")
    worker.wait.assert_called_once()
    assert not visual.ready and not visual._budget and not visual.worker


def test_worker_failure_shows_final_reason_and_cleans_observer(tmp_path, monkeypatch):
    visual = session.Session(tmp_path)
    worker = Mock()
    viewer = Mock()
    viewer.poll.return_value = None
    visual.viewer = viewer

    def spawn(spec, *, control, register):
        register(worker)

        def finish():
            visual.path.mkdir()
            (visual.path / "manifest.json").write_text(json.dumps({"error": "缺少校准服务"}))
        worker.wait.side_effect = finish
        return worker

    monkeypatch.setattr(session, "spawn", spawn)
    done = Mock()
    assert visual.initialize_simulation(Mock(), done)
    visual.thread.join(3)
    done.assert_called_once_with(False, "缺少校准服务")
    viewer.terminate.assert_called_once()
    assert not visual.ready and not visual.worker and not visual.viewer


def test_stop_does_not_hide_an_interrupted_record_or_reuse_a_control_endpoint(tmp_path, monkeypatch):
    """Simulate a worker lost during settlement, after the operator requested a stop."""
    visual = session.Session(tmp_path)
    worker = Mock()
    worker.wait.return_value = 1

    def spawn(spec, *, control, register):
        register(worker)
        visual.path.mkdir()
        manifest = {"station_id": spec["station_id"], "status": "running"}
        (visual.path / "manifest.json").write_text(json.dumps(manifest))
        visual.stopping = True
        return worker

    monkeypatch.setattr(session, "spawn", spawn)
    assert visual.initialize_simulation(Mock(), Mock())
    visual.thread.join(3)
    assert visual.terminal == "interrupted" and "异常退出" in visual.error
    report = visual.cleanup()
    assert not report.success and "异常退出" in report.errors[0]
    assert json.loads((visual.path / "manifest.json").read_text())["status"] == "interrupted"
    assert not visual.ready and not visual.worker and not visual.channel


@pytest.mark.parametrize("identity", [{}, {"station_id": "previous"}])
def test_clean_stop_requires_the_current_session_id(tmp_path, identity):
    visual = session.Session(tmp_path, experiment="timed")
    visual.path, visual.id, visual.stopping = tmp_path, "test", True
    (tmp_path / "manifest.json").write_text(json.dumps({
        **identity, "status": "complete", "landed": True, "archive_status": "complete",
    }))
    with pytest.raises(ValueError, match="本轮会话不符"):
        visual._read_terminal(0)
    assert visual.landed is None and not visual.archive_status


def test_late_timeline_failure_does_not_erase_landing_evidence(tmp_path):
    visual = session.Session(tmp_path, experiment="timed")
    visual.path, visual.id, visual.stopping = tmp_path, "test", True
    (tmp_path / "manifest.json").write_text(json.dumps({
        "station_id": "test", "status": "failed", "landed": True, "archive_status": "complete",
        "timeline_writer": {"error": "时间线写入失败"}, "error": "初始化、飞行或命令执行中结束会话",
    }))
    visual._read_terminal(1)
    assert visual.landed is True and visual.archive_status == "failed"
    error, = visual.cleanup().errors
    assert "已确认落地" in error and "归档失败" in error and "时间线写入失败" in error


@pytest.mark.parametrize("armed", [True, False])
def test_complete_archive_cannot_confirm_an_interrupted_landing(tmp_path, armed):
    visual = session.Session(tmp_path, experiment="timed")
    visual.path, visual.id, visual.stopping = tmp_path, "test", True
    mode = FlightMode.IDLE if armed else FlightMode.TAKEOFF
    visual._snapshot = replace(_snapshot(0), armed=armed, active_mode=mode)
    (tmp_path / "manifest.json").write_text(json.dumps({
        "station_id": "test", "status": "cancelled", "landed": False, "archive_status": "complete",
    }))
    visual._read_terminal(130)
    assert visual.archive_status == "complete" and visual.landed is False
    assert "未确认落地" in visual.cleanup().errors[0]


@pytest.mark.parametrize(("manifest", "code", "problem"), [
    ({"status": "complete", "archive_status": "complete", "landed": True}, 0, ""),
    ({"status": "complete", "landed": True}, 0, "归档未完成"),
    ({"status": "cancelled", "archive_status": "complete", "landed": False, "error": "初始化取消"}, 130, ""),
    ({"status": "failed", "archive_status": "failed", "landed": True, "error": "空间不足"}, 1, "空间不足"),
    ({"status": "cancelled", "archive_status": "failed", "landed": True}, 130, "归档失败"),
    ({"status": "failed", "archive_status": "complete", "error": "飞行栈异常"}, 1, "飞行栈异常"),
    ({"status": "complete", "archive_status": "complete"}, -9, "退出码"),
    (None, 0, "manifest.json"),
])
def test_cleanup_waits_for_archive_and_reports_final_failure(tmp_path, monkeypatch, manifest, code, problem):
    """Production STOP and read-half drain must report failures to the caller of cleanup()."""
    visual = session.Session(tmp_path, experiment="timed")
    worker, done, spawned = Mock(), Mock(), threading.Event()
    monkeypatch.setattr(session, "session_storage", lambda *_: nullcontext(Mock()))
    peer = None

    def spawn(spec, *, control, register):
        nonlocal peer
        register(worker)
        peer = control.dup()
        peer.settimeout(3)
        spawned.set()
        return worker

    def finish():
        if manifest:
            visual.path.mkdir()
            (visual.path / "manifest.json").write_text(json.dumps(dict(manifest, station_id=visual.id)))
        return code

    monkeypatch.setattr(session, "spawn", spawn)
    worker.wait.side_effect = finish
    assert visual.initialize_simulation(Mock(), done) and spawned.wait(3)
    with ThreadPoolExecutor(max_workers=1) as executor:
        final = executor.submit(visual.cleanup)
        with peer:
            assert json.loads(peer.recv(4096))["op"] == "stop" and peer.recv(4096) == b""
            assert not final.done()
        report = final.result(timeout=3)
    done.assert_not_called()
    worker.kill.assert_not_called()
    assert report.managed_stopped == 1 and report.success == (not problem)
    assert report.errors == visual.cleanup().errors
    if problem:
        assert problem in report.errors[0]
    if manifest:
        assert visual.landed is manifest.get("landed") and visual.archive_status == manifest.get("archive_status", "")
