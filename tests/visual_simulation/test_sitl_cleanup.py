"""Use fake workers to verify isolated log storage and post-fault landing evidence."""

import gzip
import os
import signal
import socket
import sys
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest

from ground_station_core.models import FlightMode, VehicleSnapshot
from ground_station_core.vehicle_telemetry import VehicleTelemetry
from ground_station_core.waypoint_io import Waypoint
from visual_simulation import profile_run
from visual_simulation.line.collect import trace, trace_file
from visual_simulation.sitl import isolation, mission, stack


def test_batch_owns_one_control_lease_and_signals_only_running_workers(tmp_path, monkeypatch):
    monkeypatch.setattr(isolation, "CONTROL_LOCK", tmp_path / "control.lock")
    spawn = Mock(side_effect=[Mock(), Mock()])
    monkeypatch.setattr(isolation, "spawn", spawn)
    batch = isolation.BatchWorkers(2)
    try:
        with isolation._control_lock():  # An offline-only batch takes no control lease.
            pass
        first, second = batch.start({}), batch.start({})
        lease = spawn.call_args_list[0].kwargs["_lease"]
        assert spawn.call_args_list[1].kwargs["_lease"] is lease
        batch.finished(first)
        with pytest.raises(RuntimeError, match="控制权"):
            isolation._control_lock()
        second.poll.return_value = None
        batch.stop()
        first.stdin.close.assert_not_called()
        second.stdin.close.assert_called_once()
        second.kill.assert_not_called()
        assert batch.start({}) is None
        batch.stop()
        second.kill.assert_called_once()
        batch.finished(second)
    finally:
        batch.close()
    with isolation._control_lock():
        pass


def test_batch_renderer_settings_use_the_private_mount(tmp_path, monkeypatch):
    popen = Mock()
    monkeypatch.setattr(isolation.subprocess, "Popen", popen)
    monkeypatch.setattr(isolation, "runtime_paths", lambda _: (tmp_path, {}, []))
    with (tmp_path / "lease").open("w") as lease:
        isolation.spawn({"experiment": {"video": {"backend": "egl"}}}, _lease=lease)
        assert popen.call_args.kwargs["pass_fds"] == (lease.fileno(),)
    assert popen.call_args.kwargs["env"]["HOME"] == isolation.PRIVATE_TMP
    assert popen.call_args.args[0][-1] == "--worker"
    boot = isolation._LAUNCHER.read_text()
    assert isolation.PRIVATE_TMP.startswith("/dev/shm/") and isolation.PRIVATE_TMP in boot
    assert all(flag in boot for flag in ("--map-root-user", "--net", "--ipc", "--mount", "--pid",
                                         "--kill-child", "--mount-proc", "tmpfs /dev/shm"))


def test_private_memory_mount_cannot_hide_a_record(tmp_path):
    (tmp_path / "mounted").symlink_to("/dev/shm", target_is_directory=True)
    with pytest.raises(ValueError, match="私有"):
        isolation.spawn({"path": tmp_path / "mounted" / "hidden"})


def test_early_exit_while_sending_spec_still_reaps_worker(tmp_path, monkeypatch):
    """Use a real buffered pipe with a closed reader. No child process starts."""
    monkeypatch.setattr(isolation, "CONTROL_LOCK", tmp_path / "control.lock")
    monkeypatch.setattr(isolation, "runtime_paths", lambda _: (tmp_path, {}, []))
    reader, writer = os.pipe()
    os.close(reader)
    with os.fdopen(writer, "wb") as stream:
        process = Mock(stdin=stream)
        monkeypatch.setattr(isolation.subprocess, "Popen", Mock(return_value=process))
        with pytest.raises(BrokenPipeError):
            isolation.spawn({"experiment": {"video": {"backend": "egl"}}})
        assert stream.closed
    process.wait.assert_called_once()


@pytest.mark.parametrize("force", [False, True])
def test_launch_waits_for_archive_until_explicit_second_interrupt(monkeypatch, capsys, force):
    proc = Mock(returncode=None)
    proc.poll.side_effect = lambda: proc.returncode

    def wait():  # A launcher timeout would interrupt a valid long media drain.
        if proc.wait.call_count == 1:
            raise KeyboardInterrupt
        proc.stdin.close.assert_called()
        if force and proc.wait.call_count == 2:
            raise KeyboardInterrupt
        proc.returncode = -9 if force else 130
        return proc.returncode

    proc.wait.side_effect = wait
    monkeypatch.setattr(isolation, "spawn", lambda spec: proc)
    assert isolation.launch({}) == 130
    assert proc.kill.call_count == int(force)
    assert proc.wait.call_count == 2 + int(force)
    proc.send_signal.assert_not_called()
    message = capsys.readouterr().err
    assert "日志回拷" in message and "再次按 Ctrl+C" in message
    assert ("已强制停止" in message) is force


@pytest.mark.parametrize("requests", [
    (signal.SIGINT,), (signal.SIGTERM,),
    (signal.SIGTERM, signal.SIGINT), (signal.SIGINT, signal.SIGTERM),
])
def test_profiler_forwards_each_interrupt_only_to_its_cli(tmp_path, monkeypatch, requests):
    previous = dict.fromkeys((signal.SIGINT, signal.SIGTERM), signal.SIG_IGN)
    handlers = previous.copy()

    def install(sig, handler):
        old, handlers[sig] = handlers[sig], handler
        return old

    def interrupt(index):
        sig = requests[index]
        handlers[sig](sig, None)

    proc = Mock(returncode=None, pid=77)
    proc.poll.side_effect = lambda: proc.returncode

    def wait():
        if len(requests) == 2 and proc.wait.call_count == 1:
            interrupt(1)
        proc.returncode = 130
        return proc.returncode

    proc.wait.side_effect = wait
    start = Mock(return_value=proc)
    monkeypatch.setattr(profile_run, "signal", SimpleNamespace(
        SIGINT=signal.SIGINT, SIGTERM=signal.SIGTERM, signal=install, default_int_handler=signal.default_int_handler))
    monkeypatch.setattr(profile_run, "subprocess", SimpleNamespace(Popen=start))
    monkeypatch.setitem(sys.modules, "psutil", Mock())
    monkeypatch.setattr(profile_run, "sample", lambda *_: interrupt(0))
    monkeypatch.setattr(sys, "argv", ["profile_run", str(tmp_path / "profile.jsonl"), "run", "--mode", "sitl"])
    assert profile_run.main() == 130
    assert start.call_args.kwargs["start_new_session"] is True
    assert proc.send_signal.call_args_list == [call(signal.SIGINT)] * len(requests)
    proc.kill.assert_not_called()
    assert handlers == previous


def _rec(tmp_path):
    path = tmp_path / "record"
    path.mkdir()
    return SimpleNamespace(path=path, manifest={"experiment": {"camera_rig": {"version": 1}}},
                           update=Mock(), event=Mock(), timeline_error=None)


def test_station_cancellation_during_a_ready_service_cannot_start_the_next_request(tmp_path):
    """The service and a takeover can become ready during the same poll."""
    owner = mission.Mission.__new__(mission.Mission)
    owner.rec, owner.stack, owner.node = _rec(tmp_path), Mock(), Mock()
    owner.cleaning, owner.telemetry, owner.node.feed.error = False, None, None
    owner.node.feed.rig = None
    owner._perturb = Mock()
    owner.poll_control = Mock(side_effect=[None, isolation.StopRequested])
    with pytest.raises(isolation.StopRequested):
        owner.wait(lambda: True, 1, "Tag 服务")
    owner.cleaning = True
    assert owner.wait(lambda: True, 1, "保护降落确认")
    assert owner.poll_control.call_count == 2


_IDLE = VehicleSnapshot(onboard_available=True, connected=True, on_ground=True)


def _closing(tmp_path, snapshot, *, requested=True, disconnected=False):
    owner = mission.Mission.__new__(mission.Mission)
    owner.ctrl, owner.rec, owner.log, owner.telemetry = Mock(), _rec(tmp_path), Mock(), None
    owner._settled = None
    owner.disconnected, owner.gated, owner.flight_requested = disconnected, True, requested
    owner.log.snapshot.return_value = []
    owner.ctrl.snapshot.return_value = snapshot
    owner.ctrl.preview_samples.return_value = ((1, 0, snapshot),)
    owner.stack, owner.poll_control = Mock(), Mock(side_effect=isolation.StopRequested)
    return owner


def test_parent_loss_stops_renewing_without_submitting_cleanup_flight_commands(tmp_path):
    owner = _closing(tmp_path, replace(_IDLE, armed=True, on_ground=False), disconnected=True)

    def landed(predicate, timeout, label):
        owner.ctrl.release_control.assert_called_once()
        owner.ctrl.snapshot.return_value = _IDLE
        assert predicate()

    owner.wait = landed
    assert owner.close()
    owner.ctrl.request_land.assert_not_called()
    owner.ctrl.stop.assert_called_once()
    assert [c.args[0] for c in owner.rec.event.mock_calls] == ["lease_lost", "landed"]


@pytest.mark.parametrize("gated, snapshot, landed", [
    (False, _IDLE, False), (True, VehicleSnapshot(), False), (True, _IDLE, True),
])
def test_stopping_before_flight_does_not_wait_or_infer_landing(tmp_path, gated, snapshot, landed):
    owner = _closing(tmp_path, snapshot, requested=False)
    owner.gated = gated
    owner.wait = Mock(side_effect=AssertionError)
    assert owner.close() is landed
    owner.ctrl.request_land.assert_not_called()
    owner.ctrl.stop.assert_called_once()
    owner.rec.event.assert_not_called()


def test_automatic_takeoff_marks_pending_flight_before_waiting_for_result(tmp_path):
    owner = _closing(tmp_path, _IDLE, requested=False)
    owner.options = {"strategy": "straight"}
    owner.finish = Mock(side_effect=isolation.StopRequested)
    with pytest.raises(isolation.StopRequested):
        owner._fly([SimpleNamespace(z=1.0)], ())
    assert owner.flight_requested
    owner.finish.assert_called_once_with(owner.ctrl.request_takeoff.return_value)


@pytest.mark.parametrize("locked", [0, 2])
def test_automatic_route_requires_takeoff_guard_readback(tmp_path, locked):
    snapshot = replace(_IDLE, waypoint_configuration_locked=True, locked_motion_guard=locked)
    owner = _closing(tmp_path, snapshot)
    owner.options = {"strategy": "straight", "motion_guard": "enforce", "baseline_hold_s": 0, "tag_search": False}
    owner.rec.manifest["scene"] = {}
    owner.media, owner.finish, owner.wait = None, Mock(), Mock()
    points = [Waypoint(1, 0, 1, 0)]
    if locked == 2:
        owner._fly(points, (0, 2, 1))
        assert owner.ctrl.request_waypoints.call_args.kwargs["motion_guard"] == 2
    else:
        with pytest.raises(RuntimeError, match="运动保护"):
            owner._fly(points, (0, 2, 1))
        owner.ctrl.request_waypoints.assert_not_called()
    assert owner.ctrl.request_takeoff.call_args.kwargs["motion_guard"] == 2


def test_expired_armed_status_cannot_claim_landing_or_complete_an_inspection(tmp_path):
    telemetry = VehicleTelemetry("test")
    telemetry._snapshot = replace(_IDLE, armed=True)
    telemetry._last_status_time = mission.time.monotonic() - 10
    stale = telemetry.snapshot()
    assert stale.on_ground and not stale.armed and not stale.onboard_available
    owner = _closing(tmp_path, stale)
    owner._fly, owner._complete_delivery = Mock(), Mock()
    owner.sorties, owner.media = 0, Mock(plan=["normal"])
    with pytest.raises(RuntimeError, match="未确认落地"):
        owner._inspect_repeatedly(())
    owner._complete_delivery.assert_called_once_with(False, None)
    assert not owner._landed()


@pytest.mark.parametrize("status", [
    replace(_IDLE, onboard_available=False),
    replace(_IDLE, connected=False), replace(_IDLE, endpoint_conflict=True),
    replace(_IDLE, reboot_in_progress=True), replace(_IDLE, controller_active=True),
    replace(_IDLE, active_mode=FlightMode.TAKEOFF), replace(_IDLE, active_mode=FlightMode.LAND),
])
def test_unconfirmed_flight_times_out_without_a_landed_event(tmp_path, monkeypatch, status):
    owner = _closing(tmp_path, status)
    clock = SimpleNamespace(now=0)
    monkeypatch.setattr(mission, "time", SimpleNamespace(
        monotonic=lambda: clock.now, sleep=lambda _: setattr(clock, "now", clock.now + 1),
    ))
    assert not owner.close()
    assert 0 < clock.now <= 65
    owner.ctrl.request_land.assert_not_called()
    owner.poll_control.assert_not_called()
    assert [c.args[0] for c in owner.rec.event.mock_calls] == ["cleanup"]
    assert "未确认落地" in owner.rec.event.call_args.args[1]


def test_stop_across_delayed_arming_requires_new_status_after_release(tmp_path, monkeypatch):
    """Old IDLE, pending TAKEOFF and stale lease samples must all fail the landing check."""
    owner = _closing(tmp_path, _IDLE)
    owner.finish = Mock()
    starting = replace(_IDLE, active_mode=FlightMode.TAKEOFF, controller_active=True,
                       control_authority=True, lease_active=True)
    frames = [_IDLE, starting, starting, replace(starting, armed=True),
              replace(_IDLE, lease_active=True), _IDLE]
    clock = SimpleNamespace(now=0)

    def advance(_):
        clock.now += 1
        owner.ctrl.snapshot.return_value = frames[clock.now]

    monkeypatch.setattr(mission, "time", SimpleNamespace(monotonic=lambda: clock.now, sleep=advance))
    owner.ctrl.preview_samples.side_effect = lambda after: clock.now > after
    assert owner.settle_flight()
    owner.ctrl.stop.assert_not_called()
    assert owner.close()
    assert clock.now == 5
    owner.ctrl.request_land.assert_called_once()
    owner.finish.assert_called_once_with(owner.ctrl.request_land.return_value, 50)
    owner.ctrl.release_control.assert_called_once()
    owner.poll_control.assert_not_called()
    owner.ctrl.stop.assert_called_once()


def test_no_post_stop_sample_cannot_reuse_prior_idle(tmp_path):
    owner = _closing(tmp_path, _IDLE)
    owner.ctrl.preview_samples.return_value = ()

    def timeout(predicate, *_):
        assert not predicate()
        raise TimeoutError("no new sample")

    owner.wait = timeout
    assert not owner.close()
    owner.ctrl.request_land.assert_not_called()
    owner.ctrl.stop.assert_called_once()


def _private_stack(tmp_path, monkeypatch):
    rec = _rec(tmp_path)
    private = tmp_path / "private"
    private.mkdir()
    check, allocate = Mock(), Mock(return_value=str(private))
    monkeypatch.setattr(stack, "check_namespace", check)
    monkeypatch.setattr(stack.tempfile, "mkdtemp", allocate)
    graph = stack.Stack(rec, tmp_path)
    check.assert_called_once()
    assert allocate.call_args.kwargs["dir"] == "/dev/shm"
    assert graph.logs.parent == graph.fdm.parent == private
    (graph.fdm / "logs").mkdir()
    (graph.fdm / "logs/00000001.BIN").write_bytes(b"dataflash")
    (graph.logs / "line-input.jsonl").write_bytes(b'{"frame":1}\n')
    (graph.logs / "onboard-control-diagnostics-1.log").write_bytes(b"control")
    (rec.path / "logs").mkdir()
    (rec.path / "logs/exception.log").write_text("original")
    return graph


def test_legacy_stack_keeps_original_directory(tmp_path, monkeypatch):
    rec = _rec(tmp_path)
    rec.manifest["experiment"].clear()
    monkeypatch.setattr(stack.tempfile, "mkdtemp", Mock(side_effect=AssertionError))
    graph = stack.Stack(rec, tmp_path)
    plain = graph.logs / "line-input.jsonl"
    plain.write_bytes(b'{"frame":1}\n{"frame":2')
    graph.archive()
    assert graph.logs == rec.path / "logs" and graph.fdm == rec.path / "sitl"
    assert trace_file(plain) == plain and list(trace(plain)) == [{"frame": 1}]
    rec.update.assert_not_called()


def test_private_stack_restores_original_layout_after_writers_stop(tmp_path, monkeypatch):
    graph = _private_stack(tmp_path, monkeypatch)
    graph.processes["onboard"] = Mock()
    with pytest.raises(RuntimeError, match="尚未停止"):
        graph.archive()
    graph.processes.clear()
    source = graph.logs / "line-input.jsonl"
    raw = b'{"frame":1}\n{"frame":2}\n{"detail":"\xe4'
    source.write_bytes(raw)
    graph.archive()
    files = graph.rec.update.call_args.kwargs["runtime_files"]
    assert files["archived"] and files["files"] == 3
    root = graph.rec.path
    assert (root / "sitl/logs/00000001.BIN").read_bytes() == b"dataflash"
    plain = root / "logs/line-input.jsonl"
    packed = root / "logs/line-input.jsonl.gz"
    assert not plain.exists() and trace_file(plain) == packed
    assert gzip.decompress(packed.read_bytes()) == source.read_bytes() == raw
    assert list(trace(plain)) == [{"frame": 1}, {"frame": 2}]
    assert files["bytes"] == packed.stat().st_size + len(b"dataflash") + len(b"control")
    assert (root / "logs/onboard-control-diagnostics-1.log").read_text() == "control"
    assert (root / "logs/exception.log").read_text() == "original"


@pytest.mark.parametrize("suffix", ("", ".gz"))
def test_private_archive_reports_collision_and_preserves_other_logs(tmp_path, monkeypatch, suffix):
    graph = _private_stack(tmp_path, monkeypatch)
    first = graph.rec.path / f"logs/line-input.jsonl{suffix}"
    first.write_text("do not replace")
    with pytest.raises(RuntimeError, match="归档失败"):
        graph.archive()
    files = graph.rec.update.call_args.kwargs["runtime_files"]
    assert not files["archived"] and len(files["errors"]) == 1
    assert first.read_text() == "do not replace"
    assert list(first.parent.glob("line-input*")) == [first]
    assert (graph.rec.path / "sitl/logs/00000001.BIN").read_bytes() == b"dataflash"


def test_private_archive_removes_incomplete_trace_after_write_failure(tmp_path, monkeypatch):
    graph = _private_stack(tmp_path, monkeypatch)
    copy = stack.shutil.copyfileobj

    def fail_trace(src, dst, **kwargs):
        if src.name.endswith("line-input.jsonl"):
            dst.write(b'{"fr')
            raise OSError("disk full")
        copy(src, dst, **kwargs)

    monkeypatch.setattr(stack.shutil, "copyfileobj", fail_trace)
    with pytest.raises(RuntimeError, match="disk full"):
        graph.archive()
    assert trace_file(graph.rec.path / "logs/line-input.jsonl") is None
    assert (graph.logs / "line-input.jsonl").read_bytes() == b'{"frame":1}\n'
    assert (graph.rec.path / "sitl/logs/00000001.BIN").read_bytes() == b"dataflash"


def test_failed_stop_does_not_allow_archive_before_child_exits(tmp_path, monkeypatch):
    graph = _private_stack(tmp_path, monkeypatch)
    child = Mock()
    graph.processes["sitl"] = child
    child.poll.side_effect = [None, 0]
    child.send_signal.side_effect = OSError("interrupted")
    with pytest.raises(OSError, match="interrupted"):
        graph.stop("sitl")
    with pytest.raises(RuntimeError, match="尚未停止"):
        graph.archive()
    graph.close()
    graph.archive()
    assert graph.rec.update.call_args.kwargs["runtime_files"]["archived"]


def test_post_fault_landing_is_frozen_before_observer_stops_and_keeps_0d(tmp_path):
    air = replace(_IDLE, armed=True, on_ground=False, autopilot_mode="LAND")
    owner = _closing(tmp_path, air, requested=False)
    owner.node = SimpleNamespace(feed=SimpleNamespace(error="late camera error"))
    owner.media = Mock(plan=[])
    owner.media.finish.return_value = {"terminal": "0D", "landed": True, "error": "Odin timeout"}

    def wait(predicate, timeout, label):
        owner.ctrl.snapshot.return_value = replace(air, armed=False)
        assert not predicate()
        owner.ctrl.snapshot.return_value = _IDLE
        return predicate()

    owner.wait = wait
    owner.ctrl.stop.side_effect = lambda: setattr(owner.ctrl.snapshot, "return_value", VehicleSnapshot())
    landed = owner.close()
    assert landed and not owner.ctrl.snapshot().on_ground
    summary = owner._complete_delivery(landed, "Odin timeout")
    owner.media.finish.assert_called_once_with(landed=True, error="Odin timeout")
    owner.ctrl.request_land.assert_not_called()
    assert summary["terminal"] == "0D"


def _worker(tmp_path, monkeypatch):
    """Exercise worker teardown using only in-memory stand-ins for ROS and the flight stack."""
    rec = _rec(tmp_path)
    rec.manifest["experiment"].update(strategy="line", fault=None, metrics=[], video={"backend": "egl"})
    rec.close = Mock()
    obs, graph, operation = Mock(), Mock(processes={}), Mock()
    obs.feed.threads, obs.feed.error, obs.feed.odom = [True], None, None
    graph.logs = tmp_path / "private-logs"
    ros, executor = Mock(), Mock()
    ros.ok.return_value = True
    ordering = []

    operation.flight_requested, operation.disconnected = False, False
    operation.media = None
    graph.close.side_effect = lambda: ordering.append("stopped")
    ros.shutdown.side_effect = lambda: ordering.append("ros_done")
    graph.archive.side_effect = lambda: ordering.append("archived")
    rec.end_live = lambda: ordering.append("end_live")
    monkeypatch.setattr(sys, "path", sys.path.copy())
    monkeypatch.setenv("ROS_LOG_DIR", "old")
    monkeypatch.setenv("ROS_HOME", "old")
    monkeypatch.setitem(sys.modules, "rclpy", ros)
    monkeypatch.setitem(sys.modules, "rclpy.executors", SimpleNamespace(SingleThreadedExecutor=lambda: executor))
    monkeypatch.setitem(sys.modules, "visual_simulation.sitl.observer", SimpleNamespace(Observer=lambda _: obs))
    monkeypatch.setattr("visual_simulation.sitl.versions.loaded_stack", Mock(return_value={}))
    monkeypatch.setattr(mission, "check_namespace", Mock())
    monkeypatch.setattr(mission, "_check_layout", Mock())
    monkeypatch.setattr(mission, "write_configs", Mock())
    monkeypatch.setattr(mission, "Recorder", Mock(return_value=rec))
    monkeypatch.setattr(mission, "Mission", Mock(return_value=operation))
    monkeypatch.setattr(mission, "Stack", Mock(return_value=graph))
    monkeypatch.setattr("visual_simulation.experiment.load_experiment", lambda cfg: cfg)
    monkeypatch.setattr("visual_simulation.line.collect.append_line", lambda *_: ordering.append("line"))
    monkeypatch.setattr("cv2.setNumThreads", Mock())
    return rec, obs, graph, operation, ordering


@pytest.mark.parametrize("requested, landed, terminal, code", [
    (False, False, "cancelled", 130),
    (True, True, "cancelled", 130),
    (True, False, "failed", 1),
])
def test_station_stop_records_unconfirmed_landing_separately_from_archive(
    tmp_path, monkeypatch, requested, landed, terminal, code,
):
    rec, _, graph, operation, _ = _worker(tmp_path, monkeypatch)
    operation.flight_requested = requested
    operation.close.return_value = landed
    monkeypatch.setattr("visual_simulation.sitl.station_link.serve", Mock(return_value=("cancelled", "主动停止")))
    host, worker = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    # unshare --fork retains its own copy until the worker finishes archiving.
    observed = []
    with host, worker, worker.dup():
        graph.archive.side_effect = lambda: observed.append(host.recv(1, socket.MSG_DONTWAIT))
        result = mission.run({"ardupilot": "unused", "experiment": rec.manifest["experiment"],
                              "station_fd": worker.detach(), "station_id": "test"})
    assert observed == [b""]
    assert result == code
    rec.update.assert_any_call(station_id="test", driver=mission.STATION_DRIVER, reproduce=None)
    rec.update.assert_any_call(flight_status=terminal, landed=landed, disconnected=False)
    graph.archive.assert_called_once()
    error = rec.close.call_args.kwargs["error"]
    if terminal == "failed":
        assert "未确认落地" in error
    else:
        assert error == "主动停止"
    rec.close.assert_called_once_with(terminal, error=error, archive_status="complete")


@pytest.mark.parametrize(("initial", "reader_closed"), [(None, False), ("Odin timeout", False), ("Odin timeout", True)])
def test_worker_tail_failure_preserves_first_error_and_archive_order(tmp_path, monkeypatch, initial, reader_closed):
    rec, obs, graph, operation, ordering = _worker(tmp_path, monkeypatch)

    def execute():
        if reader_closed:
            monkeypatch.setattr(mission, "print", Mock(side_effect=BrokenPipeError), raising=False)
            monkeypatch.setattr(mission.traceback, "print_exc", Mock(side_effect=BrokenPipeError))
            operation.close.side_effect = RuntimeError("cleanup failure")
        if initial:
            raise RuntimeError(initial)

    operation.execute.side_effect = execute
    operation.close.return_value = True
    obs.feed.close.side_effect = lambda: setattr(obs.feed, "error", "exposure flush")
    assert mission.run({"ardupilot": "unused", "experiment": rec.manifest["experiment"]}) == 1
    assert os.environ["ROS_LOG_DIR"] == str(graph.logs)
    assert ordering == ["stopped", "ros_done", "archived", "end_live", "line"]
    operation.close.assert_called_once()
    if reader_closed:
        rec.event.assert_any_call("cleanup", "cleanup failure")
    if initial:
        assert initial in (graph.logs / "exception.log").read_text()
    rec.close.assert_called_once_with("failed", error=initial or "exposure flush")
