"""Use fake workers to verify isolated log storage and post-fault landing evidence."""

import os
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from visual_simulation.sitl import mission, stack


def _rec(tmp_path):
    path = tmp_path / "record"
    path.mkdir()
    return SimpleNamespace(path=path, manifest={"experiment": {"camera_rig": {"version": 1}}},
                           update=Mock(), event=Mock(), timeline_error=None)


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
    graph.archive()
    assert graph.logs == rec.path / "logs" and graph.fdm == rec.path / "sitl"
    rec.update.assert_not_called()


def test_private_stack_restores_original_layout_after_writers_stop(tmp_path, monkeypatch):
    graph = _private_stack(tmp_path, monkeypatch)
    graph.processes["onboard"] = Mock()
    with pytest.raises(RuntimeError, match="尚未停止"):
        graph.archive()
    graph.processes.clear()
    graph.archive()
    files = graph.rec.update.call_args.kwargs["runtime_files"]
    assert files["archived"] and files["files"] == 3
    root = graph.rec.path
    assert (root / "sitl/logs/00000001.BIN").read_bytes() == b"dataflash"
    assert (root / "logs/line-input.jsonl").read_text() == '{"frame":1}\n'
    assert (root / "logs/onboard-control-diagnostics-1.log").read_text() == "control"
    assert (root / "logs/exception.log").read_text() == "original"


def test_private_archive_reports_collision_and_preserves_other_logs(tmp_path, monkeypatch):
    graph = _private_stack(tmp_path, monkeypatch)
    first = graph.rec.path / "logs/line-input.jsonl"
    first.write_text("do not replace")
    with pytest.raises(RuntimeError, match="归档失败"):
        graph.archive()
    files = graph.rec.update.call_args.kwargs["runtime_files"]
    assert not files["archived"] and len(files["errors"]) == 1
    assert first.read_text() == "do not replace"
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
    assert not (graph.rec.path / "logs/line-input.jsonl").exists()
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
    owner = mission.Mission.__new__(mission.Mission)
    owner.ctrl, owner.rec, owner.log, owner.telemetry = Mock(), _rec(tmp_path), Mock(), None
    owner.node = SimpleNamespace(feed=SimpleNamespace(error="late camera error"))
    owner.disconnected, owner.gated = False, True
    owner.log.snapshot.return_value = []
    owner.media = Mock(plan=[])
    owner.media.finish.return_value = {"terminal": "0D", "landed": True, "error": "Odin timeout"}
    air = SimpleNamespace(armed=True, on_ground=False, autopilot_mode="LAND")
    owner.ctrl.snapshot.return_value = air

    def wait(predicate, timeout, label):
        if label == "保护降落确认":
            air.armed = False
            assert not predicate()
            air.on_ground = True
            assert predicate()

    owner.wait = wait
    owner.ctrl.stop.side_effect = lambda: setattr(air, "on_ground", False)
    landed = owner.close()
    assert landed and not air.on_ground
    summary = owner._complete_delivery(landed, "Odin timeout")
    owner.media.finish.assert_called_once_with(landed=True, error="Odin timeout")
    owner.ctrl.request_land.assert_not_called()
    assert summary["terminal"] == "0D"


@pytest.mark.parametrize("initial", [None, "Odin timeout"])
def test_worker_tail_failure_preserves_first_error_and_archive_order(tmp_path, monkeypatch, initial):
    rec = _rec(tmp_path)
    rec.manifest["experiment"].update(strategy="line", fault=None, metrics=[])
    rec.close = Mock()
    obs, graph, operation = Mock(), Mock(processes={}), Mock()
    obs.feed.threads, obs.feed.error, obs.feed.odom = [True], None, None
    graph.logs = tmp_path / "private-logs"
    ros, executor = Mock(), Mock()
    ros.ok.return_value = True
    ordering = []
    operation.execute.side_effect = RuntimeError(initial) if initial else None
    operation.close.return_value = True
    operation.media = None
    obs.feed.close.side_effect = lambda: setattr(obs.feed, "error", "exposure flush")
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
    monkeypatch.setattr(mission, "check_namespace", Mock())
    monkeypatch.setattr(mission, "_check_layout", Mock())
    monkeypatch.setattr(mission, "write_configs", Mock())
    monkeypatch.setattr(mission, "Recorder", Mock(return_value=rec))
    monkeypatch.setattr(mission, "Mission", Mock(return_value=operation))
    monkeypatch.setattr(mission, "Stack", Mock(return_value=graph))
    monkeypatch.setattr("visual_simulation.experiment.load_experiment", lambda cfg: cfg)
    monkeypatch.setattr("visual_simulation.line.collect.append_line", lambda *_: ordering.append("line"))
    monkeypatch.setattr("cv2.setNumThreads", Mock())
    assert mission.run({"ardupilot": "unused", "experiment": rec.manifest["experiment"]}) == 1
    assert os.environ["ROS_LOG_DIR"] == str(graph.logs)
    assert ordering == ["stopped", "ros_done", "archived", "end_live", "line"]
    if initial:
        assert initial in (graph.logs / "exception.log").read_text()
    rec.close.assert_called_once_with("failed", error=initial or "exposure flush")
