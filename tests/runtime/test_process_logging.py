"""受管进程输出分类、日志保存及退出清理回归。"""

from __future__ import annotations

import sys
from unittest.mock import Mock

import pytest

from ground_station_core import process_manager
from ground_station_core.event_log import EventLog, LogLevel
from ground_station_core.process_manager import ProcessSupervisor


@pytest.mark.integration
def test_process_output_is_teed_to_file_and_structured_log() -> None:
    """外部进程输出应实时进入统一日志，并保留其显式 WARN 标记。"""
    events = EventLog()
    supervisor = ProcessSupervisor(events)
    process = supervisor.start(
        "pytest_log_probe",
        [
            sys.executable,
            "-u",
            "-c",
            "print('[WARN] source warning'); print('plain information')",
        ],
    )
    process.process.wait(timeout=3.0)
    assert process.output_thread is not None
    process.output_thread.join(timeout=2.0)
    report = supervisor.terminate_all()

    output_events = [
        event for event in events.snapshot() if event.source == process.name
    ]
    assert any(
        event.level is LogLevel.WARN and "source warning" in event.message
        for event in output_events
    )
    assert any(
        event.level is LogLevel.INFO and "plain information" in event.message
        for event in output_events
    )
    assert "plain information" in process.log_path.read_text(encoding="utf-8")
    assert report.success


@pytest.mark.integration
def test_disk_failure_does_not_block_child_or_drop_later_output(monkeypatch) -> None:
    """首行落盘失败后继续排空超过管道容量的输出，保留无换行尾行。"""
    supervisor = ProcessSupervisor()
    # 等待注入故障后再输出；按实际管道容量制造背压。
    code = (
        "import fcntl, sys\n"
        "sys.stdin.readline()\n"
        "chunk = 'x' * fcntl.fcntl(1, fcntl.F_GETPIPE_SZ)\n"
        "print('first')\n"
        "for _ in range(4): print(chunk)\n"
        "print('[ERROR] last', end='')\n"
    )
    record = supervisor.start("disk_failure", [sys.executable, "-u", "-c", code], keep_stdin_open=True)
    write = Mock(side_effect=OSError("disk full"))
    try:
        monkeypatch.setattr(record.log_stream, "write", write)
        record.process.stdin.write("go\n")
        record.process.stdin.flush()
        assert record.process.wait(timeout=3.0) == 0
    finally:
        supervisor.terminate(record.name)

    events = supervisor.event_log.snapshot()
    warnings = [event for event in events if event.level == LogLevel.WARN]
    assert len(warnings) == 1 and "disk full" in warnings[0].message
    assert str(record.log_path) in warnings[0].message
    write.assert_called_once_with("first\n")
    assert any(event.message == "first" for event in events)
    assert sum(event.message.startswith("xxx") for event in events) == 4
    assert any(event.level == LogLevel.ERROR and event.message == "[ERROR] last" for event in events)
    assert not record.output_thread.is_alive()


@pytest.mark.integration
def test_invalid_utf8_preserves_surrounding_output_and_warns_once() -> None:
    """坏字节替换后两路日志内容一致，合法替换字符本身不报错。"""
    supervisor = ProcessSupervisor()
    payload = "正常�\n".encode() + b"bad\xff\nmore\xfe\n[ERROR] tail"
    code = f"import sys; sys.stdout.buffer.write({payload!r})"
    record = supervisor.start("bad_bytes", [sys.executable, "-c", code])
    try:
        assert record.process.wait(timeout=3.0) == 0
    finally:
        supervisor.terminate(record.name)

    events = [e for e in supervisor.event_log.snapshot() if e.source == record.name]
    warnings = [e for e in events if e.level == LogLevel.WARN]
    assert len(warnings) == 1 and "UTF-8" in warnings[0].message
    messages = [e.message for e in events]
    assert messages.index("正常�") < messages.index(warnings[0].message)
    assert [e.message for e in events if e.level != LogLevel.WARN][-4:] == [
        "正常�", "bad�", "more�", "[ERROR] tail",
    ]
    assert events[-1].level == LogLevel.ERROR
    assert record.log_path.read_text(encoding="utf-8").endswith(payload.decode(errors="replace"))


@pytest.mark.integration
def test_inaccessible_log_directory_keeps_live_events(monkeypatch, tmp_path) -> None:
    """创建日志目录失败时只停用本次文件记录，原有文件与实时日志不受影响。"""
    blocked = tmp_path / "occupied"
    blocked.write_text("keep")
    monkeypatch.setattr(process_manager, "LOG_DIRECTORY", blocked)
    supervisor = ProcessSupervisor()
    record = supervisor.start("no_log", [sys.executable, "-c", "print('still live')"])
    try:
        assert record.process.wait(timeout=3.0) == 0
    finally:
        supervisor.terminate(record.name)
    events = supervisor.event_log.snapshot()
    assert any(e.level == LogLevel.WARN and str(record.log_path) in e.message for e in events)
    assert any(e.message == "still live" for e in events)
    assert blocked.read_text() == "keep"


def test_sitl_mavros_startup_noise_is_demoted_to_debug() -> None:
    """生产源名的 SITL/MAVROS 刷屏降级，显式告警仍保持高可见度。"""
    classify = ProcessSupervisor._explicit_output_level
    embedding = (
        "Embedding file default_params/quadplane.parm:"
        "Tools/autotest/default_params/quadplane.parm"
    )
    assert classify(embedding, "sitl") is LogLevel.DEBUG
    assert classify(embedding, "mavros") is LogLevel.DEBUG
    # EnvironmentInitializer 的真实受管进程名是 mavros_sim，不能只测别名。
    assert (
        classify(
            "[INFO] [1723000000.1] [mavros_node]: Starting mavros_node container",
            "mavros_sim",
        )
        is LogLevel.DEBUG
    )
    assert classify("[WARN] link down", "mavros_sim") is LogLevel.WARN
    assert classify("[ERROR] fcu crashed", "sitl") is LogLevel.ERROR
    # 非 chatty 源的普通输出仍为 INFO。
    assert classify("mission accepted", "operator") is LogLevel.INFO
