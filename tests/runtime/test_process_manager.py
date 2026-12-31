"""仅按所属启动记录终止受管进程，并验证启动壳的优雅退出。"""

import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path
from unittest.mock import Mock

import pytest

from ground_station_core import process_manager
from ground_station_core.config import PROJECT_ROOT
from ground_station_core.event_log import LogLevel
from ground_station_core.process_manager import ManagedProcess, ProcessSupervisor


def test_cleanup_without_records_never_looks_for_host_processes(monkeypatch):
    """没有启动记录时不检查宿主进程表，即使外部有同名进程。"""
    monkeypatch.setattr(process_manager, "Path", Mock(side_effect=AssertionError))
    supervisor = ProcessSupervisor()
    supervisor.terminate("absent")
    assert supervisor.terminate_all().success


def test_group_and_detached_child_recheck_ownership_before_signals(tmp_path, monkeypatch):
    """组号复用和后代 PID 复用都不能把信号发给新进程。所有 /proc 和信号均为替身。"""
    proc = tmp_path / "proc"

    def member(pid, owner, birth=41):
        path = proc / str(pid)
        path.mkdir(parents=True, exist_ok=True)
        (path / "stat").write_text(f"{pid} (helper) S 1 {pid} " + "0 " * 16 + f"{birth}\n")
        (path / "environ").write_text(f"ROS2_ARDUPILOT_SUPERVISOR={owner}\0")
        return path

    member(12001, "other")
    leader = member(12002, "mine")
    thread = leader / "task/12022"
    thread.mkdir(parents=True)
    (thread / "children").write_text("12003")
    member(12003, "mine")

    def local_path(path):
        path = Path(path)
        return proc / path.relative_to("/proc") if path.is_relative_to("/proc") else path

    def replace_member(pid, _signum):
        member(pid, "other", birth=42)

    monkeypatch.setattr(process_manager, "Path", local_path)
    killpg, kill = Mock(side_effect=replace_member), Mock(side_effect=replace_member)
    monkeypatch.setattr(process_manager.os, "killpg", killpg)
    monkeypatch.setattr(process_manager.os, "kill", kill)
    monkeypatch.setattr(process_manager.os, "getpgid", lambda pid: pid)
    supervisor = ProcessSupervisor()
    for pid, name, code in [(12001, "old", 0), (12002, "current", None)]:
        process = Mock(pid=pid, stdout=None)
        process.poll.return_value = code
        supervisor._managed[name] = ManagedProcess(name, process, (), tmp_path / name, None, pid, "mine")
    report = supervisor.terminate_all()
    assert report.success
    killpg.assert_called_once_with(12002, signal.SIGINT)
    kill.assert_called_once_with(12003, signal.SIGINT)


@pytest.mark.parametrize("failure", ["wait", "log"])
def test_incomplete_managed_shutdown_is_reported_and_can_be_retried(tmp_path, monkeypatch, failure):
    supervisor = ProcessSupervisor()
    monkeypatch.setattr(supervisor, "_terminate_managed", Mock())
    process, reader = Mock(pid=100), Mock()
    record = ManagedProcess("probe", process, (), tmp_path / "log", None, 100, "mine", reader)
    supervisor._managed[record.name] = record
    process.wait.side_effect = [subprocess.TimeoutExpired("probe", .1), 0] if failure == "wait" else None
    reader.is_alive.side_effect = [True, False] if failure == "log" else [False]
    report = supervisor.terminate_all()
    assert not report.success and not report.managed_stopped
    assert record.name in report.errors[0]
    assert supervisor.get(record.name) is record
    assert supervisor.event_log.snapshot()[-1].level is LogLevel.ERROR
    process.stdout.close.assert_not_called()
    assert supervisor.terminate_all().success
    process.stdout.close.assert_called_once()
    assert supervisor.get(record.name) is None


@pytest.mark.integration
def test_named_termination_stops_only_selected_process_and_descendants() -> None:
    """重开 RViz 时只回收对应启动器及其子进程，另一会话继续运行。"""
    supervisor = ProcessSupervisor()
    parent_code = (
        "import subprocess,sys,time\n"
        "subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'])\n"
        "time.sleep(60)\n"
    )
    preview = supervisor.start(
        "pytest_preview_probe",
        [sys.executable, "-c", parent_code],
    )
    retained = supervisor.start(
        "pytest_retained_probe", [sys.executable, "-c", "import time; time.sleep(60)"],
    )
    try:
        deadline = time.monotonic() + 2.0
        pids = {preview.process.pid}
        while time.monotonic() < deadline and len(pids) < 2:
            pids = supervisor._with_descendants({preview.process.pid})
            time.sleep(.01)
        assert len(pids) >= 2
        supervisor.terminate("pytest_preview_probe")
        assert preview.process.poll() is not None
        assert not any(supervisor._pid_birth(pid) for pid in pids)
        assert retained.running
        assert supervisor.get("pytest_preview_probe") is None
        assert supervisor.get("pytest_retained_probe") is retained
    finally:
        supervisor.terminate("pytest_preview_probe")
        supervisor.terminate("pytest_retained_probe")


@pytest.mark.integration
def test_managed_process_is_reaped_and_verified() -> None:
    """受管进程必须在 terminate_all 返回前被 wait 回收。"""
    supervisor = ProcessSupervisor()
    process = supervisor.start(
        "pytest_cleanup_probe",
        ["python3", "-c", "import time; time.sleep(60)"],
    )
    report = supervisor.terminate_all()

    assert process.process.poll() is not None
    assert report.success
    assert report.managed_stopped == 1


@pytest.mark.integration
def test_launcher_waits_for_gui_archive_without_starting_a_second_client(tmp_path):
    """用独立替身阻住归档。重复退出信号不得中断归档或再启动一个客户端。"""
    launcher = tmp_path / "scripts/ground/start_ground_station.sh"
    launcher.parent.mkdir(parents=True)
    shutil.copyfile(PROJECT_ROOT / "scripts/ground/start_ground_station.sh", launcher)
    helpers = tmp_path / "scripts/lib/runtime_common.bash"
    helpers.parent.mkdir()
    (tmp_path / "install").mkdir()
    (tmp_path / "install/setup.bash").touch()
    helpers.write_text("""
runtime_source_environment_file() { :; }
runtime_detect_ros_setup() { echo "${project_root}/install/setup.bash"; }
runtime_detect_python() { echo "$TEST_PYTHON"; }
runtime_source_setup() { :; }
""")
    (tmp_path / "ground_station.py").write_text("""
import signal, sys, time
from pathlib import Path
with Path('invocations').open('a') as out:
    print(sys.argv[1:], file=out)
if sys.argv[1:]:
    raise SystemExit(1)
signal.signal(signal.SIGTERM, lambda *_: Path('closing').touch())
Path('started').touch()
while not Path('release').exists():
    time.sleep(.01)
Path('archived').touch()
""")

    def await_marker(name):
        deadline = time.monotonic() + 5
        while not (tmp_path / name).exists():
            assert launcher_process.poll() is None and time.monotonic() < deadline
            time.sleep(.01)

    env = {"PATH": os.environ["PATH"], "TEST_PYTHON": sys.executable}
    launcher_process = subprocess.Popen(["bash", str(launcher)], cwd=tmp_path, env=env)
    try:
        await_marker("started")
        launcher_process.terminate()
        await_marker("closing")
        launcher_process.terminate()
        assert launcher_process.poll() is None
    finally:
        (tmp_path / "release").touch()
        launcher_process.wait(timeout=5)
    assert launcher_process.returncode == 143
    assert (tmp_path / "archived").exists()
    assert (tmp_path / "invocations").read_text().splitlines() == ["[]"]


@pytest.mark.integration
def test_parent_exit_cannot_leave_pipe_holding_detached_child_or_deadlock() -> None:
    """组长先退、后代另建 session 且持有 stdout 时，清理仍须有界完成。"""
    child_code = (
        "import signal,time; "
        "signal.signal(signal.SIGINT, signal.SIG_IGN); "
        "signal.signal(signal.SIGTERM, signal.SIG_IGN); "
        "time.sleep(60)"
    )
    parent_code = (
        "import signal,subprocess,sys,time; "
        f"subprocess.Popen([sys.executable, '-c', {child_code!r}], "
        "start_new_session=True); "
        "signal.signal(signal.SIGINT, lambda *_: sys.exit(0)); "
        "print('ready', flush=True); time.sleep(60)"
    )
    supervisor = ProcessSupervisor()
    process = supervisor.start(
        "pytest_detached_pipe_probe",
        [sys.executable, "-c", parent_code],
    )
    time.sleep(0.3)

    started = time.monotonic()
    report = supervisor.terminate_all()
    elapsed = time.monotonic() - started

    assert process.process.poll() is not None
    assert elapsed < 7.0
    assert report.success
