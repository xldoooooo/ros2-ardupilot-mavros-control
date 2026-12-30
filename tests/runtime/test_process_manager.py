"""外部进程分组清理与安全匹配规则测试。"""

import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path
from unittest.mock import Mock

import pytest

from ground_station_core.config import PROJECT_ROOT
from ground_station_core.process_manager import ManagedProcess, ProcessSupervisor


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
        assert not any(supervisor._pid_alive(pid) for pid in pids)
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
    assert report.remaining == ()


def test_process_matcher_uses_argv_tokens_not_shell_text() -> None:
    """诊断文本和其他项目的 ros2 命令不能被当成本项目残留。"""
    assert not ProcessSupervisor._is_related_argv(
        ["/bin/bash", "-c", "echo mavros_node rviz2 sim_vehicle.py"]
    )
    assert ProcessSupervisor._is_related_argv(
        ["python3", "/project/install/guided_sim/lib/guided_sim/avoidance_preview.py"]
    )
    assert ProcessSupervisor._is_related_argv(
        ["python3", "/project/install/guided_sim/lib/guided_sim/simulation_obstacles.py"]
    )
    assert not ProcessSupervisor._is_related_argv(
        ["/opt/ros/jazzy/bin/ros2", "launch", "mavros", "apm.launch"]
    )
    assert ProcessSupervisor._is_related_argv(
        [
            "/opt/ros/jazzy/bin/ros2",
            "run",
            "mavros",
            "mavros_node",
            "-p",
            "fcu_url:=tcp://127.0.0.1:5762",
        ]
    )
    assert ProcessSupervisor._is_related_argv(
        [
            "/home/nvidia/scq/projects/ardupilot/build/sitl/bin/arducopter",
            "--defaults",
            "/tmp/tmp-project-sitl",
            "--sim-address=127.0.0.1",
            "-I0",
        ]
    )
    assert not ProcessSupervisor._is_related_argv(
        ["/opt/ros/jazzy/bin/ros2", "launch", "nav2_bringup", "navigation_launch.py"]
    )
    assert not ProcessSupervisor._is_related_argv(
        ["/opt/ros/jazzy/lib/mavros/mavros_node", "--ros-args"]
    )
    assert ProcessSupervisor._is_related_argv(
        [
            "/opt/ros/jazzy/lib/mavros/mavros_node",
            "--ros-args",
            "-p",
            "fcu_url:=tcp://127.0.0.1:5762",
        ]
    )


@pytest.mark.parametrize("argv", [
    ["editor", "/project/install/onboard_control/lib/onboard_control/onboard_control_node"],
    ["vim", "/project/pose_to_tf.py"],
    ["python3", "inspect.py", "/project/avoidance_preview.py"],
    ["bash", "-c", "echo", "ros2", "run", "onboard_control", "onboard_control_node"],
    ["code", "ros2", "launch", "guided_sim", "avoidance_demo.launch.py"],
])
def test_diagnostic_arguments_are_not_executables(argv):
    """文件参数和诊断文本不得变成停机目标。"""
    assert not ProcessSupervisor._is_related_argv(argv)


def test_sweep_requires_a_matching_supervisor_or_launcher(tmp_path, monkeypatch):
    """域、目录、节点乃至项目标记相同，也不能跨启动实例回收。"""
    from ground_station_core import process_manager

    root = process_manager.PROJECT_ROOT
    other = tmp_path / "other"
    other.mkdir()
    proc = tmp_path / "proc"
    monkeypatch.setenv("ROS2_ARDUPILOT_LAUNCH_ID", "this-launch")
    for pid, cwd, args, extra in (
        (12001, root, ["onboard_control_node"], ""),
        (12002, other, ["onboard_control_node"], ""),
        (12003, root, [str(other / "install/onboard_control/lib/onboard_control/onboard_control_node")], ""),
        (12004, root, ["onboard_control_node"], f"ONBOARD_WORKSPACE={root}"),
        (12005, root, ["onboard_control_node"], f"ROS2_ARDUPILOT_STACK=ground:{other}"),
        (12006, root, ["onboard_control_node"],
         f"ROS2_ARDUPILOT_STACK=ground:{root}\0ROS2_ARDUPILOT_SUPERVISOR=12345"),
        (12007, other, ["sim_vehicle.py", "--param", "GUID_OPTIONS=8"],
         f"ROS2_ARDUPILOT_STACK=ground:{root}\0ROS2_ARDUPILOT_SUPERVISOR=54321"),
        (12008, other, ["onboard_control_node"],
         f"ROS2_ARDUPILOT_STACK=ground:{root}\0ROS2_ARDUPILOT_SUPERVISOR={os.getpid()}"),
        (12009, root, ["onboard_control_node"],
         f"ROS2_ARDUPILOT_STACK=ground:{root}\0ROS2_ARDUPILOT_SUPERVISOR=54321"),
        (12010, root, ["onboard_control_node"],
         f"ROS2_ARDUPILOT_STACK=ground:{root}\0ROS2_ARDUPILOT_SUPERVISOR=54321"),
        (12011, root, ["onboard_control_node"],
         f"ROS2_ARDUPILOT_STACK=ground:{root}\0ROS2_ARDUPILOT_SUPERVISOR=54321"),
    ):
        entry = proc / str(pid)
        entry.mkdir(parents=True)
        (entry / "cmdline").write_text("\0".join(args) + "\0")
        launch = "other-launch" if pid == 12010 else "this-launch"
        marker = "" if pid == 12011 else f"ROS2_ARDUPILOT_LAUNCH_ID={launch}\0"
        (entry / "environ").write_text(f"ROS_DOMAIN_ID=231\0{extra}\0{marker}")
        (entry / "cwd").symlink_to(cwd)
        (entry / "status").write_text(f"PPid:\t{os.getpid()}\n")
        (entry / "stat").write_text(f"{pid} (test) S 1 {pid} " + "0 " * 16 + "42\n")
    for owner in (12345, os.getpid()):
        (proc / str(owner)).mkdir()
        (proc / str(owner) / "stat").write_text(f"{owner} (owner) S 1 " + "0 " * 17 + "41\n")
    signalled = []

    def fake_kill(pid, signum):
        """Record only synthetic exits without calling the kernel."""
        signalled.append(pid)
        if pid == 12009 and signum == signal.SIGTERM:
            # Simulate an unrelated process starting on the same PID between signals.
            (proc / str(pid) / "cmdline").write_text("editor\0")
            (proc / str(pid) / "stat").write_text(f"{pid} (test) S 1 " + "0 " * 17 + "43\n")
            return
        (proc / str(pid) / "cmdline").unlink()
        (proc / str(pid) / "stat").unlink()

    def local_path(path):
        """Redirect proc lookups to the test tree while retaining normal path handling."""
        path = Path(path)
        return proc / path.relative_to("/proc") if path.is_relative_to("/proc") else path

    monkeypatch.setattr(process_manager, "Path", local_path)
    monkeypatch.setattr(process_manager.os, "kill", fake_kill)
    monkeypatch.setattr(process_manager.os, "killpg", lambda pgid, _: pytest.fail(f"误停复用进程组 {pgid}"))
    # 已被 wait 的旧组长 PID 被未受管的 12001 复用。
    old = Mock(pid=12001, stdin=None, stdout=None)
    old.poll.return_value = 0
    supervisor = ProcessSupervisor()
    supervisor._managed["old"] = ManagedProcess("old", old, (), tmp_path / "old.log", None, old.pid)
    report = supervisor.terminate_all()
    assert sorted(signalled) == [12007, 12008, 12009]
    assert report.success and report.stale_stopped == (12007, 12008, 12009)


@pytest.mark.integration
def test_unmanaged_ros_process_in_same_domain_survives_cleanup() -> None:
    """与共享工作区内其他测试同名的进程绝不能被 GUI 或启动壳误杀。"""
    process = subprocess.Popen(
        ["onboard_control_node", "60"],
        executable="/bin/sleep",  # 直接 exec，避免扫描发生在 bash 改写 argv 之前。
        env={"ROS_DOMAIN_ID": "231"},
        start_new_session=True,
    )
    try:
        report = ProcessSupervisor().terminate_all()
        assert process.poll() is None
        assert process.pid not in report.stale_stopped
        assert report.success
    finally:
        if process.poll() is None:
            process.kill()
            process.wait(timeout=3.0)


@pytest.mark.integration
def test_launcher_waits_for_gui_archive_before_owned_recovery(tmp_path):
    """用独立替身阻住归档。重复退出信号不得中断归档或提前发起兜底清理。"""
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
import os, signal, sys, time
from pathlib import Path
launch = os.environ['ROS2_ARDUPILOT_LAUNCH_ID']
if '--cleanup-local-processes' in sys.argv:
    assert Path('archived').read_text() == launch
    Path('recovered').write_text(launch)
else:
    signal.signal(signal.SIGTERM, lambda *_: Path('closing').touch())
    Path('started').write_text(launch)
    while not Path('release').exists():
        time.sleep(.01)
    Path('archived').write_text(launch)
""")

    def await_marker(name):
        deadline = time.monotonic() + 5
        while not (tmp_path / name).exists():
            assert launcher_process.poll() is None and time.monotonic() < deadline
            time.sleep(.01)

    env = {"PATH": os.environ["PATH"], "TEST_PYTHON": sys.executable, "ROS2_ARDUPILOT_LAUNCH_ID": "previous"}
    launcher_process = subprocess.Popen(["bash", str(launcher)], cwd=tmp_path, env=env)
    try:
        await_marker("started")
        launcher_process.terminate()
        await_marker("closing")
        launcher_process.terminate()
        assert not (tmp_path / "recovered").exists()
    finally:
        (tmp_path / "release").touch()
        launcher_process.wait(timeout=5)
    assert launcher_process.returncode == 143
    launch = (tmp_path / "started").read_text()
    assert launch and launch != "previous"
    assert (tmp_path / "recovered").read_text() == launch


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
    assert report.remaining == ()
