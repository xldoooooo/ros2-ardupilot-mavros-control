"""单轮任务与命令状态仅使用值对象；无需启动窗口、ROS 或后台服务。"""

import subprocess
import sys
from dataclasses import FrozenInstanceError
from pathlib import Path

import pytest

from ground_station_core.models import CommandResult
from ground_station_core.upstream.sequence import CommandState, StationTask


def test_domain_imports_without_a_window_or_middleware():
    """在干净解释器中检查，避开其他测试已加载的 Qt/ROS 模块。"""
    subprocess.run([sys.executable, "-B", "-c", """
import sys
from ground_station_core.upstream.sequence import StationTask
StationTask()
assert not set(sys.modules).intersection({
    "PySide6", "rclpy", "ground_station_core.qt_ui", "ground_station_core.ros_controller",
})
"""], cwd=Path(__file__).resolve().parents[2], check=True)


def test_waypoint_ticket_changes_only_after_queue_and_terminal_projection():
    task = StationTask()
    task.queued("waypoints")
    task.bind_waypoints(1)
    task.queued("waypoints")
    before_binding = task.commands
    task.bind_waypoints(2)
    assert before_binding == CommandState(frozenset({"waypoints"}), True, 1)
    with pytest.raises(FrozenInstanceError):
        before_binding.waypoint_ticket = 7
    assert not task.receive(CommandResult(1, 1, "waypoints", False, "旧任务"))
    assert not task.interrupt_waypoints(1)
    assert task.receive(CommandResult(3, 2, "waypoints", True, "推进", final=False))
    assert task.commands == CommandState(frozenset({"waypoints"}), True, 2, 3)
    assert task.receive(CommandResult(2, 2, "waypoints", True, "完成"))
    assert task.commands == CommandState(frozenset(), True, 2, 3)
    assert task.finish_waypoints(2)
    assert task.commands == CommandState(last_result_sequence=3)


def test_interrupt_releases_matching_waypoints_and_session_reset_retains_cursor():
    task = StationTask()
    task.queued("navigation_mode")
    task.queued("waypoints")
    task.bind_waypoints(5)
    assert task.interrupt_waypoints(5)
    assert not task.receive(CommandResult(7, 5, "waypoints", False, "迟到"))
    assert task.commands == CommandState(frozenset({"navigation_mode"}), last_result_sequence=7)
    task.queued("waypoints")
    task.bind_waypoints(6)
    task.reset_commands()
    assert task.commands == CommandState(last_result_sequence=7)
