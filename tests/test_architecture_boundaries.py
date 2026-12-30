"""保护核心状态和依赖方向。只读源码，运行期导入、别名和事件顺序另做回放。"""

from graphlib import TopologicalSorter
from pathlib import Path

import pytest

from tests.architecture_audit import NODE_HEADER, audit, sources


@pytest.fixture(scope="module")
def report():
    _, files = sources(None)
    return audit(files)


def test_core_modules_have_no_import_or_include_cycle(report):
    """显式依赖包含局部导入和类型注解，包初始化另用全新解释器检查。"""
    TopologicalSorter(report["dependencies"]).prepare()


def test_adapters_cannot_write_other_objects_private_state(report):
    scopes = report["classes"] | report["functions"]
    assert not {key: info["private_writes"] for key, info in scopes.items() if info["private_writes"]}


def test_state_is_changed_through_the_owner(report):
    """不能由调用方重写作业阶段、票据、子进程、相机路径等嵌套属性。"""
    for key in (
        "ground_station_core/ros_controller.py:GroundStationRosController",
        "ground_station_core/upstream/sequence.py:StationTask",
        "correction_service/correction_service/node.py:CorrectionServiceNode",
        "video_service/camera_app/controller.py:CameraController",
        "video_service/onboard_video_node.py:OnboardVideoNode",
        "video_service/ground_media.py:GroundMedia",
    ):
        assert not report["classes"][key]["nested_writes"], key


@pytest.mark.parametrize("folder, modules", [
    ("trajectory_validation", ("limits", "profile", "tracking")),
    ("ground_station_core", (
        "command_codec", "command_results", "command_transport", "connection_workflow", "control_lease",
        "free_flight",
        "flight_checks", "navigation_restart", "service_telemetry", "vehicle_telemetry", "waypoint_confirmation",
        "waypoint_coordinates", "waypoint_preflight", "waypoint_submission",
    )),
    ("ground_station_core/upstream", ("admission", "inspection", "sequence")),
    ("correction_service/correction_service", (
        "application", "calibration_job", "calibration_session", "calibration_window",
        "candidate", "projection", "sampling",
    )),
    ("video_service", ("archive_jobs", "recording_session", "remote_publication",
                       "stream_processes", "upload_index", "video_delivery")),
    ("video_service/camera_app", ("capture_commands", "capture_processes", "capture_state")),
])
def test_domain_cannot_reach_node_window_or_service(report, folder, modules):
    """沿直接依赖继续追查，不能通过公共工具间接导入调用者。"""
    forbidden = (
        "PySide6", "PyQt6", "rclpy", "ground_station_core.qt_ui", "ground_station_core.ros_controller",
        "ground_station_core.upstream.service", "correction_service.node",
        "video_service.camera_app.controller", "video_service.ground_media", "video_service.onboard_media",
    )
    pending = [f"{folder}/{name}.py" for name in modules]
    seen = set()
    while pending:
        path = pending.pop()
        if path in seen:
            continue
        seen.add(path)
        for symbol in report["imports"][path]:
            assert not any(symbol == name or symbol.startswith(name + ".") for name in forbidden), (path, symbol)
        pending.extend(report["dependencies"][path])


def test_control_headers_do_not_depend_on_the_ros_node(report):
    for path, includes in report["cpp"]["includes"].items():
        if path.endswith(".hpp") and path != NODE_HEADER:
            assert not {name for name in includes if name.startswith("rclcpp/")
                        or Path(name).name == "onboard_control_node.hpp"}, path
