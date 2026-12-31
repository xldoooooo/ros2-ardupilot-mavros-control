"""验证增量选择不会漏掉跨模块边界，也不会收集独立模块。"""

import ast
from pathlib import Path
import re
import subprocess

import pytest

from tests import run


@pytest.mark.parametrize(
    ("path", "expected"),
    [
        ("visual_simulation/scene.py", {"visual_simulation"}),
        ("visual_simulation/station.py", {"visual_simulation", "ground-gui"}),
        ("visual_simulation/station_settings.py", {"visual_simulation", "ground-gui"}),
        ("visual_simulation/session.py", {"visual_simulation", "ground-gui"}),
        ("visual_simulation/sitl/station_packets.py", {"visual_simulation", "ground-gui"}),
        ("visual_simulation/build_sitl.sh", {"visual_simulation", "runtime"}),
        ("visual_simulation/install_sitl_profile.sh", {"visual_simulation", "runtime", "ground-gui"}),
        ("visual_simulation/sitl/versions.py", {"visual_simulation", "runtime", "ground-gui"}),
        ("visual_simulation/sitl/enter_namespace.sh", {"visual_simulation", "runtime", "ground-gui"}),
        ("visual_simulation/sitl/isolation.py", {"visual_simulation", "runtime", "ground-gui"}),
        ("visual_simulation/sitl/mission.py", {"visual_simulation"}),
        ("visual_simulation/sitl/calibration.py", {"visual_simulation", "calibration-reader"}),
        ("visual_simulation/scenes/broken.yaml", {"visual_simulation"}),
        ("visual_simulation/workbench/up.svg", {"visual_simulation"}),
        ("video_service/camera_app/controller.py", {"video"}),
        ("correction_service/correction_service/window.py", {"correction"}),
        ("src/correction_native/src/odometry.cpp", {"correction", "odometry-chain"}),
        ("src/correction_native/include/correction_native/uvc_capture.hpp", {"correction", "waypoints"}),
        ("correction_service/correction_service/config.py", {"correction", "waypoints"}),
        ("correction_service/correction_service/tag_dictionary.py", {"correction", "flight", "waypoints"}),
        ("tests/test_calibration_ownership.py", {"odometry-chain"}),
        ("line_follow/worker.py", {"waypoints", "flight", "visual_simulation", "shared-camera"}),
        ("line_follow/run.sh", {"waypoints", "flight", "visual_simulation", "shared-camera", "camera-entrypoints"}),
        ("video_service/deploy/start_downcam.sh", {"video", "shared-camera", "camera-entrypoints"}),
        ("src/onboard_control/src/line_execution.cpp", {"waypoints", "flight", "visual_simulation"}),
        ("src/onboard_control/src/line_worker_codec.hpp", {"waypoints", "flight", "visual_simulation"}),
        ("src/onboard_control/include/onboard_control/line_reference.hpp", {"waypoints", "flight", "visual_simulation"}),
        ("src/onboard_control/test/test_line_reference.cpp", {"waypoints"}),
        ("src/onboard_control/src/reference_generator.cpp", {"waypoints", "waypoint-methods"}),
        ("src/onboard_control/include/onboard_control/reference_generator.hpp", {"waypoints", "waypoint-methods"}),
        ("src/guided_sim/package.xml", {"waypoints", "runtime", "flight-protocol"}),
        ("tests/support/line_worker.py", {"flight"}),
        ("tests/support/stack_processes.py", {"runtime", "video", "correction"}),
        ("tests/support/publish_delay.py", {"flight"}),
        ("tests/support/correction_node.py", {"correction"}),
        ("src/correction_interfaces/msg/CorrectionStatus.msg", {"correction", "flight", "waypoints"}),
        ("ground_station_core/upstream/protocol.py", {"upstream"}),
        ("ground_station_core/upstream/inspection.py", {"upstream", "ground-gui"}),
        ("ground_station_core/upstream/sequence.py", {"upstream", "ground-gui"}),
        ("ground_station_core/upstream/admission.py", {"upstream", "ground-gui"}),
        ("ground_station_core/waypoint_io.py", {"waypoints", "upstream", "route-upload"}),
        ("ground_station_core/waypoint_submission.py", {"ground-gui", "waypoints", "route-upload"}),
        ("ground_station_core/waypoint_coordinates.py", {"ground-gui", "waypoints", "flight"}),
        ("examples/route-with-tags.csv", {"waypoints", "correction"}),
        ("tests/flight/sitl_avoidance_scenarios.py", {"flight", "visual_simulation"}),
        ("examples/waypoints-example.csv", {"waypoints"}),
        ("ground_station_core/route_tag_upload.py", {"waypoints", "flight", "correction"}),
        ("ground_station_core/qt_ui/waypoint_panel.py", {"waypoint-gui"}),
        ("ground_station_core/qt_ui/main_window.py", {"ground-gui"}),
        ("ground_station_core/qt_ui/simulation_session.py", {"ground-gui"}),
        ("ground_station_core/navigation_restart.py", {"ground-gui"}),
        ("ground_station_core/qt_ui/state.py", {"ground-gui"}),
        ("src/avoidance_bridge/src/avoidance_bridge.cpp", {"runtime", "flight", "waypoints"}),
        ("fpga_avoidance/workspace/src/fpga_uav_planner_ros2/setup.py", set()),
        ("src/onboard_control/src/fcu_reboot.cpp", {"flight"}),
        ("src/onboard_control/src/avoidance_execution.cpp", {"flight", "waypoints"}),
        ("src/onboard_control/include/onboard_control/avoidance_trajectory.hpp", {"flight", "waypoints"}),
        (
            "src/onboard_control/src/onboard_control_node.cpp",
            {"flight", "waypoints", "video", "odometry-chain"},
        ),
        (
            "src/onboard_control/include/onboard_control/onboard_control_node.hpp",
            {"flight", "waypoints", "video", "odometry-chain"},
        ),
        ("ground_station_core/qt_ui/window_chrome.py", {"gui"}),
        ("ground_station_core/qt_ui/cached_shadow.py", {"gui"}),
        ("tests/support/qt.py", {"gui"}),
        ("tests/impact.py", set()),
        ("tests/build_native.sh", set()),
        ("ground_station_core/qt_ui/log_history.py", {"ui"}),
        ("ground_station_core/startup.py", {"runtime"}),
        ("ground_station_core/ground_media_reader.py", {"upstream"}),
        ("ground_station_core/upstream/status_projector.py", {"upstream", "video"}),
        ("ground_station_core/upstream/mapping.py", {"upstream", "flight"}),
        ("drivers/odin/src/odin_ros_driver/include/fcu_odometry.h", {"runtime", "flight", "correction", "odometry-chain"}),
        ("scripts/onboard/switch_navigation_mode.sh", {"runtime", "flight", "waypoints"}),
        ("src/onboard_control/src/waypoint_calibration.cpp", {"flight", "waypoints", "odometry-chain"}),
        ("src/onboard_control/src/control_diagnostics.cpp", {"flight"}),
        ("tests/support/output_order.cpp", {"flight"}),
        ("src/onboard_control/src/fcu_maintenance.cpp", {"flight"}),
        ("src/onboard_control/include/onboard_control/command_identity.hpp", {"flight", "waypoints", "video"}),
        ("src/onboard_control/include/onboard_control/flight_output_queue.hpp",
         {"flight", "waypoints", "video", "odometry-chain"}),
        ("src/onboard_control/test/test_flight_output_queue.cpp", {"flight"}),
        ("src/onboard_control/include/onboard_control/message_intervals.hpp", {"flight"}),
        ("src/onboard_control/include/onboard_control/origin_confirmation.hpp", {"flight"}),
        ("src/onboard_control/include/onboard_control/thrust_parameters.hpp", {"flight"}),
        ("src/onboard_control/test/test_fcu_maintenance.cpp", {"flight"}),
        ("src/onboard_control/src/tracking_diagnostics.cpp", {"flight"}),
        ("scripts/diagnostics/analyze_hover.py", {"flight"}),
        ("scripts/diagnostics/runtime_plan.sh", {"runtime"}),
        ("scripts/diagnostics/runtime_sources.py", {"runtime"}),
        ("src/onboard_control/src/navigation_frame.cpp", {"flight", "waypoints", "odometry-chain"}),
        ("src/onboard_control/src/navigation_state.cpp", {"flight", "waypoints", "odometry-chain"}),
        ("src/onboard_control/include/onboard_control/navigation_state.hpp", {"flight", "waypoints", "odometry-chain"}),
        ("src/onboard_control/include/onboard_control/fcu_observations.hpp",
         {"flight", "waypoints", "video", "odometry-chain"}),
        ("src/onboard_control/include/onboard_control/local_measurements.hpp",
         {"flight", "waypoints", "odometry-chain"}),
        ("tests/video/test_camera_service.py", {"tests/video/test_camera_service.py"}),
        ("tests/video/camera_support.py", {"video"}),
        ("tests/video/test_camera_processes.py", {"tests/video/test_camera_processes.py"}),
        ("tests/test_camera_service.py", {"video"}),
        ("tests/test_ros_controller.py", {"flight", "waypoints"}),
        ("tests/support/tracking_profile.cpp", {"tests/flight/replay_tracking.py"}),
        ("tests/support/line_timeline.cpp", {"line-samples"}),
        ("README.md", set()),
        ("scripts/lib/runtime_common.bash", {"runtime", "flight", "video", "correction"}),
        ("scripts/onboard/components/start_link.sh", {"runtime", "flight", "video", "correction"}),
        ("scripts/ground/start_ground_station.sh", {"runtime"}),
        ("scripts/ground/start_ground_all.sh", {"runtime"}),
        ("scripts/onboard/reboot_fcu.sh", {"flight"}),
        ("project_configuration.py", set(run.GROUPS)),
        ("config/aircraft/uav001/control.yaml", {"flight", "waypoints"}),
        ("config/aircraft/uav002/video/camera.conf", {"video"}),
        ("config/aircraft/uav002/correction/tag_pose.csv", {"correction", "flight", "waypoints"}),
        ("config/aircraft/uav001/aircraft.yaml", {"configuration"}),
        ("config/aircraft.local.env.example", {"configuration"}),
        ("system/systemd/ros2-ardupilot-onboard.service", {"runtime", "video", "correction"}),
    ],
)
def test_independent_and_shared_boundaries(path: str, expected: set[str]) -> None:
    """独立功能只运行自身闭环，共享入口必须覆盖调用方。"""
    assert run.select_groups([path]) == (expected, [])


def test_selection_unions_groups_and_reports_unmapped_code() -> None:
    """未知新增代码不能当作无关文件静默忽略。"""
    assert run.select_groups(
        [
            "video_service/camera_service.py",
            "correction_service/correction_service/node.py",
            "new_module.py",
        ]
    ) == ({"video", "correction"}, ["new_module.py"])


@pytest.mark.parametrize("path", [
    "line_follow/camera.py", "line_follow/worker.py", "tests/support/line_geometry.py",
])
def test_line_changes_include_shared_camera_consumers(path):
    """逐个改动必须覆盖共享采集；只改样本时限于几何、视觉进程、采集和离线回放。"""
    groups, unknown = run.select_groups([path])
    assert not unknown
    targets = run.commands(groups, [])[0][4:]
    assert "tests/correction/test_shared_camera.py" in targets
    if path.startswith("tests/"):
        assert set(targets) == {
            "tests/flight/test_line_executor.py::test_synthetic_vision_proposal_round_trips_through_controller",
            "tests/waypoints/test_line_geometry.py",
            "tests/waypoints/test_line_worker.py",
            "tests/waypoints/test_line_timeline.py",
            "tests/correction/test_shared_camera.py",
            "tests/visual_simulation/test_line.py::test_replay_confirmed_geometry_and_source_link",
        }


@pytest.mark.parametrize("path,upload,media", [
    ("ground_station_core/ros_controller.py", True, False),
    ("ground_station_core/command_codec.py", True, False),
    ("ground_station_core/command_transport.py", True, False),
    ("ground_station_core/ros_connection.py", True, False),
    ("ground_station_core/ros_session.py", True, False),
    ("ground_station_core/vehicle_telemetry.py", True, False),
    ("ground_station_core/service_telemetry.py", True, False),
    ("ground_station_core/waypoint_preview.py", True, False),
    ("ground_station_core/command_results.py", True, False),
    ("ground_station_core/control_lease.py", True, False),
    ("ground_station_core/waypoint_io.py", True, False),
    ("ground_station_core/models.py", True, True),
    ("ground_station_core/event_log.py", False, True),
    ("src/guided_interfaces/msg/Waypoint.msg", True, False),
    ("src/guided_interfaces/srv/ExecuteWaypoints.srv", True, False),
])
def test_single_changes_add_only_direct_cross_module_cases(path, upload, media):
    """分别检查最终 pytest 参数，防止多个文件的并集掩盖漏选。"""
    groups, unknown = run.select_groups([path])
    assert not unknown
    targets = run.commands(groups, [])[0][4:]
    route_case = "tests/correction/test_correction_node_state.py::test_route_upload_waits_for_real_cache_and_live_status"
    media_case = "tests/video/test_media_store.py::test_serial_inspections_upload_finalize_and_download_their_single_08_video"
    assert (route_case in targets) == upload
    assert (media_case in targets) == media
    if path.endswith("/vehicle_telemetry.py"):
        assert "tests/ui/test_ui_gui.py::test_calibration_indicator_tracks_idle_warning_expiry_and_disconnect" in targets
    assert "tests/correction" not in targets
    if path.startswith("ground_station_core/"):
        assert "tests/video" not in targets


def test_tracked_product_sources_have_an_impact_rule() -> None:
    """用实际产品源码清单发现新增漏项，而非只复述已知规则。"""
    paths = subprocess.check_output(["git", "ls-files", "-z"], cwd=run.ROOT).decode().split("\0")
    product = [path for path in paths
               if (Path(path).suffix in {".py", ".sh", ".bash", ".cpp", ".hpp", ".h", ".msg", ".srv"}
                   or path.startswith("config/"))
               and not path.startswith(("agent/", "dev/", ".agents/"))]
    assert run.select_groups(product)[1] == []


def test_each_control_test_change_selects_its_registered_native_target():
    """按 CMake 的实际源文件归属核对原生组，含一个目标内的多个业务模块。"""
    cmake = (run.ROOT / "src/onboard_control/CMakeLists.txt").read_text()
    targets = re.findall(r"ament_add_gtest\((\w+)\s+([^)]+)\)", cmake)
    assert targets
    for target, files in targets:
        for source in files.split():
            if not source.startswith("test/"):
                continue
            selected, unknown = run.select_groups(["src/onboard_control/" + source])
            assert not unknown
            command, = [cmd for cmd in run.commands(selected, []) if cmd[0] == "ctest"]
            assert re.fullmatch(command[-1], target), (source, target, command)


def test_partial_cpp_registration_cannot_pass_as_complete(monkeypatch) -> None:
    """旧构建只注册部分所选套件时，禁止直接执行并报告成功。"""
    calls = []

    def inventory(command, **kwargs):
        """模拟仅有 DOB 的旧 CTest 构建清单。"""
        calls.append(command)
        return subprocess.CompletedProcess(command, 0, '{"tests":[{"name":"test_dob_controller"}]}', "")

    monkeypatch.setattr(run.subprocess, "run", inventory)
    assert run.execute(["ctest", "--test-dir", "build/onboard_control", "-R",
                        "^(test_dob_controller|test_navigation_frame)$"]) == 1
    assert len(calls) == 1


def test_plan_collects_only_selected_directories_and_cpp_suites() -> None:
    """选择发生在 pytest 收集前；包级/C++ 回归也跟随所属功能。"""
    video = run.commands({"video"}, ["-x"])
    assert len(video) == 1
    assert video[0][4:] == ["tests/video", "-x"]
    correction = run.commands({"correction"}, [])
    assert correction[0][4:] == ["tests/correction", "correction_service/test"]
    waypoint = run.commands({"waypoints"}, [])
    assert "test_navigation_frame" in waypoint[1][-1]
    assert len(waypoint) == 5
    assert "src/avoidance_bridge/test/test_backend_selection_ros.py" in waypoint[-1]
    assert "AVOIDANCE_COORD_MODE=identity" in waypoint[2]
    assert "AVOIDANCE_COORD_MODE=extnav" in waypoint[3]
    unit = run.commands({"waypoints"}, [], "unit")
    assert len(unit) == 2
    assert unit[0][-2:] == ["-m", "not integration"]
    integration = run.commands({"flight"}, [], "integration")
    assert len(integration) == 1
    assert integration[0][-2:] == ["-m", "integration"]
    assert "test_reference_generator" in waypoint[1][-1]
    assert "test_waypoint_arrival_tracker" in waypoint[1][-1]
    assert "test_avoidance_trajectory" in waypoint[1][-1]
    assert "test_line_reference" in waypoint[1][-1]
    assert "test_calibration_state" in waypoint[1][-1]
    assert "test_dob_controller" not in waypoint[1][-1]


def test_gui_changes_cover_callers_without_native_or_media_pipeline_regression() -> None:
    """共享窗口变更覆盖起飞/恢复/倒计时及独立窗口，但不附带算法和推流套件。"""
    groups, unknown = run.select_groups(["ground_station_core/qt_ui/cached_shadow.py"])
    assert not unknown
    plan = run.commands(groups, [])
    assert len(plan) == 1
    paths = plan[0][4:]
    assert "tests/runtime/test_ground_startup.py" in paths
    assert "tests/flight/test_takeoff_voltage.py" in paths
    assert "tests/upstream/test_upstream_countdown.py" in paths
    assert "tests/correction/test_correction_panel.py" in paths
    assert any(path.startswith("tests/video/test_camera_service.py::") for path in paths)
    assert "tests/flight" not in paths
    assert "tests/video/test_public_stream.py" not in paths
    mixed = run.commands(groups | {"video"}, [])[0][4:]
    assert "tests/video" in mixed
    assert not any(path.startswith("tests/video/") for path in mixed)
    assert run.commands(set(run.GROUPS) | set(run.CHECKS), []) == run.commands(set(run.GROUPS), [])
    changes = ["ground_station_core/qt_ui/waypoint_panel.py",
               "tests/waypoints/test_waypoints_gui.py"]
    selected, unknown = run.select_groups(changes)
    assert not unknown
    assert len(run.commands(selected, [])) == 1
    assert "tests/waypoints" not in run.commands(selected, [])[0]


@pytest.mark.parametrize("source", ["qt_ui/main_window", "waypoint_confirmation", "waypoint_preflight",
                                    "connection_workflow"])
def test_station_window_selects_shared_actions(source):
    """主窗必须实际执行巡检中断、重发和倒计时抢占。"""
    groups, unknown = run.select_groups([f"ground_station_core/{source}.py"])
    assert not unknown
    targets = run.commands(groups, [])[0][4:]
    assert {
        "tests/runtime/test_connection_workflow.py",
        "tests/runtime/test_station_workflow.py",
        "tests/visual_simulation/test_session_contract.py",
        "tests/visual_simulation/test_station_submission.py",
        "tests/visual_simulation/test_station_settings.py",
        "tests/visual_simulation/test_original_station.py",
        "tests/visual_simulation/test_station_captures.py",
        "tests/upstream/test_session_mode.py",
        "tests/upstream/test_isolated_projection.py",
        "tests/waypoints/test_waypoint_submission.py",
        "tests/upstream/test_inspection_feedback.py",
        "tests/upstream/test_sequence.py",
        "tests/upstream/test_task_lifecycle.py",
        "tests/waypoints/test_confirmation_policy.py",
        "tests/flight/test_waypoint_preflight.py",
        "tests/upstream/test_route_adapter.py",
        "tests/upstream/test_upstream_gui.py",
        "tests/upstream/test_upstream_countdown.py",
    } <= set(targets)


def test_changed_test_file_stays_targeted_but_shared_fixture_selects_consumers() -> None:
    """修改用例只执行自身，组内共享夹具和已删除用例仍验证所属闭环。"""
    target = "tests/waypoints/test_waypoints_gui.py"
    selected, unknown = run.select_groups([target])
    assert not unknown and run.commands(selected, [])[0][4:] == [target]
    assert run.select_groups(["tests/video/conftest.py"]) == ({"video"}, [])
    assert run.select_groups(["tests/waypoints/test_deleted_case.py"]) == ({"waypoints"}, [])


@pytest.mark.parametrize("flag", ["--tests", "--files"])
def test_explicit_replay_runs_once_alongside_its_group(tmp_path, monkeypatch, flag):
    """目录和回放同时命中时，两类结果可区分且回放失败令总命令失败。"""
    replay = "tests/runtime/replay_example.py"
    (tmp_path / "tests/runtime").mkdir(parents=True)
    (tmp_path / replay).touch()
    monkeypatch.setattr(run, "ROOT", tmp_path)
    companion = "tests/runtime" if flag == "--tests" else "tests/runtime/conftest.py"
    monkeypatch.setattr(run.sys, "argv", ["run.py", flag, companion, replay, "--", "-x"])
    calls = []

    def execute(command):
        calls.append(command[4:])
        return int(replay in command)

    monkeypatch.setattr(run, "execute", execute)
    assert run.main() == 1
    assert calls == [["tests/runtime", "-x"], [replay, "-x"]]
    assert run.commands({"runtime"}, [])[0][4:] == ["tests/runtime"]


def test_changed_replays_honor_module_integration_mark_in_unit_plan(tmp_path, monkeypatch):
    """变更计划不为纯集成回放启动空批次，点名及普通回放仍由 pytest 判定。"""
    monkeypatch.setattr(run, "ROOT", tmp_path)
    marked = "tests/flight/replay_probe.py"
    ordinary = "tests/flight/replay_units.py"
    (tmp_path / marked).parent.mkdir(parents=True)
    (tmp_path / marked).write_text("import pytest\npytestmark = pytest.mark.integration\n")
    (tmp_path / ordinary).write_text("import pytest\n@pytest.mark.integration\ndef test_io(): pass\n"
                                     "def test_unit(): pass\n")
    plans = run.commands({"flight", marked}, [], "unit")
    assert [cmd[4] for cmd in plans if cmd[0] == run.sys.executable] == ["tests/flight"]
    assert run.commands({marked, ordinary}, [], "unit")[0][4:] == [ordinary, "-m", "not integration"]
    assert run.commands({marked}, [], "integration")[0][4:] == [marked, "-m", "integration"]
    assert run.commands({marked}, [])[0][4:] == [marked]
    assert run.python_commands([marked], [], "unit")[0][4:] == [marked, "-m", "not integration"]


def test_specialized_checks_reference_existing_files_and_cases() -> None:
    """实际解析专项目标，防止文件迁移或函数更名后专项失效。"""
    valid = set(run.GROUPS) | set(run.CHECKS)
    assert all(set(targets) <= valid for targets in run.RULES.values())
    for targets in run.CHECKS.values():
        for target in targets:
            path, *names = target.split("::")
            file = run.ROOT / path
            assert file.exists(), target
            if names:
                functions = {node.name for node in ast.parse(file.read_text()).body
                             if isinstance(node, (ast.FunctionDef, ast.ClassDef))}
                assert names[0] in functions, target


@pytest.mark.parametrize("changed, expected", [
    ("tests/impact.py", "tests/test_selection.py"),
    ("tests/build_native.sh", "tests/test_build_native.py"),
    ("tests/architecture_audit.py", "tests/test_architecture_audit.py"),
    ("tests/test_architecture_audit.py", "tests/test_architecture_audit.py"),
    ("tests/test_architecture_boundaries.py", "tests/test_architecture_boundaries.py"),
])
def test_metadata_and_build_entry_changes_run_their_own_checks(monkeypatch, capsys, changed, expected):
    """维护映射/构建入口不触发产品全量，预览仍说明命中原因。"""
    calls = []
    monkeypatch.setattr(run, "execute", lambda command: calls.append(command) or 0)
    monkeypatch.setattr(run.sys, "argv", ["run.py", "--files", changed,
                                        "--", "-k", "product_case"])
    assert run.main() == 0
    assert len(calls) == 1 and calls[0][4:] == [expected]
    assert f"{changed} -> {changed}" in capsys.readouterr().out


def test_core_change_runs_dependency_checks_once_without_product_filters(monkeypatch):
    calls = []
    monkeypatch.setattr(run, "execute", lambda command: calls.append(command[4:]) or 0)
    monkeypatch.setattr(run.sys, "argv", ["run.py", "--files", "ground_station_core/command_codec.py",
                                        "src/onboard_control/include/onboard_control/line_run.hpp",
                                        "--", "-k", "product_case"])
    assert run.main() == 0
    assert calls[0] == ["tests/test_architecture_boundaries.py"]
    assert sum("tests/test_architecture_boundaries.py" in call for call in calls) == 1
    assert any("product_case" in call for call in calls[1:])


def test_explicit_python_target_uses_runner_environment_without_implicit_suites(monkeypatch):
    """定向测试保留 pytest 选项，不附带整个业务目录或 C++。"""
    target = "tests/waypoints/test_waypoint_panel.py"
    calls = []
    monkeypatch.setattr(run, "execute", lambda command: calls.append(command) or 0)
    monkeypatch.setattr(run.sys, "argv", ["run.py", "--tests", target, "--", "-x"])
    assert run.main() == 0
    assert len(calls) == 1 and calls[0][4:] == [target, "-x"]


def test_git_selection_includes_commits_index_worktree_and_renames(
    tmp_path: Path, monkeypatch
) -> None:
    """真实临时 Git 仓库覆盖暂存、未暂存、删除、重命名和未跟踪。"""

    def git(*args: str) -> str:
        return subprocess.check_output(["git", *args], cwd=tmp_path, text=True).strip()

    git("init", "-q")
    git("config", "user.name", "Test")
    git("config", "user.email", "test@example.invalid")
    for name in (
        "staged.py",
        "worktree.py",
        "deleted.py",
        "old name.py",
        "committed.py",
    ):
        (tmp_path / name).write_text("original\n")
    git("add", ".")
    git("commit", "-qm", "base")
    base = git("rev-parse", "HEAD")
    (tmp_path / "committed.py").write_text("committed\n")
    git("commit", "-qam", "change")
    (tmp_path / "staged.py").write_text("staged\n")
    git("add", "staged.py")
    (tmp_path / "worktree.py").write_text("worktree\n")
    (tmp_path / "deleted.py").unlink()
    git("mv", "old name.py", "new name.py")
    (tmp_path / "untracked.py").write_text("untracked\n")
    monkeypatch.setattr(run, "ROOT", tmp_path)
    expected = {
        "staged.py",
        "worktree.py",
        "deleted.py",
        "old name.py",
        "new name.py",
        "untracked.py",
    }
    assert set(run.changed_paths("HEAD")) == expected
    assert set(run.changed_paths(base)) == expected | {"committed.py"}


def test_runner_preserves_failure_and_list_does_not_execute(monkeypatch) -> None:
    """不能把子进程失败报告为通过，预览必须没有执行副作用。"""
    calls = []

    def fail(command, **kwargs):
        calls.append(command)
        return subprocess.CompletedProcess(command, 1)

    monkeypatch.setattr(run.subprocess, "run", fail)
    monkeypatch.setattr(run.sys, "argv", ["run.py", "--group", "video", "--list"])
    assert run.main() == 0
    assert not calls
    monkeypatch.setattr(run.sys, "argv", ["run.py", "--group", "video"])
    assert run.main() == 1
    assert len(calls) == 1


@pytest.mark.parametrize("path", [
    "tests/support/odometry_chain.py", "tests/support/extnav.py",
    "tests/support/avoidance_node.py", "tests/support/calibration_node.py",
    "src/correction_native/src/odometry.cpp", "src/correction_native/include/correction_native/odometry.hpp",
    "correction_service/extnav_patch/src/extnav_to_vision_pose.cpp", "src/correction_native/src/bindings.cpp",
    "src/onboard_control/src/waypoint_calibration.cpp", "drivers/odin/src/odin_ros_driver/include/fcu_odometry.h",
])
def test_odometry_changes_include_cross_process_consumer(path):
    """单独改任一观测端须回放四端，独立驱动构建仍需显式选择。"""
    groups, unknown = run.select_groups([path])
    assert not unknown
    targets = [arg for command in run.commands(groups, []) for arg in command]
    assert targets.count("tests/test_odometry_chain.py") == 1
    assert "tests/flight/replay_odin.py" not in targets


@pytest.mark.parametrize("groups", [
    {"flight", "correction"}, {"flight", "odometry-chain"}, set(run.GROUPS),
])
def test_automatic_cross_process_check_cannot_create_an_empty_pytest_batch(groups):
    """层级和 -k 过滤应在原来的 Python 批次内生效，避免空选集返回 5。"""
    for level in ("unit", "all", "integration"):
        plan = run.commands(groups, ["-k", "one_case"], level)
        python = [command for command in plan if command[1:3] == ["-m", "pytest"]]
        assert len(python) == 1
        if level == "unit":
            assert not any("odometry_chain" in path for path in python[0])
            assert "tests/test_calibration_ownership.py" not in python[0]


def test_odometry_replay_needs_both_groups_or_an_explicit_consumer():
    """保留各端独立验证，跨端组合和全量套件不得漏收或重复收集。"""
    for groups, count in [
        ({"flight"}, 0), ({"correction"}, 0), ({"flight", "correction"}, 1),
        ({"flight", "odometry-chain"}, 1), (set(run.GROUPS), 1),
    ]:
        targets = [arg for command in run.commands(groups, []) for arg in command]
        assert targets.count("tests/test_odometry_chain.py") == count
        assert targets.count("tests/test_calibration_ownership.py") == count
