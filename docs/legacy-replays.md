<!-- 只读检查与临时回放，全部端点和媒体均为替身。 -->
# 第二轮离线回放

对应[核验表](legacy-audit-evidence.md)。在开发机仓库根目录执行。沿用已有 `.venv`、ROS Jazzy、前一轮已构建的本地工作区及 [tests/run.sh](../tests/run.sh)。以下命令用 Bubblewrap 隔离网络和设备。仓库只读，短日志和临时脚本只在进程私有内存文件系统里，退出时释放。缺工具、工作区未构建或隔离失败时停止该次实验。不要去掉隔离去对接现场设备。

## 现有回归

先预览，再按本轮范围定向运行。这个批次验证现有期望，不包含下面的异常输入。`--tests` 不自动跑 CTest。复测涉及机载代码时先按[测试指南](../tests/README.md)重建相应包。

```bash
bash tests/run.sh --files ground_station_core/ros_controller.py \
  ground_station_core/route_tag_upload.py --list
bash tests/run.sh --files tests/impact.py tests/build_native.sh --list
```

```bash
bwrap --die-with-parent --unshare-net --ro-bind / / --dev /dev \
  --tmpfs /dev/shm --tmpfs /tmp --setenv HOME /tmp --setenv ROS_LOG_DIR /tmp/ros \
  --setenv PYTHONDONTWRITEBYTECODE 1 --setenv GROUND_STATION_UI legacy \
  -- bash -e <<'CHECKS'
bash tests/run.sh --tests \
  tests/flight/test_ros_controller.py \
  tests/waypoints/test_waypoint_transport.py \
  tests/waypoints/test_waypoint_io.py \
  tests/runtime/test_ground_startup.py::test_legacy_window_keeps_original_editor_and_connection_gates \
  tests/waypoints/test_waypoints_gui.py::test_legacy_waypoint_preview_button_publishes_snapshot_and_tracks_later_edits \
  'tests/waypoints/test_waypoints_gui.py::test_tag_search_is_one_shot_and_displays_motion[True]' \
  tests/runtime/test_environment_communication.py \
  tests/upstream/test_ground_media_projection.py -- -p no:cacheprovider
bash tests/run.sh --tests \
  tests/correction/test_correction_node_state.py::test_route_upload_waits_for_real_cache_and_live_status \
  tests/correction/test_shared_camera.py \
  tests/video/test_media_store.py::test_serial_inspections_upload_finalize_and_download_their_single_08_video \
  tests/test_selection.py tests/test_build_native.py -- -p no:cacheprovider
CHECKS
```

从仓库根单独运行 `ctest --test-dir build/onboard_control --output-on-failure --no-tests=error` 验证现有原生套件。

## 读取隔离节点的实际输出

这段实验复用仓库中的 pytest 夹具和单次发布延迟注入。不会打开硬件。把打印行与 [F1–F4](legacy-audit-evidence.md#机载控制与状态证据) 比对。`passed` 只表示成功采集了输出，不能对错误输出放行。固化回归时按评审后的正确行为增加断言。

```bash
bwrap --die-with-parent --unshare-net --ro-bind / / --dev /dev \
  --tmpfs /dev/shm --tmpfs /tmp --setenv HOME /tmp --setenv ROS_LOG_DIR /tmp/ros \
  --setenv PYTHONDONTWRITEBYTECODE 1 -- bash -e <<'EXPERIMENT'
cat >/tmp/legacy_probe.py <<'PY'
"""Capture observable outputs from fictitious ROS endpoints only."""
import pytest
from guided_interfaces.msg import ControlStatus
from mavros_msgs.srv import SetMode
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tests.support.avoidance_node import avoidance_node
from tests.support.navigation_node import navigation_node, navigation_process_settings
from tests.flight.test_publish_isolation import publish_delay_library


def test_map_takeover(navigation_node):
    h = navigation_node
    h.map_ready()
    h.state.armed = True
    h.until(lambda: h.status[-1].armed)
    assert h.execute_navigation().accepted
    h.spin(.18)
    h.tf_enabled = False
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_FAILSAFE_HOLD)
    h.state.mode = "LOITER"
    h.until(lambda: h.status[-1].autopilot_mode == "LOITER")
    h.spin(1.)
    print("F1", h.mode_calls, h.status[-1].failsafe_reason)


def test_incomplete_status(navigation_node):
    h = navigation_node
    h.localized = False
    h.nav_enabled = True
    h.until(lambda: h.status[-1].navigation_frame == "map" and not h.status[-1].navigation_ready)
    h.nav_enabled = False
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = h.node.create_publisher(String, "/odin1/navigation_status", qos)
    h.until(lambda: pub.get_subscription_count() > 0)
    pub.publish(String(data='{"mode":"odom","session_id":"changed","map_path":""}'))
    h.spin(.5)
    print("F2", h.status[-1].navigation_frame, h.status[-1].navigation_ready)


@pytest.mark.parametrize("change", ["mode", "disarm"])
def test_interruption(avoidance_node, change):
    h = avoidance_node
    assert h.execute(strategy=0).accepted
    h.until(lambda: h.status[-1].control_mode == ControlStatus.MODE_WAYPOINT)
    h.spin(.2)
    ticket = h.status[-1].active_command_sequence
    if change == "mode":
        h.state.mode = "LOITER"
    else:
        h.state.armed = False
    h.spin(1.2)
    print("F3", change, h.status[-1].waypoint_count,
          [(r.command, r.final) for r in h.results if r.sequence == ticket])


@pytest.mark.parametrize("ms", [450, 2300])
def test_status_stall(ms, publish_delay_library, tmp_path, monkeypatch, request):
    trigger = tmp_path / "trigger"
    monkeypatch.setenv("LD_PRELOAD", str(publish_delay_library))
    monkeypatch.setenv("ONBOARD_TEST_TRIGGER", str(trigger))
    monkeypatch.setenv("ONBOARD_TEST_TOPIC", "/avoidance_executor_double_onboard/status")
    monkeypatch.setenv("ONBOARD_TEST_DELAY_MS", str(ms))
    h = request.getfixturevalue("avoidance_node")
    calls = []

    def record(req, res):
        calls.append(req.custom_mode)
        res.mode_sent = True
        return res

    h.node.create_service(SetMode, h.mavros + "/set_mode", record)
    assert h.execute(strategy=0).accepted
    h.until(lambda: h.status[-1].controller_active)
    trigger.touch()
    h.until(lambda: trigger.with_suffix(".entered").exists())
    before = len(h.attitudes)
    h.until(lambda: trigger.with_suffix(".returned").exists())
    count = len(h.attitudes) - before
    h.spin(.65)
    print("F4", ms, count, calls, h.status[-1].failsafe_reason)
PY
bash tests/run.sh --tests /tmp/legacy_probe.py -- -c pytest.ini -s -p no:cacheprovider
EXPERIMENT
```

基线预期能观察到 F1 请求 LAND，F2 切到 odom 且可用，F3 两种场景均没有终态，F4 短延迟无 LAND、长延迟有 LAND。姿态消息数量会随调度波动。这个简版省略了 F4 的旁路计时，正式验收须保留旁路及真实断流对照。

## 旧窗口的 22 个共用动作测试

只在本次测试进程中替换工厂，环境、ROS、上位机使用原用例的替身。此处用明确的 legacy 构造器，因为环境选择并不会改变共享夹具已导入的类。未来应把这个选择收回正式测试夹具。

```bash
bwrap --die-with-parent --unshare-net --ro-bind / / --dev /dev \
  --tmpfs /dev/shm --tmpfs /tmp --setenv HOME /tmp --setenv ROS_LOG_DIR /tmp/ros \
  --setenv GROUND_STATION_UI legacy --setenv QT_QPA_PLATFORM offscreen \
  -- bash -e <<'CHECK'
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
.venv/bin/python -B - <<'PY'
from functools import partial
from pathlib import Path
import pytest
import tests.support.qt as qt
from ground_station_core.qt_ui.legacy.main_window import GroundStationWindow

qt.GroundStationWindow = partial(GroundStationWindow, startup_preferences_path=Path("/tmp/startup.json"))
feedback = "tests/upstream/test_inspection_feedback.py::test_"
window = "tests/upstream/test_upstream_gui.py::test_"
countdown = "tests/upstream/test_upstream_countdown.py::test_"
raise SystemExit(pytest.main([
    "-q", "-p", "no:cacheprovider",
    feedback + "interrupted_cycle_reports_once",
    feedback + "replacement_and_concurrent_route_do_not_steal_identity",
    window + "land_button_and_upstream_land_bypass_pending_and_workflow_locks",
    window + "inspection_standby_locks_takeoff_until_sequence_really_completes",
    window + "upstream_command_06_reuses_normal_land_path",
    window + "simulation_emergency_land_releases_standby_outside_hangar",
    window + "low_power_and_abnormal_states_drive_return_and_recovery_sequences",
    window + "disconnected_upstream_disables_low_power_and_abnormal_auto_return",
    window + "connected_hardware_only_reports_low_power_and_abnormal_states",
    countdown + "emergency_land_preempts_countdown_without_resuming_old_land",
    countdown + "land_countdown_does_not_advance_an_old_inspection_result",
]))
PY
CHECK
```

## 旧窗口确认和结果队列

G3 用确认回调插入坐标变化，只检查本地入队的任务。G7 使用独立窗口，让一次成功终态刚好被 512 条后续进度挤出增量队列。客户端从未调用 `start`。这两个实验各仅模拟一次交错，不推断现场触发频率。

```bash
bwrap --die-with-parent --unshare-net --ro-bind / / --dev /dev \
  --tmpfs /dev/shm --tmpfs /tmp --setenv HOME /tmp --setenv ROS_LOG_DIR /tmp/ros \
  --setenv GROUND_STATION_UI legacy --setenv QT_QPA_PLATFORM offscreen \
  -- bash -e <<'CHECK'
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
.venv/bin/python -B - <<'PY'
from dataclasses import replace
from functools import partial
from pathlib import Path
import tests.support.qt as qt
from ground_station_core.qt_ui.legacy.main_window import GroundStationWindow
from ground_station_core.ros_controller import GroundStationRosController
from ground_station_core.waypoint_io import Waypoint

qt.GroundStationWindow = partial(GroundStationWindow, startup_preferences_path=Path("/tmp/prefs.json"))
for case in ("G3", "G7"):
    window, ros = qt._window(qt._operational_snapshot(armed=True))
    try:
        window._timer.stop()
        window._environment_active = True
        window._connection_mode = "hardware"
        client = GroundStationRosController(source_id="qt-test")
        client.snapshot = ros.snapshot
        ros.request_waypoints = client.request_waypoints
        ros.results_after = client.results_after
        points = (Waypoint(1., 2., 1.15, 0.),)
        window.waypoints.replace_waypoints(points, "sample")
        window._refresh()
        assert window._availability.waypoint_send

        def confirm(title, text, **options):
            if case == "G3":
                print(text.splitlines()[0])
                ros.current_snapshot = replace(ros.current_snapshot,
                                               navigation_frame="map", navigation_map="other")
            return True

        window._confirm_action = confirm
        ticket = window._send_waypoints(points)
        if case == "G3":
            print(case, "queued frame", None if client._command_queue.empty()
                  else client._command_queue.get_nowait().argument["coordinate_frame"])
        else:
            assert ticket is not None
            client._emit_result(ticket, "waypoints", True, "done", True, 1, 1)
            for i in range(512):
                client._emit_result(100 + i, "motion", True, "update", False)
            window._refresh()
            window._refresh()
            print(case, "terminal", client.wait_for_result(ticket, 0).final,
                  "cursor", window._last_result_sequence, "running", window._waypoint_running)
    finally:
        qt._close_window(window)
PY
CHECK
```

基线 G3 显示 odom 后入队 map。G7 能查得终态，但游标已到 513，运行标记仍为真。后续修复应分别验证重新确认或拒绝旧意图、恢复当前票据的终态。

## 两个无需节点的反例

M1 直接构造三个已有会话，所有进程都是 Mock。K6 复用未订阅设备的原生接收器。前者观察错误波及范围，后者比较匹配器报告的时间差和已知位置偏差。只输出观测，不把错误数值作为成功判据。

```bash
bwrap --die-with-parent --unshare-net --ro-bind / / --dev /dev \
  --tmpfs /dev/shm --tmpfs /tmp --setenv HOME /tmp --setenv ROS_LOG_DIR /tmp/ros \
  -- bash -e <<'CHECK'
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
.venv/bin/python -B - <<'PY'
from threading import RLock
from unittest.mock import Mock
from video_service.ground_media import GroundMedia
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message, serialize_message
from tests.correction.test_correction_native import raw, capture

media = GroundMedia.__new__(GroundMedia)
media.lock, media.store, media._save_sessions = RLock(), Mock(), Mock()
media.sessions, media._deliveries, media._jobs, media._ended = {}, {}, {}, set()
processes = []
for aircraft, name in [("uav002", "old"), ("uav002", "new"), ("uav003", "other")]:
    record = dict(aircraft_id=aircraft, session_id=name, source_id="onboard-flight",
                  mission_sequence=0, state="waiting")
    media._deliveries[media._delivery_key(record)] = record
    if name != "old":
        process = Mock()
        process.poll.return_value = None
        processes.append(process)
        media.sessions[aircraft] = dict(session_id=name, relay=process)
media.fail_delivery(dict(media._deliveries["uav002/old"], error="injected"))
print("M1", {k: v["state"] for k, v in media._deliveries.items()},
      [p.terminate.call_count for p in processes])

for shift in (0, 1, 6):
    receiver = capture()
    for i in range(401):
        t = 100_000_000_000 + i * 2_500_000
        truth = .3 * i * .0025
        odom = raw(t + shift * 1_000_000_000, truth)
        receiver.add(serialize_message(odom), t, 10. + i * .0025)
        if i < 399:
            continue
        result = receiver.match(t)
        if result is None:
            print("K6", shift, i + 1, "no match")
            continue
        data, delta, source = result
        x = deserialize_message(data, Odometry).pose.pose.position.x
        print("K6", shift, i + 1, source, delta, "ms", round(x - truth, 5), "m")
PY
CHECK
```

基线 M1 会打印三条注入失败日志、三条 failed 及两个 1。修复后重点检查另外两轮不受影响。K6 偏移 1 s 的第 401 帧会同时打印 0 ms 和 −0.3 m。该结果仅说明在此人工偏移下，匹配差值不足以单独证明位置正确。
