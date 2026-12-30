"""correction_service 2.0 的目标采样、窗口 CAS、clear、session 与应用对账测试。"""

from __future__ import annotations

import math
import time
from dataclasses import FrozenInstanceError, replace
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
import pytest
from rclpy.serialization import serialize_message
from correction_service.application import ApplicationAttempt, AttemptSnapshot
from correction_service.calibration_job import JobLifecycle, JobPhase
from correction_service.calibration_window import CalibrationWindow
from correction_service.estimator import QualitySnapshot
from correction_service.journal import JobJournal
from correction_service.sampling import SamplingRun
from correction_service.window import (
    CalibrationKeyframe,
    RegistrationResult,
    WindowCandidate,
)

from tests.support.correction_node import correction_node

# These cases create real ROS contexts and subscriptions.
pytestmark = pytest.mark.integration

# 当前源码根目录用于定位仓库内的航线样例。
PROJECT_ROOT = Path(__file__).resolve().parents[2]


def _expire_lease(node: Any) -> None:
    """只推进租约时钟，保留 ROS 状态和当前工作线程的实际时钟。"""
    deadline = node._session.snapshot().deadline
    with pytest.MonkeyPatch.context() as patch:
        clock = SimpleNamespace(monotonic=lambda: deadline + 1.)
        patch.setattr("correction_service.calibration_session.time", clock)
        node._publish_status()


def _seed_window(node: Any, **changes) -> None:
    """仅用于构造指定初态，生产窗口没有任意覆写各字段的接口。"""
    node._window = CalibrationWindow(replace(node._window.snapshot(), **changes))


def _keyframe(job_id: str = "sample-job") -> CalibrationKeyframe:
    """构造一个已通过停留段质量门的首个 keyframe。"""
    return CalibrationKeyframe(
        tag_id=0,
        world_x_m=0.0,
        world_y_m=0.0,
        odin_x_m=-0.1,
        odin_y_m=0.2,
        capture_start_ns=1_000_000_000,
        capture_end_ns=3_500_000_000,
        created_monotonic=time.monotonic(),
        created_ros_ns=3_500_000_000,
        samples_accepted=30,
        samples_rejected=2,
        independent_blocks=10,
        position_std_m=0.004,
        effective_sigma_m=0.012,
        reprojection_error_px=0.4,
        odom_match_error_ms=3.0,
        max_sync_motion_error_m=0.001,
        correction_tilt_rad=math.radians(1.0),
        single_tag_yaw_rad=math.radians(0.2),
        odom_time_source="header",
        odin_session_id="odin-a",
        config_fingerprint="placeholder",
        source_job_id=job_id,
    )


def _candidate(node: Any, *, saved: bool = False) -> WindowCandidate:
    """构造与节点当前实例/session/revision 相符的冻结粗候选。"""
    keyframe = replace(_keyframe(), config_fingerprint=node.config.config_fingerprint)
    registration = RegistrationResult(
        valid=True,
        reason="coarse",
        x_m=0.1,
        y_m=-0.2,
        yaw_rad=math.radians(0.2),
        rms_m=0.0,
        max_residual_m=0.0,
        model_yaw_std_rad=math.radians(0.1),
        residuals_m=(0.0,),
    )
    return WindowCandidate(
        keyframes=(keyframe,),
        x_m=0.1,
        y_m=-0.2,
        yaw_rad=math.radians(0.2),
        stage="rough_single_tag",
        odin_session_id="odin-a",
        config_fingerprint=node.config.config_fingerprint,
        source_job_id="sample-job",
        application_job_id="sample-job-apply",
        base_window_revision=node._window.snapshot().revision,
        expected_extnav_revision=node._extnav.revision,
        created_monotonic=time.monotonic(),
        created_ros_ns=3_500_000_000,
        valid=True,
        quality_reason="coarse",
        position_std_m=0.012,
        yaw_std_rad=math.radians(0.1),
        correction_tilt_rad=math.radians(1.0),
        reprojection_error_px=0.4,
        odom_match_error_ms=3.0,
        odom_time_source="header",
        registration=registration,
        can_apply=True,
        apply_reason="test",
        saved=saved,
        saved_window_revision=node._window.snapshot().revision if saved else 0,
        application_state="not_requested" if saved else "pending",
    )


def test_idle_capture_subscriptions_are_created_and_released_on_demand(correction_node):
    """默认 idle 不订相机或 raw；任务订阅在采集结束后实际销毁。"""
    node = correction_node
    capture_topics = {node.config.topics["raw_odometry"], node.config.topics["camera_image"]}
    assert capture_topics.isdisjoint(subscription.topic_name for subscription in node.subscriptions)
    node.virtual_camera = True
    node._start_odometry_capture()
    node._start_image_capture()
    assert node._synchronizer.running
    assert node.config.topics["camera_image"] in {subscription.topic_name for subscription in node.subscriptions}
    assert node._stop_image_capture()
    assert node._stop_odometry_capture()
    assert not node._synchronizer.running
    assert capture_topics.isdisjoint(subscription.topic_name for subscription in node.subscriptions)


def test_watch_is_read_only_and_releases_virtual_images_on_timeout(correction_node):
    """实际 ROS 端点验证旧帧、ID、续租、无任务及无新帧自动释放。"""
    import cv2
    from correction_interfaces.msg import TagObservation, TagWatch
    from correction_service.tag_watch import LATEST
    from rclpy.executors import SingleThreadedExecutor
    from sensor_msgs.msg import CompressedImage

    node = correction_node
    node.virtual_camera = True
    topic = node.config.topics["camera_image"] + "/compressed"
    images = node.create_publisher(CompressedImage, topic, LATEST)
    commands = node.create_publisher(TagWatch, "/correction_service/tag_watch", LATEST)
    reports = []
    node.create_subscription(TagObservation, "/correction_service/tag_observation", lambda msg: reports.append(msg), LATEST)
    executor = SingleThreadedExecutor(context=node.context)
    executor.add_node(node)
    aruco = cv2.aruco
    draw = getattr(aruco, "generateImageMarker", None) or aruco.drawMarker
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
    image = np.full((node.config.camera.height, node.config.camera.width), 236, np.uint8)
    image[300:500, 800:1000] = draw(dictionary, 0, 200)
    frame = CompressedImage(format="jpeg", data=cv2.imencode(".jpg", image)[1].tobytes())

    try:
        for token, tag in (("a", 0), ("b", 1)):
            request = TagWatch(token=token, tag_id=tag)
            start = time.time_ns()
            deadline = time.monotonic() + 4.
            while time.monotonic() < deadline:
                commands.publish(request)
                frame.header.stamp = node.get_clock().now().to_msg()
                images.publish(frame)
                executor.spin_once(timeout_sec=.01)
                if reports and reports[-1].token == token:
                    break
                time.sleep(.01)
            assert reports and reports[-1].token == token
            last = reports[-1]
            assert not last.error and last.tag_id == tag and last.visible == (tag == 0)
            assert start <= last.header.stamp.sec * 10**9 + last.header.stamp.nanosec <= time.time_ns()
        deadline = time.monotonic() + 3.
        while images.get_subscription_count() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.05)
        assert not images.get_subscription_count()
        assert not node._synchronizer.running and not node._job and not node._window.snapshot().keyframes
        assert not node._session.snapshot().source_id and not node._window.snapshot().revision
    finally:
        executor.shutdown()


def _job(
    node: Any, tmp_path: Path, candidate: WindowCandidate, *,
    retrying_unknown: bool = False, increment_window_on_apply: bool = True,
):
    """构造无需启动相机即可测试提交路径的内部 job。"""
    from correction_service.node import _Job, _JobIO

    from correction_interfaces.msg import CorrectionStatus

    lifecycle = JobLifecycle()
    lifecycle.capture_closed(True)
    return _Job(
        job_id="sample-job",
        service_instance_id=node._service_instance_id,
        source_id="test",
        operation=CorrectionStatus.OPERATION_FIRST,
        expected_tag_id=0,
        window_size=5,
        apply_requested=False,
        odin_session_id="odin-a",
        base_revision=node._extnav.revision,
        base_window_revision=node._window.snapshot().revision,
        started_monotonic=time.monotonic(),
        started_ros_ns=1,
        sampling=SamplingRun(0, node.config.quality, node.config.keyframe),
        io=_JobIO(JobJournal(tmp_path, "node-state")),
        application=ApplicationAttempt(AttemptSnapshot(
            candidate=candidate, retrying_unknown=retrying_unknown,
            increment_window_on_apply=increment_window_on_apply,
        )),
        lifecycle=lifecycle,
    )


def _retire(job):
    """仅模拟任务已结束，线程是否退出、结果是否发布由用例各自控制。"""
    if job.lifecycle.active:
        job.lifecycle.finish(now=time.monotonic(), success=False, message="测试任务结束")


def _seed_samples(job, *, accepted: int, rejected: int):
    """在无图像的候选测试中通过实际计数事件构造采样事实。"""
    for _ in range(accepted):
        job.lifecycle.accepted_sample()
    for _ in range(rejected):
        job.lifecycle.rejected_sample("未见目标")


@pytest.mark.parametrize("exit_path", ["save", "stop", "fault", "cleanup", "late_stop"])
def test_sampling_release_and_publication_order(correction_node, tmp_path, monkeypatch, exit_path):
    """用冻结候选和替身相机驱动真实工作线程入口，核对取消、故障和发布顺序。"""
    from correction_interfaces.msg import CorrectionStatus

    node = correction_node
    job = node._job = _job(node, tmp_path, _candidate(node))
    events, statuses, results = [], [], []
    node._status_pub = SimpleNamespace(publish=statuses.append)
    node._result_pub = SimpleNamespace(publish=results.append)
    job.io.journal.write = lambda event, **fields: events.append(event)

    def sample(current, _camera):
        assert current is job
        node._reject_sample(job, "未见目标")
        node._publish_status()
        with node._lock:
            if exit_path == "stop":
                node._request_job_stop_locked("取消采样")
            if exit_path == "fault":
                node._fail_job_locked(job, "首个故障")
                node._fail_job_locked(job, "后续故障")
        node._raise_if_stopping(job)

    def close_camera():
        events.append("close")
        node._publish_status()
        if exit_path == "late_stop":
            with node._lock:
                node._request_job_stop_locked("释放期间取消")
        if exit_path == "cleanup":
            raise RuntimeError("不能关闭")

    camera = SimpleNamespace(latest=lambda: object(), close=close_camera)
    monkeypatch.setattr(node, "_await_fresh_odometry", lambda _: None)
    monkeypatch.setattr(node, "camera_factory", lambda *_, **__: camera)
    monkeypatch.setattr(node, "_sample_until_candidate", sample)
    monkeypatch.setattr(node, "_stop_image_capture", lambda: events.append("image") or True)
    monkeypatch.setattr(node, "_stop_odometry_capture", lambda: events.append("odom") or True)
    node._run_sampling_job(job)

    saved = exit_path == "save"
    assert events == [
        "camera_ready", "sample_rejected", *(["stop_requested"] if exit_path == "stop" else []),
        "close", *(["stop_requested"] if exit_path == "late_stop" else []), "image", "odom",
        *(["window_committed"] if saved else []), "job_finished",
    ]
    sampling, stopping, terminal = statuses
    result, = results
    assert sampling.state == CorrectionStatus.STATE_SAMPLING and sampling.active
    assert (sampling.frames_received, sampling.samples_rejected, sampling.message) == (1, 1, "未见目标")
    assert stopping.state == CorrectionStatus.STATE_STOPPING and stopping.active
    assert not terminal.active and terminal.state == (
        CorrectionStatus.STATE_SUCCEEDED if saved else CorrectionStatus.STATE_FAILED
    )
    assert terminal.window_saved == result.window_saved == result.success == saved
    assert terminal.resources_released == result.resources_released == (exit_path != "cleanup")
    assert result.outcome == {
        "save": "saved_unapplied", "stop": "stopped_before_commit", "late_stop": "stopped_before_commit",
        "fault": "failed", "cleanup": "failed",
    }[exit_path]
    if exit_path == "fault":
        assert terminal.last_error == result.message == "首个故障"
    if exit_path == "cleanup":
        assert not terminal.service_available and "不能关闭" in result.message


def test_job_status_view_is_independent_of_worker_and_pending_stop(correction_node, tmp_path):
    """保留一份收敛时的事实；后续停止与释放都不能改变原投影。"""
    from correction_interfaces.msg import CorrectionStatus
    from correction_service.projection import fill_job_status

    node = correction_node
    job = node._job = replace(_job(node, tmp_path, _candidate(node)), lifecycle=JobLifecycle())
    with pytest.raises(FrozenInstanceError):
        job.source_id = "replaced"
    with node._lock:
        job.lifecycle.camera_ready()
        job.lifecycle.accepted_sample()
        job.lifecycle.converged()
        view = job.status_view()
        node._request_job_stop_locked("中止任务")
        job.lifecycle.capture_closed(True)
    assert job.io.stop_event.is_set() and job.lifecycle.snapshot().resources_released
    assert job.lifecycle.snapshot().phase is JobPhase.STOPPING
    status = CorrectionStatus()
    fill_job_status(status, view, odom_released=True)
    assert status.state == CorrectionStatus.STATE_CONVERGED and status.state_text == "converged"
    assert status.job_source_id == "test" and status.active and not status.resources_released
    assert status.samples_accepted == 1 and status.message == "停留段收敛，正在冻结滑窗候选"


def test_sitl_image_observer_reads_the_current_job(correction_node, tmp_path, monkeypatch):
    """只执行仿真读者的帧前后钩子，验证独立作业状态与任务身份。"""
    import json
    import sys

    from correction_service.node import CorrectionServiceNode

    # 观测模块导入时会插入其工作区路径，不能让选中的 overlay 影响后续测试。
    monkeypatch.setenv("VISUAL_SIM_STACK", str(PROJECT_ROOT))
    monkeypatch.setattr(sys, "path", sys.path.copy())
    from visual_simulation.sitl.calibration import CalibrationNode

    job = replace(_job(correction_node, tmp_path, _candidate(correction_node)), lifecycle=JobLifecycle())
    job.lifecycle.camera_ready()
    observed = []
    reader = CalibrationNode.__new__(CalibrationNode)
    reader._job = job
    reader.virtual_camera = True
    reader.trace = SimpleNamespace(publish=lambda msg: observed.append(json.loads(msg.data)))
    reader._detector = SimpleNamespace(last=SimpleNamespace(
        processing_time_ms=1., decode_time_ms=.2, roi_used=True, marker_ids=[], detections=[]))

    def process(_node, active_job, image, _stamp):
        if image:
            active_job.lifecycle.accepted_sample()
            active_job.lifecycle.quality_published("accepted")
        else:
            active_job.lifecycle.rejected_sample("rejected")

    monkeypatch.setattr(CorrectionServiceNode, "_process_image", process)
    reader._process_image(job, False, 10)
    reader._process_image(job, True, 20)
    assert [(m["valid"], m["accepted"], m["rejected"], m["detail"], m["reason"]) for m in observed] == [
        (False, 0, 1, "rejected", "rejected"), (True, 1, 1, "accepted", None)]
    for event in observed:
        assert (event["job"], event["tag_id"], event["session"], event["revision"], event["window_revision"]) == (
            job.job_id, job.expected_tag_id, job.odin_session_id, job.base_revision, job.base_window_revision)


def test_sampling_drops_reordered_images_without_failing(correction_node, tmp_path, monkeypatch):
    """大幅倒序和重复相机帧不终止采样，下一条新帧仍能正常收敛。"""
    import queue
    from sensor_msgs.msg import Image

    node = correction_node
    job = _job(node, tmp_path, _candidate(node))
    job.sampling.begin_after(10_000_000_000)
    images = queue.Queue()
    for seconds in (9, 8, 10, 11):
        image = Image()
        image.header.stamp.sec = seconds
        images.put(image)
    monkeypatch.setattr(node, "_image_queue", images)
    processed = []

    def process(job, image, stamp):
        """记录真正送入检测的帧，并模拟正常收敛。"""
        processed.append(stamp)
        job.sampling.publish_quality(QualitySnapshot(converged=True))

    monkeypatch.setattr(node, "_process_image", process)
    monkeypatch.setattr(node, "_freeze_candidate_locked", lambda job: None)
    node._sample_until_candidate(job, SimpleNamespace(ensure_running=lambda: None))
    assert processed == [11_000_000_000]
    assert job.sampling.snapshot().last_image_stamp_ns == 11_000_000_000


def test_raw_capture_requires_fcu_frame_and_nonzero_installation_can_apply(
    correction_node,
) -> None:
    """旧 IMU 流不得进入标定；固定安装角已由驱动转换，不再阻止应用。"""
    from nav_msgs.msg import Odometry

    node = correction_node
    node._start_odometry_capture()
    raw = Odometry()
    raw.header.frame_id = "odom"
    raw.child_frame_id = "odin_imu"
    raw.pose.pose.orientation.w = 1.0
    node._synchronizer._capture.add(
        serialize_message(raw), node.get_clock().now().nanoseconds, time.monotonic()
    )
    node._on_odometry_fault()
    with node._lock:
        node._refresh_odometry_locked()
    assert node._latest_raw_transform is None

    raw.child_frame_id = "fcu"
    node._synchronizer._capture.add(
        serialize_message(raw), node.get_clock().now().nanoseconds, time.monotonic()
    )
    node._on_odometry_fault()
    with node._lock:
        node._refresh_odometry_locked()
    assert np.allclose(node._latest_raw_transform, np.eye(4))
    node._extnav.installation_rpy = np.array((0.0, -math.pi / 6.0, 0.0))
    candidate = _candidate(node)
    with node._lock:
        evaluated = node._evaluate_candidate_apply_locked(candidate)
    assert evaluated.can_apply, evaluated.apply_reason
    expected = np.linalg.norm(
        np.array((candidate.x_m, candidate.y_m))
        - node.config.fcu_reference.lever_arm_m[:2]
    )
    assert math.isclose(evaluated.expected_position_jump_m, expected, abs_tol=1e-12)


def test_capture_rollback_retires_the_nodes_cached_transform(correction_node):
    """原生采集撤销旧会话后，轮询不能继续复用上一次有效位姿或到达时间。"""
    from nav_msgs.msg import Odometry

    node = correction_node
    node._start_odometry_capture()
    raw = Odometry(child_frame_id="fcu")
    raw.header.frame_id = "odom"
    raw.pose.pose.orientation.w = 1.
    with node._lock:
        for stamp in (10, 9):
            raw.header.stamp.sec = stamp
            node._synchronizer._capture.add(
                serialize_message(raw), node.get_clock().now().nanoseconds, time.monotonic(),
            )
            node._refresh_odometry_locked()
            if stamp == 10:
                assert node._raw_received_monotonic > 0. and node._latest_raw_transform is not None
        assert node._raw_received_monotonic == 0. and node._latest_raw_transform is None


def test_native_cleanup_retains_faults_before_final_commit(correction_node, tmp_path):
    """原生线程退出前的异常仍须令任务失败，不能被close清理吞掉。"""
    from nav_msgs.msg import Odometry
    node = correction_node
    node._job = _job(node, tmp_path, _candidate(node))
    node._start_odometry_capture()
    raw = Odometry()
    raw.header.frame_id, raw.child_frame_id = "odom", "odin_imu"
    node._synchronizer._capture.add(
        serialize_message(raw), node.get_clock().now().nanoseconds, time.monotonic()
    )
    assert node._stop_odometry_capture()
    assert not node._synchronizer.running
    with pytest.raises(RuntimeError, match="odom/fcu"):
        node._raise_if_stopping(node._job)


def test_window_commit_and_clear_increment_revision_without_touching_extnav(
    correction_node, tmp_path: Path
) -> None:
    """成功才增加 N；clear 归零 N 但 revision 不归零且 active 不受影响。"""
    node = correction_node
    candidate = _candidate(node)
    job = _job(node, tmp_path, candidate)

    with node._lock:
        saved = node._commit_new_window_locked(
            job, candidate, application_state="not_requested"
        )
    assert saved.saved
    assert node._window.snapshot().successful_calibrations == 1
    assert node._window.snapshot().revision == 1
    assert len(node._window.snapshot().keyframes) == 1
    assert node._odom_subscription is None
    assert node._image_subscription is None

    node._extnav.correction_valid = True
    node._extnav.correction_x_m = 7.0
    request = SimpleNamespace(
        source_id="panel",
        sequence=1,
        expected_service_instance_id=node._service_instance_id,
        expected_window_revision=1,
    )
    response = node._on_clear_window(request, SimpleNamespace())

    assert response.accepted
    assert response.window_revision == 2
    assert node._window.snapshot().keyframes == ()
    assert node._window.snapshot().successful_calibrations == 0
    assert node._extnav.correction_valid
    assert node._extnav.correction_x_m == 7.0


def test_first_frozen_candidate_preserves_task27_aggregated_c_full_projection(
    correction_node, tmp_path: Path
) -> None:
    """冻结首标必须原样使用 Task27 x/y/yaw，Q 只保存供后续配准。"""
    node = correction_node
    job = _job(node, tmp_path, _candidate(node))
    _seed_samples(job, accepted=24, rejected=1)
    quality = QualitySnapshot(
        window_samples=24,
        inlier_samples=23,
        span_seconds=2.8,
        # 故意让 Q/yaw 的单点二维锚定值不同于 Task27 的 C_full 平移。
        x_m=0.40,
        y_m=-0.30,
        yaw_rad=math.radians(-15.0),
        tilt_rad=math.radians(7.0),
        position_std_m=0.004,
        yaw_std_rad=math.radians(0.03),
        reprojection_error_px=0.3,
        odom_match_error_ms=1.0,
        odom_time_source="arrival_history",
        odin_tag_x_m=-0.05,
        odin_tag_y_m=-0.13,
        odin_tag_position_std_m=0.001,
        effective_position_sigma_m=0.012,
        independent_blocks=12,
        max_sync_motion_error_m=0.001,
        capture_start_ns=1_000_000_000,
        capture_end_ns=3_800_000_000,
        converged=True,
        reason="候选修正已收敛",
    )

    job.sampling.publish_quality(quality)
    with node._lock:
        node._freeze_candidate_locked(job)

    assert job.application.snapshot().candidate is not None
    candidate = job.application.snapshot().candidate
    assert candidate.x_m == quality.x_m
    assert candidate.y_m == quality.y_m
    assert candidate.yaw_rad == quality.yaw_rad
    assert candidate.registration.x_m == quality.x_m
    assert candidate.registration.y_m == quality.y_m
    assert candidate.keyframes[0].odin_x_m == quality.odin_tag_x_m
    assert candidate.keyframes[0].odin_y_m == quality.odin_tag_y_m
    assert candidate.registration.residuals_m == (0.0,)


def test_next_candidate_rejections_precede_raw_refresh_and_keep_window(
    correction_node, tmp_path, monkeypatch,
):
    """旧模型残差、配准和应用门依次生效，只有完成冻结才写候选审计。"""
    from correction_interfaces.msg import CorrectionStatus

    node = correction_node
    prior = replace(_candidate(node, saved=True), yaw_rad=0.)
    _seed_window(node, keyframes=prior.keyframes, saved=prior)
    original = node._window.snapshot()
    job = replace(_job(node, tmp_path, prior), operation=CorrectionStatus.OPERATION_NEXT, expected_tag_id=1)
    _seed_samples(job, accepted=24, rejected=2)
    events = []
    job.io.journal.write = lambda event, **fields: events.append((event, fields))
    monkeypatch.setattr(node, "_refresh_odometry_locked", lambda: events.append(("raw", {})))
    stamps = iter(range(101, 110))
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=next(stamps)))
    monkeypatch.setattr(node, "get_clock", lambda: clock)

    def freeze(odin_y: float, *, apply: bool = False):
        nonlocal job
        events.clear()
        job = replace(job, application=ApplicationAttempt.sampling(apply), apply_requested=apply)
        job.sampling.publish_quality(QualitySnapshot(
            odin_tag_x_m=-.1, odin_tag_y_m=odin_y, effective_position_sigma_m=.012,
            position_std_m=.004, odom_time_source="header", converged=True,
        ))
        with node._lock:
            node._freeze_candidate_locked(job)

    with pytest.raises(RuntimeError, match="旧模型下残差明显超限；保留旧窗口"):
        freeze(2.6)
    (event, rejection), = events
    assert event == "window_candidate_rejected" and job.application.snapshot().candidate is None
    assert rejection["prior_model_residual_m"] == pytest.approx(.6)
    assert rejection["threshold_m"] == node.config.window.max_prior_model_residual_m
    assert rejection["new_keyframe"]["tag_id"] == 1
    assert rejection["window_before"][0]["tag_id"] == 0
    with pytest.raises(RuntimeError, match="基线长度不一致"):
        freeze(1.65)
    (event, rejection), = events
    assert event == "window_candidate_rejected" and job.application.snapshot().candidate is None
    assert rejection["pre_eviction_registration"]["reason"] == rejection["reason"]
    assert not rejection["pre_eviction_registration"]["valid"]

    node._extnav.received_monotonic = time.monotonic()
    with pytest.raises(RuntimeError, match="没有新鲜 raw"):
        freeze(2., apply=True)
    assert events == [("raw", {})] and job.application.snapshot().candidate is None
    freeze(2.)
    assert [event for event, _ in events] == ["raw", "candidate_frozen"]
    audit = events[-1][1]
    candidate = job.application.snapshot().require_candidate()
    assert candidate.keyframes[-1].created_ros_ns == 105 and candidate.created_ros_ns == 106
    assert not candidate.can_apply and "没有新鲜 raw" in candidate.apply_reason
    assert (candidate.x_m, candidate.y_m) == pytest.approx((.1, -.2))
    assert candidate.application_job_id == f"{job.job_id}-apply"
    assert audit["pre_eviction_registration"]["two_point_limited"]
    assert [item["tag_id"] for item in audit["temporary_window"]] == [0, 1]
    assert node._window.snapshot() is original


def test_apply_preflight_preserves_refusal_order_and_measured_jump(correction_node):
    """预检先拒绝过期证据，物理门限拒绝仍展示实算跳变，原候选始终不变。"""
    node = correction_node
    original = _candidate(node)
    candidate = replace(original, odom_time_source="mixed", x_m=2., yaw_rad=math.pi / 2)
    node._extnav.received_monotonic = time.monotonic()
    node._extnav.revision += 1
    with node._lock:
        evaluated = node._evaluate_candidate_apply_locked(candidate)
        assert "revision 已改变" in evaluated.apply_reason
        node._extnav.revision -= 1
        evaluated = node._evaluate_candidate_apply_locked(candidate)
        assert "没有新鲜 raw" in evaluated.apply_reason and math.isnan(evaluated.expected_position_jump_m)
        node._raw_received_monotonic = time.monotonic()
        node._latest_raw_transform = np.eye(4)
        evaluated = node._evaluate_candidate_apply_locked(candidate)
        assert "混用了时间轴" in evaluated.apply_reason and not evaluated.can_apply
        assert evaluated.expected_position_jump_m > node.config.window.max_apply_position_jump_m
        assert evaluated.expected_yaw_jump_rad == pytest.approx(math.pi / 2)
        candidate = replace(candidate, odom_time_source="header")
        evaluated = node._evaluate_candidate_apply_locked(candidate)
        assert "水平跳变超限" in evaluated.apply_reason and not evaluated.can_apply
        evaluated = node._evaluate_candidate_apply_locked(replace(candidate, x_m=.1))
        assert "yaw 跳变超限" in evaluated.apply_reason and not evaluated.can_apply
        assert node._evaluate_candidate_apply_locked(original).can_apply
    assert math.isnan(candidate.expected_position_jump_m) and math.isnan(candidate.delta_yaw_rad)


def test_stale_service_instance_and_window_revision_are_rejected(
    correction_node,
) -> None:
    """旧面板请求不能跨服务重启或窗口提交继续写入权威状态。"""
    node = correction_node
    with node._lock:
        accepted, reason = node._validate_common_request_locked(
            "panel", 1, "stale-instance", node._window.snapshot().revision
        )
        assert not accepted
        assert "service instance" in reason

        accepted, reason = node._validate_common_request_locked(
            "panel", 2, node._service_instance_id, node._window.snapshot().revision + 1
        )
        assert not accepted
        assert "window revision" in reason

        accepted, reason = node._validate_common_request_locked(
            "panel", 3, node._service_instance_id, node._window.snapshot().revision
        )
        assert accepted
        assert reason == ""


@pytest.mark.parametrize("has_window", [True, False])
def test_session_change_automatically_invalidates_saved_window(
    correction_node, tmp_path: Path, has_window
) -> None:
    """session 改变清空 Q；空窗也递增 CAS/释放 owner，不能跨建系迟到 FIRST。"""
    from correction_interfaces.msg import ExtnavCorrectionStatus

    node = correction_node
    candidate = _candidate(node)
    job = _job(node, tmp_path, candidate)
    if has_window:
        with node._lock:
            node._commit_new_window_locked(
                job, candidate, application_state="not_requested"
            )
    else:
        assert _owner_request(node).accepted
    before_revision = node._window.snapshot().revision
    status = ExtnavCorrectionStatus()
    status.interface_version = "2.0"
    status.service_available = True
    status.odin_available = True
    status.odin_session_id = "odin-b"
    status.lever_arm_x_m, status.lever_arm_y_m, status.lever_arm_z_m = (
        node.config.fcu_reference.lever_arm_m
    )

    node._on_extnav_status(status)

    assert node._window.snapshot().keyframes == ()
    assert node._window.snapshot().saved is None
    assert node._window.snapshot().successful_calibrations == 0
    assert node._window.snapshot().revision == before_revision + 1
    assert not node._session.snapshot().source_id
    if not has_window:
        assert not _owner_request(node).accepted


class _ImmediateFuture:
    """同步完成的最小 rclpy Future 替身。"""

    def __init__(self, response: Any) -> None:
        self._response = response

    def add_done_callback(self, callback) -> None:
        callback(self)

    def result(self) -> Any:
        return self._response


class _NeverFuture:
    """模拟请求已发出但 ACK 永久丢失。"""

    def add_done_callback(self, callback) -> None:
        self._callback = callback


class _FakeSetClient:
    """可注入 ACK 或 ACK 丢失后的 extnav 状态变化。"""

    def __init__(self, future: Any, on_call=None) -> None:
        self.future = future
        self.on_call = on_call
        self.requests: list[Any] = []

    def wait_for_service(self, timeout_sec: float) -> bool:
        return True

    def call_async(self, request: Any) -> Any:
        self.requests.append(request)
        if self.on_call is not None:
            self.on_call(request)
        return self.future


@pytest.mark.parametrize("entry", ["first", "next", "saved", "retry"])
@pytest.mark.parametrize("reply", ["ack", "denied", "timeout", "status"])
def test_application_cannot_restore_a_replaced_odin_window(
    correction_node, tmp_path, entry, reply,
):
    """A 的请求已发，B 接管后旧结果只能作为历史证据，不得复活候选或锁住新窗。"""
    from correction_interfaces.msg import CorrectionStatus, ExtnavCorrectionStatus
    from correction_interfaces.srv import ApplySavedCorrection, ClearWindow, SetCorrection

    node = correction_node
    node.config = replace(node.config, timeouts=replace(
        node.config.timeouts, extnav_apply_seconds=.01, extnav_reconcile_seconds=.01,
    ))
    candidate = _candidate(node, saved=entry == "saved")
    operation = CorrectionStatus.OPERATION_FIRST
    if entry == "next":
        prior = replace(candidate.keyframes[0], tag_id=1)
        _seed_window(node, keyframes=(prior,), successful_calibrations=1)
        candidate = replace(candidate, keyframes=(prior, *candidate.keyframes))
        operation = CorrectionStatus.OPERATION_NEXT
    elif entry == "saved":
        _seed_window(node, saved=candidate, keyframes=candidate.keyframes, successful_calibrations=1)
        operation = CorrectionStatus.OPERATION_APPLY_SAVED
    elif entry == "retry":
        node._window.application_unknown(candidate)
        operation = CorrectionStatus.OPERATION_APPLY_SAVED
    job = replace(_job(
        node, tmp_path, candidate, retrying_unknown=entry == "retry",
        increment_window_on_apply=not candidate.saved,
    ), operation=operation, apply_requested=True, job_id=candidate.application_job_id)
    node._job = job
    results, statuses = [], []
    node._result_pub = SimpleNamespace(publish=results.append)
    node._status_pub = SimpleNamespace(publish=statuses.append)
    replacement = ExtnavCorrectionStatus(
        interface_version="2.0", service_available=True, odin_available=True, odin_session_id="odin-b",
    )

    def during_submission(request):
        """在应答前切换会话，或先收到有明确应用证据的 A 状态。"""
        if reply == "status":
            node._on_extnav_status(ExtnavCorrectionStatus(
                interface_version="2.0", service_available=True, odin_available=True,
                odin_session_id="odin-a", correction_valid=True, revision=1,
                applied_job_id=request.job_id, correction_x_m=request.correction_x_m,
                correction_y_m=request.correction_y_m, correction_yaw_deg=math.degrees(request.correction_yaw_rad),
            ))
        else:
            node._on_extnav_status(replacement)

    real_apply = node._apply_to_extnav

    def switch_after_evidence(active):
        """模拟读到 A 确认证据后，提交本地窗口前恰好转入 B。"""
        outcome = real_apply(active)
        if reply == "status":
            assert outcome.confirmed_by_status
            node._on_extnav_status(replacement)
        return outcome

    node._apply_to_extnav = switch_after_evidence
    future = _NeverFuture() if reply in ("timeout", "status") else _ImmediateFuture(
        SetCorrection.Response(accepted=reply == "ack", applied=reply == "ack",
                               odin_session_id="odin-a", revision=1, message=reply)
    )
    node._set_client = _FakeSetClient(future, during_submission)
    node._apply_and_finalize(job)

    result, = results
    assert result.odin_session_id == "odin-a" and not result.success and not result.window_saved
    assert result.applied == (reply in ("ack", "status"))
    assert result.application_confirmed_by_status == (reply == "status")
    assert result.application_state_text == {
        "ack": "applied_ack", "status": "applied_status", "timeout": "unknown",
        "denied": "unknown" if entry == "retry" else "rejected",
    }[reply]
    window = node._window.snapshot()
    assert window.revision == 1 and window.state() == "empty"
    assert not window.keyframes and window.saved is window.pending is None
    assert statuses[-1].service_odin_session_id == "odin-b"
    assert not statuses[-1].candidate_valid and not statuses[-1].extnav_applied
    assert statuses[-1].application_state == CorrectionStatus.APPLICATION_NONE
    assert not node._on_apply_saved(ApplySavedCorrection.Request(
        source_id="panel", sequence=1, expected_service_instance_id=node._service_instance_id,
        expected_window_revision=1,
    ), ApplySavedCorrection.Response()).accepted
    assert node._on_clear_window(ClearWindow.Request(
        source_id="panel", sequence=2, expected_service_instance_id=node._service_instance_id,
        expected_window_revision=1,
    ), ClearWindow.Response()).accepted
    assert _owner_request(node).accepted
    assert len(node._set_client.requests) == 1


def test_full_journal_cannot_interrupt_ack_or_terminal_publication(correction_node, tmp_path, caplog):
    """写满发生在提交后，仍需注册回调、保存一次并发布终态。"""
    import errno
    import logging

    from correction_interfaces.srv import SetCorrection

    node = correction_node
    job = replace(_job(node, tmp_path, _candidate(node)), apply_requested=True)
    node._job = job
    results, registrations = [], []
    node._result_pub = SimpleNamespace(publish=results.append)
    future = _ImmediateFuture(SetCorrection.Response(
        accepted=True, applied=True, odin_session_id="odin-a", revision=1,
    ))
    node._set_client = _FakeSetClient(future)

    def register(callback):
        """在调用端统计注册次数，避免把发送计作已有回执。"""
        registrations.append(callback)
        callback(future)

    def disk_full(event, **fields):
        """模拟发送、ACK、窗口提交和终态记录均无法落盘。"""
        raise OSError(errno.ENOSPC, "synthetic full journal")

    future.add_done_callback = register
    job.io.journal.write = disk_full
    # ROS 上下文初始化可能接管根 logger，直接捕获独立的审计告警。
    diagnostics = logging.getLogger("correction_audit")
    diagnostics.addHandler(caplog.handler)
    try:
        node._apply_and_finalize(job)
    finally:
        diagnostics.removeHandler(caplog.handler)
        print(f"sent={len(node._set_client.requests)} callbacks={len(registrations)} results={len(results)}")
    assert len(node._set_client.requests) == len(registrations) == len(results) == 1
    assert results[0].success and results[0].applied and results[0].resources_released
    assert node._window.snapshot().successful_calibrations == 1 and node._window.snapshot().pending is None
    assert "synthetic full journal" in caplog.text


def test_full_journal_does_not_hold_owner_or_skip_cleanup(correction_node, monkeypatch):
    """申请前日志就已失败，独占、采样中止和最终释放仍按原事务处理。"""
    from correction_interfaces.srv import StartCorrection

    node = correction_node

    def disk_full(_journal, _event, **_fields):
        """同时注入服务审计和作业日志写失败。"""
        raise OSError("synthetic full journal")

    monkeypatch.setattr(JobJournal, "write", disk_full)
    monkeypatch.setattr(node, "_start_image_capture", lambda: None)
    monkeypatch.setattr(node, "_start_odometry_capture", lambda: None)
    monkeypatch.setattr(node, "_run_sampling_job", lambda _job: None)
    assert _owner_request(node).accepted
    assert node._on_start(StartCorrection.Request(
        source_id=node._session.snapshot().source_id, sequence=1,
        operation=StartCorrection.Request.OPERATION_FIRST, expected_tag_id=0,
        window_size=node._window.snapshot().size, expected_service_instance_id=node._service_instance_id,
    ), StartCorrection.Response()).accepted
    job = node._job
    job.io.thread.join(timeout=2.)
    assert _owner_request(node, acquire=False).accepted
    assert job.io.stop_event.is_set() and job.lifecycle.snapshot().user_stop
    job.lifecycle.capture_closed(True)
    node._finish_job(job, success=False, message="stopped")
    assert not node._session.snapshot().source_id and not job.lifecycle.active


@pytest.mark.parametrize("reply", ["late", "registration_error"])
def test_ack_while_reconciling_or_callback_failure(correction_node, tmp_path, reply):
    """ACK 在对账期内才到达时不丢失证据，回调注册失败则保留未知。"""
    from concurrent.futures import Future

    from correction_interfaces.srv import SetCorrection

    node = correction_node
    node.config = replace(node.config, timeouts=replace(
        node.config.timeouts, extnav_apply_seconds=.01, extnav_reconcile_seconds=.05,
    ))
    job = replace(_job(node, tmp_path, _candidate(node)), apply_requested=True)
    node._job = job
    future = Future()
    node._set_client = _FakeSetClient(future)
    reconcile = node._reconcile_application

    def late_reply(*args, **kwargs):
        """精确卡在初次等待超时之后，避免依赖线程调度。"""
        future.set_result(SetCorrection.Response(
            accepted=True, applied=True, odin_session_id="odin-a", revision=1,
        ))
        return reconcile(*args, **kwargs)

    def fail_register(_callback):
        """服务已收到请求，但本端无法继续观察回执。"""
        raise RuntimeError("synthetic callback failure")

    if reply == "late":
        node._reconcile_application = late_reply
    else:
        future.add_done_callback = fail_register
    node._apply_and_finalize(job)
    assert len(node._set_client.requests) == 1 and not job.lifecycle.active
    assert job.application.snapshot().state == ("applied_ack" if reply == "late" else "unknown")
    assert (node._window.snapshot().pending is not None) == (reply == "registration_error")


def test_apply_ack_and_lost_ack_status_reconciliation_are_distinct(
    correction_node, tmp_path: Path
) -> None:
    """服务 ACK 与 applied_job_id 状态对账都可确认，但结果必须标明证据来源。"""
    node = correction_node
    node.config = replace(
        node.config,
        timeouts=replace(
            node.config.timeouts,
            extnav_apply_seconds=0.01,
            extnav_reconcile_seconds=0.05,
        ),
    )
    candidate = _candidate(node)
    job = _job(node, tmp_path, candidate)
    node._job = job
    response = SimpleNamespace(
        accepted=True,
        applied=True,
        odin_session_id="odin-a",
        revision=1,
        message="applied",
    )
    node._set_client = _FakeSetClient(_ImmediateFuture(response))

    ack = node._apply_to_extnav(job)

    assert ack.state == "applied_ack"
    assert not ack.confirmed_by_status

    node._extnav.revision = 0

    def expose_authoritative_status(request: Any) -> None:
        node._extnav.revision = 1
        node._extnav.correction_valid = True
        node._extnav.applied_job_id = request.job_id
        node._extnav.correction_x_m = request.correction_x_m
        node._extnav.correction_y_m = request.correction_y_m
        node._extnav.correction_yaw_rad = request.correction_yaw_rad
        node._extnav.received_monotonic = time.monotonic()

    node._set_client = _FakeSetClient(_NeverFuture(), expose_authoritative_status)
    status_confirmed = node._apply_to_extnav(job)

    assert status_confirmed.state == "applied_status"
    assert status_confirmed.confirmed_by_status


@pytest.mark.parametrize("reply,retry,state", [
    ("accepted", False, "applied_ack"),
    ("empty", False, "rejected"),
    ("denied", True, "unknown"),
    ("not_applied", False, "rejected"),
    ("other_session", False, "rejected"),
    ("old_revision", False, "rejected"),
])
def test_application_evidence_and_publication_order(correction_node, tmp_path, reply, retry, state):
    """按实际请求与应答逐项核对 CAS、窗口提交、终态日志和两种 ROS 投影。"""
    from correction_interfaces.srv import SetCorrection

    node = correction_node
    node._extnav.revision = 7
    candidate = _candidate(node)
    job = replace(_job(node, tmp_path, candidate, retrying_unknown=retry), apply_requested=True)
    node._job = job
    response = None if reply == "empty" else SetCorrection.Response(
        accepted=reply != "denied", applied=reply not in ("not_applied", "denied"),
        odin_session_id="odin-b" if reply == "other_session" else "odin-a",
        revision=6 if reply == "old_revision" else 8, message=reply,
    )
    events = []
    job.io.journal.write = lambda event, **fields: events.append(event)
    node._set_client = _FakeSetClient(_ImmediateFuture(response))
    node._result_pub = SimpleNamespace(publish=events.append)
    node._status_pub = SimpleNamespace(publish=events.append)
    node._apply_and_finalize(job)

    request, = node._set_client.requests
    assert (request.job_id, request.expected_revision) == (candidate.application_job_id, 7)
    assert (request.sample_count, request.correction_x_m) == (30, candidate.x_m)
    applied = state == "applied_ack"
    evidence = (["extnav_applied_ack", "window_committed"] if applied
                else [] if retry else ["extnav_rejected"])
    assert events[:-2] == ["extnav_request_sent", *evidence, "job_finished"]
    result, status = events[-2:]
    assert result.success == result.applied == status.extnav_applied == applied
    assert result.window_saved == status.window_saved == applied
    assert result.window_revision == status.window_revision == int(applied)
    assert result.extnav_revision == status.extnav_revision == (8 if applied else 7)
    assert result.application_state_text == status.application_state_text == state
    assert result.resources_released and status.resources_released and not status.active
    assert not result.application_confirmed_by_status and not status.application_confirmed_by_status
    assert (node._window.snapshot().pending is not None) == retry
    assert len(status.keyframes) == int(applied)
    if applied:
        keyframe, = status.keyframes
        assert (keyframe.source_job_id, keyframe.capture_end_ns) == (candidate.source_job_id, 3_500_000_000)
        assert keyframe.weight == candidate.keyframes[0].weight(node.config.window)
    else:
        assert ("空响应" if reply == "empty" else reply) in result.message


def test_confirmation_checks_freshness_identity_and_correction(correction_node, monkeypatch):
    """对账要求同一会话、同一任务、新版本以及三个分量同时满足误差范围。"""
    from correction_service.application import saved_application_active

    node = correction_node
    candidate = _candidate(node)
    now = 123.0
    matching = replace(
        node._extnav, received_monotonic=now - node.EXTNAV_STATUS_MAX_AGE_S,
        revision=1, correction_valid=True, applied_job_id=candidate.application_job_id,
        correction_x_m=candidate.x_m, correction_y_m=candidate.y_m,
        correction_yaw_rad=candidate.yaw_rad,
    )
    with node._lock, monkeypatch.context() as patch:
        patch.setattr(time, "monotonic", lambda: now)
        node._extnav = matching
        assert node._extnav.matches(candidate, 0, node.EXTNAV_STATUS_MAX_AGE_S)
        assert not node._extnav.matches(candidate, 1, node.EXTNAV_STATUS_MAX_AGE_S)
        saved = replace(candidate, saved=True, expected_extnav_revision=1, application_state="applied_ack")
        assert saved_application_active(saved, matching)
        assert not saved_application_active(replace(saved, application_state="unknown"), matching)
        assert not saved_application_active(saved, replace(matching, revision=2))
        for field, value in (
            ("received_monotonic", matching.received_monotonic - 0.001),
            ("interface_version", "old"), ("service_available", False), ("odin_available", False),
            ("odin_session_id", "odin-b"), ("applied_job_id", "other"), ("correction_valid", False),
            ("correction_x_m", candidate.x_m + 2e-9), ("correction_y_m", candidate.y_m - 2e-9),
            ("correction_yaw_rad", candidate.yaw_rad + 2e-9),
        ):
            node._extnav = replace(matching, **{field: value})
            assert not node._extnav.matches(candidate, 0, node.EXTNAV_STATUS_MAX_AGE_S), field


def test_ack_timeout_without_matching_status_locks_unknown(
    correction_node, tmp_path: Path
) -> None:
    """ACK 超时不能谎报未应用；没有权威证据时必须锁存 unknown。"""
    node = correction_node
    node.config = replace(
        node.config,
        timeouts=replace(
            node.config.timeouts,
            extnav_apply_seconds=0.01,
            extnav_reconcile_seconds=0.01,
        ),
    )
    candidate = _candidate(node)
    job = _job(node, tmp_path, candidate)
    node._job = job
    node._set_client = _FakeSetClient(_NeverFuture())

    outcome = node._apply_to_extnav(job)

    assert outcome.state == "unknown"
    assert "无定论" in outcome.message


def _retry_pending(node, sequence):
    """从实际 ApplySaved 入口提交当前实例和当前窗口的请求，等待可选工作线程退出。"""
    from correction_interfaces.srv import ApplySavedCorrection

    node._extnav.received_monotonic = time.monotonic()
    response = node._on_apply_saved(ApplySavedCorrection.Request(
        source_id="panel", sequence=sequence, expected_service_instance_id=node._service_instance_id,
        expected_window_revision=node._window.snapshot().revision, expected_extnav_revision=node._extnav.revision,
    ), ApplySavedCorrection.Response())
    if response.accepted and node._job.io.thread is not None:
        node._job.io.thread.join(timeout=2.)
        assert not node._job.io.thread.is_alive()
    return response


@pytest.mark.parametrize("saved", [False, True])
def test_unknown_retry_preserves_initial_revision_and_reconciles_without_writing(
    correction_node, monkeypatch, saved,
):
    """连续丢 ACK 保留首次 CAS；新鲜权威证据可只读对账，过期候选也不得再次发送。"""
    node = correction_node
    node.config = replace(node.config, timeouts=replace(
        node.config.timeouts, extnav_apply_seconds=.01, extnav_reconcile_seconds=.01,
    ))
    if saved:
        _seed_window(node, revision=1, successful_calibrations=1)
    candidate = _candidate(node, saved=saved)
    if saved:
        _seed_window(node, keyframes=candidate.keyframes, saved=candidate)
    node._window.application_unknown(candidate)
    node._set_client = _FakeSetClient(_NeverFuture())
    results, captures = [], []
    node._result_pub = SimpleNamespace(publish=results.append)
    monkeypatch.setattr(node, "_start_odometry_capture", lambda: captures.append("start"))

    def provide_raw(_job):
        """仅提供本地复算所需的合成 raw，不打开设备。"""
        node._latest_raw_transform = np.eye(4)
        node._raw_received_monotonic = time.monotonic()

    monkeypatch.setattr(node, "_await_fresh_odometry", provide_raw)
    for sequence in (1, 2):
        assert _retry_pending(node, sequence).accepted
        assert results[-1].application_state_text == "unknown"
        assert node._window.snapshot().pending.expected_extnav_revision == 0
    assert [request.expected_revision for request in node._set_client.requests] == [0, 0]
    if saved:
        pending = node._window.snapshot().pending
        node._window.application_unknown(replace(
            pending, created_monotonic=time.monotonic() - node.config.window.candidate_max_age_seconds - 1.,
        ))
        assert not _retry_pending(node, 3).accepted
    node._extnav = replace(
        node._extnav, revision=1, correction_valid=True, applied_job_id=candidate.application_job_id,
        correction_x_m=candidate.x_m, correction_y_m=candidate.y_m, correction_yaw_rad=candidate.yaw_rad,
    )
    response = _retry_pending(node, 4)
    assert response.accepted, response.message
    assert node._job.base_revision == 0 and not node._job.application.snapshot().request_sent
    assert results[-1].success and results[-1].application_state_text == "applied_status"
    assert results[-1].application_confirmed_by_status and results[-1].extnav_revision == 1
    assert len(node._set_client.requests) == len(captures) == 2
    window = node._window.snapshot()
    assert window.pending is None and window.saved.application_job_id == candidate.application_job_id
    assert window.successful_calibrations == window.revision == 1
    if not saved:
        # 已确认的当前结果重复点击时不会推进 extnav 版本；再次丢 ACK 不能制造新的未知锁。
        assert _retry_pending(node, 5).accepted
        assert len(node._set_client.requests) == len(captures) == 2
        assert results[-1].success and results[-1].application_confirmed_by_status
        assert node._window.snapshot().pending is None and node._window.snapshot().revision == 1


@pytest.mark.parametrize("arrival", ["raw", "discovery", "expiry"])
def test_unknown_retry_rechecks_evidence_and_age_after_waits(correction_node, monkeypatch, arrival):
    """重试等 raw 或服务期间可能出现原请求的证据，候选也可能在真正发送前过期。"""
    from correction_service import node as service

    node = correction_node
    candidate = _candidate(node)
    node._window.application_unknown(candidate)
    node._set_client = _FakeSetClient(_ImmediateFuture(SimpleNamespace(
        accepted=True, applied=True, odin_session_id="odin-a", revision=1, message="sent",
    )))
    results = []
    node._result_pub = SimpleNamespace(publish=results.append)
    monkeypatch.setattr(node, "_start_odometry_capture", lambda: None)

    def applied():
        """提供原 job 严格递增且全部数值匹配的权威状态。"""
        node._extnav = replace(
            node._extnav, revision=1, correction_valid=True, applied_job_id=candidate.application_job_id,
            correction_x_m=candidate.x_m, correction_y_m=candidate.y_m, correction_yaw_rad=candidate.yaw_rad,
        )

    def raw(_job):
        """新鲜 raw 和状态可以独立到达。"""
        node._latest_raw_transform = np.eye(4)
        node._raw_received_monotonic = time.monotonic()
        if arrival == "raw":
            applied()

    def discover(timeout_sec):
        """只推进候选年龄，保留真实等待线程和新鲜权威状态。"""
        if arrival == "discovery":
            applied()
        elif arrival == "expiry":
            now = candidate.created_monotonic + node.config.window.candidate_max_age_seconds + 1.
            monkeypatch.setattr(service, "time", SimpleNamespace(monotonic=lambda: now))
        return True

    monkeypatch.setattr(node, "_await_fresh_odometry", raw)
    node._set_client.wait_for_service = discover
    assert _retry_pending(node, 1).accepted
    assert not node._set_client.requests
    result, = results
    window = node._window.snapshot()
    if arrival == "expiry":
        assert result.application_state_text == "unknown" and "过期" in result.message
        assert window.pending.expected_extnav_revision == 0 and not window.saved
    else:
        assert result.success and result.application_confirmed_by_status and result.extnav_revision == 1
        assert window.pending is None and window.revision == window.successful_calibrations == 1


@pytest.mark.parametrize("failure", ["capture", "raw", "stop"])
def test_unknown_preflight_failure_does_not_mask_pending(correction_node, monkeypatch, failure):
    """未知重试尚未再次发出就失败，可靠结果、当前状态和未决窗口必须一致。"""
    from correction_interfaces.srv import StopCorrection

    node = correction_node
    node._window.application_unknown(_candidate(node))
    pending = node._window.snapshot().pending
    node._set_client = _FakeSetClient(_NeverFuture())
    results, statuses = [], []
    node._result_pub = SimpleNamespace(publish=results.append)
    node._status_pub = SimpleNamespace(publish=statuses.append)

    def open_capture():
        """启动失败发生在工作线程创建之前。"""
        if failure == "capture":
            raise RuntimeError("synthetic capture error")

    def observe(job):
        """对照原始样本超时和提交前显式停止。"""
        if failure == "stop":
            assert node._on_stop(StopCorrection.Request(
                source_id="panel", sequence=2, expected_service_instance_id=node._service_instance_id,
                job_id=job.job_id,
            ), StopCorrection.Response()).accepted
            node._raise_if_stopping(job)
        raise RuntimeError("synthetic raw timeout")

    monkeypatch.setattr(node, "_start_odometry_capture", open_capture)
    monkeypatch.setattr(node, "_await_fresh_odometry", observe)
    assert _retry_pending(node, 1).accepted == (failure != "capture")
    assert not node._set_client.requests and node._window.snapshot().pending is pending
    assert not results[-1].success and results[-1].resources_released
    assert results[-1].application_state_text == statuses[-1].application_state_text == "unknown"
    assert statuses[-1].window_state == "application_unknown"


def test_unknown_retry_refuses_to_refresh_cas_after_third_party_override(
    correction_node,
) -> None:
    """unknown 后若 active 被其他 job 覆盖，只能保留诊断，不能自动强行写回。"""
    node = correction_node
    candidate = replace(
        _candidate(node), application_state="unknown", expected_extnav_revision=0
    )
    node._window.begin_application(candidate)
    node._extnav.revision = 2
    node._extnav.correction_valid = True
    node._extnav.applied_job_id = "third-party"
    request = SimpleNamespace(
        source_id="panel",
        sequence=1,
        expected_service_instance_id=node._service_instance_id,
        expected_window_revision=0,
        expected_extnav_revision=2,
    )

    response = node._on_apply_saved(request, SimpleNamespace())

    assert not response.accepted
    assert "不能刷新 CAS" in response.message
    assert node._window.snapshot().pending is candidate
    assert node._odom_subscription is None


def test_saved_candidate_delta_refreshes_when_active_revision_changes(
    correction_node,
) -> None:
    """同 session 的 active 更新不清 Q，但状态 delta 必须按当前 active 重新展示。"""
    from correction_interfaces.msg import CorrectionStatus

    node = correction_node
    candidate = _candidate(node, saved=True)
    _seed_window(node, saved=candidate)
    node._extnav.correction_valid = True
    node._extnav.correction_x_m = 0.04
    node._extnav.correction_y_m = -0.05
    node._extnav.correction_yaw_rad = math.radians(-0.3)
    node._extnav.revision = 3
    node._extnav.received_monotonic = time.monotonic()
    message = CorrectionStatus()

    node._fill_candidate_status(message, candidate)

    assert math.isclose(message.delta_x_m, 0.06, abs_tol=1e-12)
    assert math.isclose(message.delta_y_m, -0.15, abs_tol=1e-12)
    assert math.isclose(message.delta_yaw_deg, 0.5, abs_tol=1e-12)
    assert not message.can_apply
    assert "delta 已按当前 active 刷新" in message.apply_reason


def test_confirmed_apply_with_window_commit_failure_is_not_unknown(
    correction_node, tmp_path: Path, monkeypatch
) -> None:
    """extnav 已确认而本地提交失败时保留旧窗，并准确区分 applied 与 unknown。"""
    from correction_service.node import _ApplicationOutcome

    node = correction_node
    candidate = _candidate(node)
    job = replace(_job(node, tmp_path, candidate), apply_requested=True)
    node._job = job
    job.lifecycle.capture_closed(True)
    old_window = node._window.snapshot().keyframes
    monkeypatch.setattr(
        node,
        "_apply_to_extnav",
        lambda _job: _ApplicationOutcome(
            "applied_ack", 1, "ACK applied", False
        ),
    )

    def fail_commit(*_args, **_kwargs):
        raise RuntimeError("synthetic commit conflict")

    monkeypatch.setattr(node, "_commit_new_window_locked", fail_commit)

    node._apply_and_finalize(job)

    assert job.application.snapshot().state == "applied_ack"
    facts = job.lifecycle.snapshot()
    assert facts.outcome == "applied_but_window_commit_failed"
    assert not facts.window_saved
    assert node._window.snapshot().pending is None
    assert node._window.snapshot().keyframes == old_window
    assert facts.phase is JobPhase.FAILED
    assert not job.lifecycle.active


def test_stop_before_and_after_apply_request_preserves_authoritative_window(
    correction_node, tmp_path: Path
) -> None:
    """提交前 stop 置取消事件；请求已发出后只标记并继续对账，均不改正式窗口。"""
    node = correction_node
    candidate = _candidate(node)
    job = _job(node, tmp_path, candidate)
    node._job = job
    old_window = node._window.snapshot().keyframes
    request = SimpleNamespace(
        source_id="panel",
        sequence=1,
        expected_service_instance_id=node._service_instance_id,
        job_id=job.job_id,
    )

    response = node._on_stop(request, SimpleNamespace())

    assert response.accepted
    assert job.io.stop_event.is_set()
    assert node._window.snapshot().keyframes == old_window

    job.io.stop_event.clear()
    job.application.mark_sent()
    request.sequence = 2
    response = node._on_stop(request, SimpleNamespace())

    assert response.accepted
    assert job.lifecycle.snapshot().user_stop and not job.io.stop_event.is_set()
    assert "继续等待 ACK" in response.message
    assert node._window.snapshot().keyframes == old_window


def test_apply_saved_confirmation_does_not_increment_n_or_open_camera(
    correction_node, tmp_path: Path, monkeypatch
) -> None:
    """保存候选的应用只更新 application 事实，不重复保存 keyframe 或增加 N。"""
    from correction_service.node import _ApplicationOutcome

    from correction_interfaces.msg import CorrectionStatus

    node = correction_node
    candidate = _candidate(node)
    first_job = _job(node, tmp_path, candidate)
    with node._lock:
        saved = node._commit_new_window_locked(
            first_job, candidate, application_state="not_requested"
        )
    count_before = node._window.snapshot().successful_calibrations
    revision_before = node._window.snapshot().revision
    apply_job = replace(
        _job(node, tmp_path, saved, increment_window_on_apply=False),
        operation=CorrectionStatus.OPERATION_APPLY_SAVED, apply_requested=True,
    )
    node._job = apply_job
    monkeypatch.setattr(
        node,
        "_apply_to_extnav",
        lambda _job: _ApplicationOutcome(
            "applied_ack", 1, "ACK applied", False
        ),
    )

    node._apply_and_finalize(apply_job)

    assert apply_job.application.snapshot().state == "applied_ack"
    assert node._window.snapshot().successful_calibrations == count_before
    assert node._window.snapshot().revision == revision_before
    assert node._image_subscription is None
    assert node._odom_subscription is None


def test_subscription_cleanup_failure_latches_resource_fault(
    correction_node, monkeypatch
) -> None:
    """无法销毁高负载订阅时必须锁存故障并阻止继续伪装 idle 可用。"""
    node = correction_node
    sentinel = object()
    node._image_subscription = sentinel
    # 仅在被测资源释放调用期间注入故障，避免污染 fixture 的节点销毁阶段。
    with monkeypatch.context() as scoped_patch:
        scoped_patch.setattr(node, "destroy_subscription", lambda subscription: False)
        released = node._stop_image_capture()

    assert not released
    assert node._image_subscription is None
    assert "相机图像订阅" in node._resource_fault
    accepted, reason = node._validate_common_request_locked(
        "panel", 1, node._service_instance_id, node._window.snapshot().revision
    )
    assert not accepted
    assert "资源故障" in reason


def test_shadow_never_blocks_or_changes_production_sampling(correction_node, monkeypatch):
    """堵住后台线程，首码与后续校准仍可在 24 帧收敛并只提交正式窗口。"""
    import json
    import threading

    from correction_service.detector import DetectionBatch, PoseDetection
    from correction_service.geometry import (
        configured_tag_from_standard,
        world_tag_transform,
    )
    from correction_service.shared_camera import Frame
    from nav_msgs.msg import Odometry

    from correction_interfaces.srv import StartCorrection

    node = correction_node
    directory = node.config.logging.directory
    monkeypatch.setattr(node, "_start_odometry_capture", lambda: None)
    monkeypatch.setattr(node, "_start_image_capture", lambda: None)
    monkeypatch.setattr(node, "_run_sampling_job", lambda job: None)
    raw = Odometry()
    raw.pose.pose.orientation.w = 1.
    match = SimpleNamespace(message=raw, delta_ms=0., time_source="header")
    monkeypatch.setattr(node._synchronizer, "match", lambda stamp: match)
    node.config = replace(node.config, camera=replace(node.config.camera, max_capture_age_ms=5000))
    release = threading.Event()
    node._shadow.submit(release.wait, 5.)
    try:
        operations = (StartCorrection.Request.OPERATION_FIRST, StartCorrection.Request.OPERATION_NEXT)
        for tag_id, op in enumerate(operations):
            node._extnav.received_monotonic = time.monotonic()
            response = node._on_start(StartCorrection.Request(
                source_id="shadow-test", sequence=tag_id + 1, operation=op,
                expected_tag_id=tag_id, window_size=5, apply=False,
                expected_service_instance_id=node._service_instance_id,
                expected_window_revision=node._window.snapshot().revision,
            ), StartCorrection.Response())
            assert response.accepted, response.message
            job = node._job
            job.io.thread.join()
            pose = (np.linalg.inv(node.config.t_fcu_camera) @ world_tag_transform(node.config.tags[tag_id])
                    @ np.linalg.inv(configured_tag_from_standard()))
            detection = PoseDetection(tag_id, pose, .1, np.zeros((4, 2)))
            batch = DetectionBatch((tag_id,), (detection,), 1.)
            monkeypatch.setattr(node, "_detector", SimpleNamespace(detect=lambda *_, b=batch: b))
            start = node.get_clock().now().nanoseconds - 2_400_000_000
            for index in range(24):
                stamp = start + index * 100_000_000
                node._process_image(job, Frame(index, stamp, stamp, b""), stamp)
                assert job.sampling.snapshot().quality.converged == (index == 23)
                assert not job.application.snapshot().candidate and node._window.snapshot().revision == tag_id
            node._freeze_candidate_locked(job)
            job.lifecycle.capture_closed(True)
            node._save_dry_run_and_finalize(job)
            assert node._window.snapshot().revision == tag_id + 1 and job.lifecycle.snapshot().window_saved
            assert job.application.snapshot().candidate.keyframes[-1].samples_accepted == 24
        official = node._window.snapshot().saved
        assert not list(directory.glob("shadow-*.jsonl"))
    finally:
        release.set()
    node._shadow.close()
    rows = [
        json.loads(line) for path in sorted(directory.glob("shadow-*.jsonl"))
        for line in path.read_text().splitlines()
    ]
    assert [row["operation"] for row in rows] == ["first", "next"]
    assert node._window.snapshot().saved is official and node._window.snapshot().revision == 2
    for row in rows:
        assert row["formal"]["capture_s"] == pytest.approx(2.3)
        assert row["success"] and row["diagnostic_complete"] and row["formal"]["samples"] == 24
        assert [c["samples"] for c in row["checkpoints"]] == [12, 14, 16]
        for c in row["checkpoints"]:
            assert c["eligible"] and c["saved_s"] >= 0.
            assert c["first_convergence"]["at_sample"] == c["samples"]
            assert c["capture_s"] == pytest.approx((c["samples"] - 1) / 10)
            assert c["delta"]["position_delta_m"] == pytest.approx(0.)
            assert c["delta"]["yaw_delta_deg"] == pytest.approx(0.)
        assert json.loads((directory / row["journal"]).read_text().splitlines()[-1])["event"] == "job_finished"


def test_finished_job_elapsed_time_remains_frozen(
    correction_node, tmp_path: Path, monkeypatch
) -> None:
    """终态 status 与 result 的耗时必须冻结，不能随心跳继续增长。"""
    node = correction_node
    job = replace(_job(node, tmp_path, _candidate(node)), started_monotonic=time.monotonic() - 0.05)
    job.lifecycle.dry_run_saved()
    node._job = job
    results: list[Any] = []
    statuses: list[Any] = []
    monkeypatch.setattr(node._result_pub, "publish", results.append)
    monkeypatch.setattr(node._status_pub, "publish", statuses.append)

    node._finish_job(job, success=True, message="test complete")
    finished_elapsed = statuses[-1].elapsed_s
    time.sleep(0.02)
    node._publish_status()

    assert job.lifecycle.snapshot().finished_monotonic > job.started_monotonic
    assert results[-1].duration_s == pytest.approx(finished_elapsed, abs=1e-6)
    assert statuses[-1].elapsed_s == pytest.approx(finished_elapsed, abs=1e-6)


def test_dictionary_targets_reject_only_requested_unknown_codes(correction_node, monkeypatch):
    """旧表可整表回读，自动任务、预观察和手动采样只接受能解出的目标。"""
    from correction_interfaces.msg import CorrectionStatus, TagWatch
    from correction_interfaces.srv import ConfigureTags, StartCorrection
    from correction_service.config import load_config

    node = correction_node
    path = node.config.config_dir / "tag_pose.csv"
    original = "tag_id,x,y,z,yaw_deg,size_m\n586,0,0,0,0,0.2\n587,0,0,0,0,0.2\n"
    path.write_text(original)
    node.config = load_config(node.config.config_dir)
    statuses, opened = [], []
    node._status_pub = SimpleNamespace(publish=statuses.append)
    read = node._on_configure_tags(ConfigureTags.Request(), ConfigureTags.Response())
    assert read.accepted and read.csv == original == path.read_text()
    advertised = list(statuses[-1].configured_tag_ids)
    node.virtual_camera = True
    observer = node._tag_observer
    with observer.condition:
        observer.watch(TagWatch(token="test", tag_id=587))
        invalid_target = observer.target
        observer.watch(TagWatch(token="test", tag_id=586))
        assert observer.target[:2] == ("test", 586)
        observer.watch(TagWatch())

    monkeypatch.setattr(node, "_start_image_capture", lambda: opened.append(node._job.expected_tag_id))
    monkeypatch.setattr(node, "_start_odometry_capture", lambda: None)
    monkeypatch.setattr(node, "_run_sampling_job", _retire)
    responses = []
    for sequence, tag_id in enumerate((587, 586), start=1):
        response = node._on_start(StartCorrection.Request(
            source_id="panel", sequence=sequence, operation=CorrectionStatus.OPERATION_FIRST,
            expected_tag_id=tag_id, window_size=node._window.snapshot().size,
            expected_service_instance_id=node._service_instance_id,
        ), StartCorrection.Response())
        if response.accepted:
            node._job.io.thread.join(timeout=2.)
        responses.append(response)
    invalid, valid = responses
    assert (advertised, invalid_target, invalid.accepted, valid.accepted, opened) == (
        [586], None, False, True, [586],
    )
    assert "36h11" in invalid.message and "587" in invalid.message and "587" in read.message

    # 缺少字典时仍可读取原表和服务状态，可用目标集合为空。
    import cv2
    from correction_service.tag_dictionary import dictionary_ids

    dictionary_ids.cache_clear()
    try:
        with monkeypatch.context() as patch:
            patch.delattr(cv2, "aruco")
            read = node._on_configure_tags(ConfigureTags.Request(), ConfigureTags.Response())
            assert read.accepted and read.csv == original and "字典不可用" in read.message
            assert statuses[-1].service_available and not statuses[-1].configured_tag_ids
    finally:
        dictionary_ids.cache_clear()


def test_tag_config_same_values_preserve_bytes_and_window(correction_node):
    """规范化同值 CSV 不改文件或滑窗，外部编辑不能与旧服务指纹混用。"""
    from correction_interfaces.srv import ConfigureTags
    from correction_service.config import format_tag_csv

    node = correction_node
    path = node.config.config_dir / "tag_pose.csv"
    original = path.read_bytes()
    candidate = _candidate(node, saved=True)
    _seed_window(node, saved=candidate, keyframes=candidate.keyframes)
    config = node.config
    request = ConfigureTags.Request(
        save=True, source_id="panel", sequence=1, expected_service_instance_id=node._service_instance_id,
        csv=format_tag_csv(config.tags),
    )
    assert request.csv.encode() != original
    response = node._on_configure_tags(request, ConfigureTags.Response())
    assert response.accepted and response.window_revision == 0
    assert node.config is config and path.read_bytes() == original
    assert node._window.snapshot().saved is candidate
    path.write_bytes(original + b"5,0,0,0,0,0.2\n")
    read = node._on_configure_tags(ConfigureTags.Request(), ConfigureTags.Response())
    assert not read.accepted and "重新加载" in read.message
    request.sequence += 1
    response = node._on_configure_tags(request, ConfigureTags.Response())
    assert not response.accepted and "重新加载" in response.message
    assert node._window.snapshot().saved is candidate and node.config is config


def test_tag_config_save_is_atomic_and_invalidates_old_geometry_only(correction_node) -> None:
    """真实服务回调保存到临时档案，失败保留文件，成功换几何且不动 active。"""
    from correction_interfaces.srv import ConfigureTags
    node = correction_node
    # 夹具已使用本例私有档案。只改目录会让日志配置与指纹来自不同的副本。
    path = node.config.config_dir / "tag_pose.csv"
    original = path.read_bytes()
    candidate = _candidate(node, saved=True)
    _seed_window(node, keyframes=candidate.keyframes, saved=candidate)
    active_revision = node._extnav.revision
    request = ConfigureTags.Request()
    request.save = True
    request.source_id = "tag-editor-test"
    request.sequence = 1
    request.expected_service_instance_id = node._service_instance_id
    request.expected_window_revision = node._window.snapshot().revision
    request.csv = "tag_id,x,y,z,yaw_deg,size_m\n2,1,2,3,90,0.2\n2,0,0,0,0,0.1\n"
    response = node._on_configure_tags(request, ConfigureTags.Response())
    assert not response.accepted
    assert path.read_bytes() == original
    assert node._window.snapshot().saved is candidate
    request.sequence += 1
    request.csv = "tag_id,x,y,z,yaw_deg,size_m\n10,1,2,3,90,0.2\n2,-1,0,0,0,0.1\n"
    response = node._on_configure_tags(request, ConfigureTags.Response())
    assert response.accepted
    assert list(node.config.tags) == [2, 10]
    assert path.read_text() == response.csv
    assert node.config.tags[10].yaw_rad == pytest.approx(math.pi / 2)
    assert not node._window.snapshot().keyframes and node._window.snapshot().saved is None
    assert node._extnav.revision == active_revision
    assert node._window.snapshot().revision == request.expected_window_revision + 1
    saved_bytes = path.read_bytes()
    request.sequence += 1
    request.expected_window_revision = node._window.snapshot().revision
    node._window.begin_application(candidate)
    response = node._on_configure_tags(request, ConfigureTags.Response())
    assert not response.accepted
    assert path.read_bytes() == saved_bytes


def _owner_request(node: Any, *, source: str = "onboard-calibration-test",
                   acquire: bool = True, instance: str | None = None):
    """通过真实 ROS 请求类型调用 owner 入口，不启动相机或飞行控制。"""
    from correction_interfaces.srv import SetCalibrationOwner

    return node._on_set_calibration_owner(
        SetCalibrationOwner.Request(
            source_id=source, acquire=acquire,
            expected_service_instance_id=node._service_instance_id if instance is None else instance,
        ),
        SetCalibrationOwner.Response(),
    )


def test_owner_claim_renew_clear_release_keeps_extnav_and_window_rules(correction_node):
    """同源续租不改 revision，owner 清窗只丢历史，释放后恢复手动清窗权限。"""
    from correction_service.ros_client import CorrectionPanelClient

    from correction_interfaces.srv import ClearWindow

    node = correction_node
    assert not _owner_request(node, instance="old-instance").accepted
    assert not _owner_request(node, source="").accepted
    assert _owner_request(node).accepted
    original_deadline = node._session.snapshot().deadline
    assert _owner_request(node).accepted
    assert node._session.snapshot().deadline >= original_deadline
    assert node._window.snapshot().revision == 0
    assert not _owner_request(node, source="other").accepted
    assert not _owner_request(node, source="other", acquire=False).accepted
    statuses = []
    node._status_pub = SimpleNamespace(publish=statuses.append)
    node._publish_status()
    projected = CorrectionPanelClient._correction_status(statuses[-1])
    assert projected["automatic_owner"] == "onboard-calibration-test"
    assert projected["configured_tag_ids"] == sorted(node.config.tags)
    assert projected["service_instance_id"] == node._service_instance_id
    assert projected["window_revision"] == 0
    assert projected["service_session"] == "odin-a"
    assert projected["window_session"] == ""
    _seed_window(node, keyframes=(_candidate(node).keyframes[0],))
    active_extnav = node._extnav
    response = node._on_clear_window(ClearWindow.Request(
        source_id="onboard-calibration-test", sequence=1,
        expected_service_instance_id=node._service_instance_id,
        expected_window_revision=0,
    ), ClearWindow.Response())
    assert response.accepted and node._window.snapshot().revision == 1
    assert not node._window.snapshot().keyframes and node._extnav is active_extnav
    assert _owner_request(node, acquire=False).accepted
    assert _owner_request(node, acquire=False).accepted
    response = node._on_clear_window(ClearWindow.Request(
        source_id="manual", sequence=1, expected_service_instance_id=node._service_instance_id,
        expected_window_revision=1,
    ), ClearWindow.Response())
    assert response.accepted and not node._session.snapshot().source_id


@pytest.mark.parametrize("service_name,handler", [
    ("StartCorrection", "_on_start"), ("StopCorrection", "_on_stop"),
    ("ClearWindow", "_on_clear_window"), ("ApplySavedCorrection", "_on_apply_saved"),
    ("ConfigureTags", "_on_configure_tags"),
])
def test_automatic_owner_rejects_every_nonowner_write(correction_node, service_name, handler):
    """所有现有写入口拒绝非 owner，且不消耗手动 sequence。"""
    from correction_interfaces import srv

    node = correction_node
    assert _owner_request(node).accepted
    service = getattr(srv, service_name)
    request = service.Request(
        source_id="manual", sequence=1, expected_service_instance_id=node._service_instance_id,
    )
    if service_name == "ConfigureTags":
        request.save = True
    response = getattr(node, handler)(request, service.Response())
    assert not response.accepted and "独占" in response.message
    assert node._session.last_sequence("manual") is None
    assert node._window.snapshot().revision == 0


def test_owner_allows_read_and_rejects_claim_over_existing_job_or_unknown(correction_node, tmp_path):
    """自动期间配置读取仍可用；claim 不劫持手动 job 或 unknown 事务。"""
    from correction_interfaces.srv import ConfigureTags

    node = correction_node
    candidate = _candidate(node)
    job = _job(node, tmp_path, candidate)
    node._job = job
    assert not _owner_request(node).accepted
    _retire(job)
    node._window.begin_application(candidate)
    assert not _owner_request(node).accepted
    node._window.application_confirmed()
    assert _owner_request(node).accepted
    response = node._on_configure_tags(ConfigureTags.Request(save=False), ConfigureTags.Response())
    assert response.accepted and "tag_id" in response.csv


@pytest.mark.parametrize("expire,already_sent", [(False, False), (True, False), (False, True)])
def test_release_or_lease_expiry_waits_for_full_job_thread(
    correction_node, tmp_path, expire, already_sent,
):
    """释放不等待；终态线程未退时仍独占，已发送的 apply 保持原对账语义。"""
    import threading

    node = correction_node
    assert _owner_request(node).accepted
    candidate = _candidate(node)
    job = replace(_job(node, tmp_path, candidate), source_id=node._session.snapshot().source_id)
    if already_sent:
        job.application.mark_sent()
    node._job = job
    done = threading.Event()
    job.io.thread = threading.Thread(target=lambda: done.wait(timeout=2.0))
    job.io.thread.start()
    try:
        _seed_window(node, keyframes=candidate.keyframes, saved=candidate)
        if expire:
            _expire_lease(node)
        else:
            assert _owner_request(node, acquire=False).accepted
        assert node._session.snapshot().source_id and node._session.snapshot().releasing
        assert job.lifecycle.snapshot().user_stop and job.io.stop_event.is_set() != already_sent
        assert node._window.snapshot().keyframes == candidate.keyframes and node._window.snapshot().saved is candidate
        assert not _owner_request(node).accepted
        assert not node._session.validate_writer("manual")[0]
        _retire(job)
        node._publish_status()
        assert node._session.snapshot().source_id  # 终态发布不等于线程退出。
    finally:
        _retire(job)
        done.set()
        job.io.thread.join(timeout=2.0)
    node._publish_status()
    assert not node._session.snapshot().source_id
    assert node._session.validate_writer("manual")[0]
    assert not node._session.validate_writer(job.source_id)[0]
    assert not _owner_request(node).accepted


def test_release_blocks_apply_that_arrives_after_service_discovery(correction_node, tmp_path):
    """Stop 可在 wait_for_service 期间到达；发现服务后不能发送迟到的修正。"""
    node = correction_node
    assert _owner_request(node).accepted
    candidate = _candidate(node)
    job = replace(_job(node, tmp_path, candidate), source_id=node._session.snapshot().source_id)
    node._job = job
    client = _FakeSetClient(_NeverFuture())

    def release_during_discovery(timeout_sec):
        """模拟服务发现返回前自动任务取消。"""
        assert _owner_request(node, acquire=False).accepted
        return True

    client.wait_for_service = release_during_discovery
    node._set_client = client
    outcome = node._apply_to_extnav(job)
    assert outcome.state == "rejected" and not client.requests
    assert not job.application.snapshot().request_sent and not node._window.snapshot().keyframes
    node._save_dry_run_and_finalize(job)
    assert not job.lifecycle.snapshot().window_saved and not node._window.snapshot().keyframes
    assert node._window.snapshot().successful_calibrations == 0 and job.lifecycle.snapshot().outcome == "stopped_before_commit"


def test_automatic_ack_requires_matching_authoritative_status(correction_node, tmp_path):
    """自动 owner 使用既有对账确认，错 job 的状态不能升级 ACK。"""
    node = correction_node
    node.config = replace(node.config, timeouts=replace(
        node.config.timeouts, extnav_apply_seconds=0.01, extnav_reconcile_seconds=0.02,
    ))
    assert _owner_request(node).accepted
    candidate = _candidate(node)
    job = replace(_job(node, tmp_path, candidate), source_id=node._session.snapshot().source_id)
    node._job = job
    response = SimpleNamespace(accepted=True, applied=True, odin_session_id="odin-a", revision=1, message="ACK")

    def expose_status(request):
        """复制实际提交值到权威 extnav 快照。"""
        node._extnav.revision = 1
        node._extnav.correction_valid = True
        node._extnav.applied_job_id = request.job_id
        node._extnav.correction_x_m = request.correction_x_m
        node._extnav.correction_y_m = request.correction_y_m
        node._extnav.correction_yaw_rad = request.correction_yaw_rad
        node._extnav.received_monotonic = time.monotonic()

    node._set_client = _FakeSetClient(_ImmediateFuture(response), expose_status)
    outcome = node._apply_to_extnav(job)
    assert outcome.state == "applied_status" and outcome.confirmed_by_status
    node._extnav.revision = 0
    node._extnav.applied_job_id = "different-job"
    node._set_client = _FakeSetClient(_ImmediateFuture(response))
    outcome = node._apply_to_extnav(job)
    assert outcome.state == "applied_ack" and not outcome.confirmed_by_status

    # ACK 对账窗口后才到达的状态也应升级，但必须精确匹配 job 和 ACK revision。
    node._job = job
    _retire(job)
    job.application.resolve(outcome)
    job.application.record_saved(replace(
        candidate, application_state="applied_ack", saved=True,
        expected_extnav_revision=1, saved_window_revision=node._window.snapshot().revision,
    ))
    _seed_window(node, saved=job.application.snapshot().candidate)
    statuses = []
    node._status_pub = SimpleNamespace(publish=statuses.append)
    node._publish_status()
    assert job.application.snapshot().state == "applied_ack"
    node._extnav.revision = 2
    node._extnav.applied_job_id = candidate.application_job_id
    node._publish_status()
    assert job.application.snapshot().state == "applied_ack"  # 状态 revision 必须与 ACK 精确一致。
    node._extnav.revision = 1
    for flag in ("service_available", "odin_available"):
        setattr(node._extnav, flag, False)
        node._publish_status()
        assert job.application.snapshot().state == "applied_ack"
        setattr(node._extnav, flag, True)
    node._publish_status()
    assert job.application.snapshot().state == "applied_status" and job.application.snapshot().confirmed_by_status
    assert statuses[-1].application_state == statuses[-1].APPLICATION_APPLIED_STATUS
    assert statuses[-1].application_confirmed_by_status


def test_owner_start_keeps_first_next_tag_validation_and_default_window(correction_node, monkeypatch):
    """owner 只管并发；真实 Start 入口继续使用既有窗口/Tag 检查和 apply 字段。"""
    from correction_interfaces.msg import CorrectionStatus
    from correction_interfaces.srv import ClearWindow, StartCorrection

    node = correction_node
    assert _owner_request(node).accepted
    assert ("/correction_service/set_calibration_owner", [
        "correction_interfaces/srv/SetCalibrationOwner"
    ]) in node.get_service_names_and_types()
    source = node._session.snapshot().source_id
    sequence = 0

    def start(operation, tag_id):
        """携带当前实例与 CAS revision 调用 Start，不跳过服务校验。"""
        nonlocal sequence
        sequence += 1
        return node._on_start(StartCorrection.Request(
            source_id=source, sequence=sequence, operation=operation,
            expected_tag_id=tag_id, window_size=node._window.snapshot().size, apply=True,
            expected_service_instance_id=node._service_instance_id,
            expected_window_revision=node._window.snapshot().revision,
            expected_extnav_revision=node._extnav.revision,
        ), StartCorrection.Response())

    assert not start(CorrectionStatus.OPERATION_NEXT, 0).accepted
    assert not start(CorrectionStatus.OPERATION_FIRST, max(node.config.tags) + 1).accepted
    _seed_window(node, keyframes=_candidate(node).keyframes)
    assert not start(CorrectionStatus.OPERATION_FIRST, 0).accepted
    assert "相同 Tag ID" in start(CorrectionStatus.OPERATION_NEXT, 0).message
    assert "未配置 Tag" in start(CorrectionStatus.OPERATION_NEXT, max(node.config.tags) + 1).message

    def no_camera_capture():
        """测试只覆盖请求准入，不订阅传感器或启动相机。"""
        return None

    def finish_admission_test(job):
        """不执行估计或应用，也不将请求准入伪装成成功校准。"""
        _retire(job)
        job.lifecycle.capture_closed(True)

    monkeypatch.setattr(node, "_start_image_capture", no_camera_capture)
    monkeypatch.setattr(node, "_start_odometry_capture", no_camera_capture)
    monkeypatch.setattr(node, "_run_sampling_job", finish_admission_test)
    saved_window = node._window.snapshot().keyframes
    aged = replace(saved_window[0], created_monotonic=(
        time.monotonic() - node.config.window.maximum_keyframe_gap_seconds - 1.0
    ))
    _seed_window(node, keyframes=(replace(aged, tag_id=2, created_monotonic=(
        aged.created_monotonic - node.config.window.maximum_window_span_seconds - 1.0
    )), aged))
    before = (node._window.snapshot().keyframes, node._window.snapshot().revision, node._extnav)
    node._window.begin_application(_candidate(node))
    assert node._window_state_locked() == "application_unknown"
    node._window.application_confirmed()
    assert node._window_state_locked() == "two_point_limited"
    assert start(CorrectionStatus.OPERATION_NEXT, 1).accepted
    node._job.io.thread.join(timeout=2.)
    assert (node._window.snapshot().keyframes, node._window.snapshot().revision, node._extnav) == before
    assert "滑窗时间超过配置，仅告警" in (
        node.config.logging.directory / "correction_service.log"
    ).read_text()
    _seed_window(node, keyframes=(replace(saved_window[0], odin_session_id="old-session"),))
    assert "session 已失效" in start(CorrectionStatus.OPERATION_NEXT, 1).message
    _seed_window(node, keyframes=saved_window)
    sequence += 1
    response = node._on_clear_window(ClearWindow.Request(
        source_id=source, sequence=sequence,
        expected_service_instance_id=node._service_instance_id,
        expected_window_revision=node._window.snapshot().revision,
    ), ClearWindow.Response())
    assert response.accepted

    response = start(CorrectionStatus.OPERATION_FIRST, 0)
    assert response.accepted
    node._job.io.thread.join(timeout=2.0)
    assert node._job.apply_requested and node._job.source_id == source
    assert node._job.window_size == node.config.window.default_size
    assert node._session.snapshot().source_id == source and not node._window.snapshot().keyframes

    def fail_input_creation():
        """模拟订阅创建失败，不启动摄像头。"""
        raise RuntimeError("synthetic input creation failure")

    monkeypatch.setattr(node, "_start_image_capture", fail_input_creation)
    response = start(CorrectionStatus.OPERATION_FIRST, 0)
    assert not response.accepted and "synthetic input creation failure" in response.message
    assert node._job.lifecycle.snapshot().phase is JobPhase.FAILED
    assert node._job.lifecycle.snapshot().resources_released and not node._job.lifecycle.active
    assert node._job.application.snapshot().state == "rejected"
    assert _owner_request(node, acquire=False).accepted


@pytest.mark.parametrize("cancel", [
    "release", "expiry", "release_before_acquire", "release_while_other_owner",
])
def test_retired_owner_rejects_late_start_stop_and_renewal(correction_node, tmp_path, cancel):
    """owner 已完全消失仍不把迟到写当手动；取消可先于 acquire 到达。"""
    from correction_interfaces.srv import StartCorrection, StopCorrection

    node = correction_node
    source = "cancelled-owner"
    if cancel == "release_while_other_owner":
        assert _owner_request(node, source="blocking-owner").accepted
    elif cancel != "release_before_acquire":
        assert _owner_request(node, source=source).accepted
    if cancel == "expiry":
        _expire_lease(node)
    elif cancel == "release_while_other_owner":
        assert not _owner_request(node, source=source, acquire=False).accepted
        assert node._session.snapshot().source_id == "blocking-owner"
        assert _owner_request(node, source="blocking-owner", acquire=False).accepted
    else:
        assert _owner_request(node, source=source, acquire=False).accepted
    assert not node._session.snapshot().source_id
    assert not _owner_request(node, source=source).accepted
    start = StartCorrection.Request(
        source_id=source, sequence=100, operation=StartCorrection.Request.OPERATION_FIRST,
        expected_tag_id=0, window_size=node.config.window.default_size, apply=True,
        expected_service_instance_id=node._service_instance_id,
        expected_window_revision=node._window.snapshot().revision,
        expected_extnav_revision=node._extnav.revision,
    )
    assert not node._on_start(start, StartCorrection.Response()).accepted
    assert node._job is None and not node._window.snapshot().keyframes
    # 未取得下一轮 owner 的手动 job 也不会被旧来源的空 job_id Stop 误停。
    job = _job(node, tmp_path, _candidate(node))
    node._job = job
    stop = StopCorrection.Request(
        source_id=source, sequence=101, expected_service_instance_id=node._service_instance_id,
    )
    assert not node._on_stop(stop, StopCorrection.Response()).accepted
    assert job.lifecycle.active and not job.lifecycle.snapshot().user_stop and not job.io.stop_event.is_set()
    _retire(job)
    assert _owner_request(node, source="new-owner").accepted
    assert not _owner_request(node, source=source, acquire=False).accepted
    assert node._session.snapshot().source_id == "new-owner"


def test_stop_ordering_and_job_identity_do_not_cancel_new_transaction(correction_node, tmp_path):
    """Stop 先到时消费序号拦旧 Start；后续旧 job Stop 不影响新 job。"""
    from correction_interfaces.srv import StartCorrection, StopCorrection

    node = correction_node
    assert _owner_request(node).accepted
    source = node._session.snapshot().source_id
    stop = StopCorrection.Request(
        source_id=source, sequence=2, expected_service_instance_id=node._service_instance_id,
    )
    assert not node._on_stop(stop, StopCorrection.Response()).accepted
    response = node._on_start(StartCorrection.Request(
        source_id=source, sequence=1, operation=StartCorrection.Request.OPERATION_FIRST,
        expected_tag_id=0, window_size=node.config.window.default_size, apply=True,
        expected_service_instance_id=node._service_instance_id,
    ), StartCorrection.Response())
    assert not response.accepted and "乱序" in response.message
    job = replace(_job(node, tmp_path, _candidate(node)), source_id=source)
    node._job = job
    stop.sequence = 3
    stop.job_id = "previous-job"
    assert not node._on_stop(stop, StopCorrection.Response()).accepted
    assert not job.lifecycle.snapshot().user_stop and not job.io.stop_event.is_set()
    _retire(job)


def test_status_separates_latest_job_from_service_session_and_candidate(correction_node, tmp_path):
    """旧窗口的应用状态不能投影为新 job 完成，当前 session 不由最近 job 替代。"""
    from correction_service.ros_client import CorrectionPanelClient

    node = correction_node
    previous = replace(_candidate(node, saved=True), application_state="applied_status",
                       application_confirmed_by_status=True)
    _seed_window(node, keyframes=previous.keyframes, saved=previous)
    node._job = replace(_job(node, tmp_path, _candidate(node)), base_window_revision=7)
    node._job.application.reject_before_apply()
    _retire(node._job)
    node._extnav.odin_session_id = "new-session"
    statuses = []
    node._status_pub = SimpleNamespace(publish=statuses.append)
    node._publish_status()
    projected = CorrectionPanelClient._correction_status(statuses[-1])
    assert projected["service_session"] == "new-session"
    assert projected["window_session"] == projected["session"] == "odin-a"
    assert projected["job_source_id"] == node._job.source_id
    assert projected["base_window_revision"] == 7
    assert projected["window_revision"] == node._window.snapshot().revision
    assert projected["application_state"] == "rejected"
    assert not projected["application_confirmed_by_status"] and not projected["extnav_applied"]


def test_automatic_ack_alone_fails_without_undoing_applied_correction(correction_node, tmp_path):
    """自动完成必须见权威状态；后到事实可更新，但不能恢复已失败任务。"""
    from correction_service.node import _ApplicationOutcome

    node = correction_node
    assert _owner_request(node).accepted
    job = _job(node, tmp_path, _candidate(node))
    job = replace(job, source_id=node._session.snapshot().source_id, apply_requested=True)
    job.application.mark_sent()
    node._job = job
    node._apply_to_extnav = lambda *_args: _ApplicationOutcome("applied_ack", 1, "ACK")
    results = []
    node._result_pub = SimpleNamespace(publish=results.append)
    node._apply_and_finalize(job)
    assert job.lifecycle.snapshot().phase is JobPhase.FAILED
    assert job.application.snapshot().state == "applied_ack" and not job.application.snapshot().confirmed_by_status
    assert job.lifecycle.snapshot().window_saved and not results[-1].success
    assert _owner_request(node, acquire=False).accepted
    node._extnav.correction_valid = True
    node._extnav.revision = 1
    saved = job.application.snapshot().require_candidate()
    node._extnav.applied_job_id = saved.application_job_id
    node._extnav.correction_x_m = saved.x_m
    node._extnav.correction_y_m = saved.y_m
    node._extnav.correction_yaw_rad = saved.yaw_rad
    node._publish_status()
    assert job.application.snapshot().confirmed_by_status
    assert job.lifecycle.snapshot().phase is JobPhase.FAILED and not results[-1].success
    assert node._extnav.correction_valid and node._extnav.revision == 1


@pytest.mark.parametrize("failure", ["status_unavailable", "unavailable", "discovery_error", "send_error"])
@pytest.mark.parametrize("retrying_unknown", [False, True])
def test_application_service_failure_finishes_job_and_preserves_unknown(
    correction_node, tmp_path, failure, retrying_unknown,
):
    """服务故障必须结束 job；发送异常或旧 unknown 不能伪装成确定未应用。"""

    node = correction_node
    assert _owner_request(node).accepted
    candidate = _candidate(node)
    job = _job(node, tmp_path, candidate, retrying_unknown=retrying_unknown)
    job = replace(job, source_id=node._session.snapshot().source_id, apply_requested=True)
    node._job = job
    _seed_window(node, keyframes=candidate.keyframes, saved=replace(candidate, saved=True))
    if retrying_unknown:
        node._window.begin_application(replace(candidate, application_state="unknown"))
    old_window = node._window.snapshot().keyframes
    old_saved = node._window.snapshot().saved
    active_extnav = node._extnav
    if failure == "status_unavailable":
        node._extnav.service_available = False
    results = []
    node._result_pub = SimpleNamespace(publish=results.append)
    client = _FakeSetClient(_NeverFuture())

    def discover(timeout_sec):
        """模拟发现失败或抛异常，不连接外部服务。"""
        if failure == "discovery_error":
            raise RuntimeError("synthetic discovery failure")
        return failure != "unavailable"

    def send(request):
        """模拟发送异常；不能保证远端从未收到请求。"""
        client.requests.append(request)
        raise RuntimeError("synthetic send failure")

    client.wait_for_service = discover
    client.call_async = send
    node._set_client = client
    node._apply_and_finalize(job)

    expected_state = "unknown" if retrying_unknown or failure == "send_error" else "rejected"
    facts = job.lifecycle.snapshot()
    assert not job.lifecycle.active and facts.phase is JobPhase.FAILED
    assert job.application.snapshot().state == expected_state
    assert not results[-1].success and facts.resources_released
    assert not facts.window_saved and node._window.snapshot().keyframes is old_window
    assert node._window.snapshot().saved is old_saved and node._extnav is active_extnav
    assert node._window.snapshot().successful_calibrations == 0 and node._window.snapshot().revision == 0
    assert (node._window.snapshot().pending is not None) == (expected_state == "unknown")
    assert bool(client.requests) == (failure == "send_error")
    assert _owner_request(node, acquire=False).accepted
    assert not node._session.snapshot().source_id


@pytest.mark.parametrize(
    "target_id,marker_ids,pose_state,accepted,reason",
    [
        (0, (0, 1, 9), "valid", True, ""),
        (1, (9, 0, 1), "valid", True, ""),
        (0, (1, 9), "missing", False, "但预期 Tag 0"),
        (0, (0, 9), "missing", False, "PnP 求解失败"),
        (0, (0, 9), "poor", False, "重投影 RMS"),
    ],
)
def test_sampling_uses_only_requested_tag(
    correction_node, tmp_path, monkeypatch,
    target_id, marker_ids, pose_state, accepted, reason,
) -> None:
    """其他已配置/未知ID不阻塞目标；目标缺失、PnP失败和质量差仍拒绝。"""
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image
    from correction_service.detector import DetectionBatch, PoseDetection
    from correction_service.geometry import configured_tag_from_standard, world_tag_transform

    node = correction_node
    tag = node.config.tags[target_id]
    job = replace(
        _job(node, tmp_path, _candidate(node)), expected_tag_id=target_id,
        sampling=SamplingRun(target_id, node.config.quality, node.config.keyframe),
    )
    odometry = Odometry()
    odometry.header.frame_id, odometry.child_frame_id = "odom", "fcu"
    stamp_ns = node.get_clock().now().nanoseconds
    odometry.header.stamp.sec, odometry.header.stamp.nanosec = divmod(stamp_ns, 10**9)
    odometry.pose.pose.position.z = 1.0
    odometry.pose.pose.orientation.w = 1.0
    node._synchronizer._capture.add(serialize_message(odometry), stamp_ns, time.monotonic())
    odin_from_fcu = np.eye(4)
    odin_from_fcu[2, 3] = 1.0
    camera_from_tag = (
        np.linalg.inv(odin_from_fcu @ node.config.t_fcu_camera)
        @ world_tag_transform(tag) @ np.linalg.inv(configured_tag_from_standard())
    )
    detection = PoseDetection(
        target_id, camera_from_tag,
        node.config.detection.max_reprojection_error_px + 1.0 if pose_state == "poor" else 0.1,
        np.zeros((4, 2)),
    )
    seen_tags = {}

    def detect(gray, tags):
        """仅替代像素解码；后续真实同步、几何与样本入库路径照常执行。"""
        seen_tags.update(tags)
        return DetectionBatch(marker_ids, () if pose_state == "missing" else (detection,), 1.0)

    monkeypatch.setattr(node, "_detector", SimpleNamespace(detect=detect))
    width = round(node.config.camera.width * node.config.detection.image_scale)
    height = round(node.config.camera.height * node.config.detection.image_scale)
    image = Image(
        height=height, width=width, encoding="mono8", step=width,
        data=bytes(width * height),
    )
    node._process_image(job, image, stamp_ns)
    assert job.samples_accepted == int(accepted)
    assert job.samples_rejected == int(not accepted)
    assert seen_tags == {target_id: tag}
    progress = job.sampling.snapshot()
    assert progress.frames_processed == 1 and progress.detections_total == len(marker_ids)
    quality = progress.quality
    assert quality.processing_time_ms == 1.0
    assert quality.window_samples == int(accepted)
    assert quality.capture_end_ns == (stamp_ns if accepted else 0)
    if accepted:
        assert progress.detected_tag_id == target_id
    else:
        assert reason in job.message


def test_route_upload_waits_for_real_cache_and_live_status(correction_node, monkeypatch):
    """隔离域运行实际 ConfigureTags 与地面客户端。航点发送端只接收内存对象。"""
    from correction_service.config import parse_tag_csv
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node

    from ground_station_core import ros_controller
    from ground_station_core.command_transport import CommandEndpoints, ServiceEndpoint
    from ground_station_core.models import FlightMode, VehicleSnapshot
    from ground_station_core.waypoint_io import load_route_file
    from guided_interfaces.msg import Waypoint as RosWaypoint
    from guided_interfaces.srv import ExecuteWaypoints

    server = correction_node
    client = Node("test_route_cache_client", context=server.context)
    executor = SingleThreadedExecutor(context=server.context)
    executor.add_node(server)
    executor.add_node(client)
    monkeypatch.setattr(ros_controller, "HARDWARE_DOMAIN_ID", 226)
    controller = ros_controller.GroundStationRosController(source_id="test-route")
    monkeypatch.setattr(ros_controller.RosSession, "domain_id", 226)
    controller.enable_control()
    controller._state._snapshot = VehicleSnapshot(
        interface_version=ros_controller.INTERFACE_VERSION, onboard_available=True,
        connected=True, armed=True, control_authority=True, lease_generation=41, lease_owner="test-route",
        lease_client_instance=controller.client_instance, lease_grant_sequence=controller._lease.next_sequence(),
        lease_active=True, active_mode=FlightMode.HOVER, local_position_valid=True,
        thrust_mode_verified=True,
    )
    path = server.config.config_dir / "tag_pose.csv"
    route = load_route_file(PROJECT_ROOT / "examples/route-with-tags.csv")
    sent = []

    def store_only(request):
        sent.append((request, parse_tag_csv(path.read_text()), server.config.tags))
        return object()

    waypoints = SimpleNamespace(service_is_ready=lambda: True, call_async=store_only)
    transport = controller._command_transport(CommandEndpoints(
        node=client, waypoints=ServiceEndpoint(waypoints, ExecuteWaypoints.Request),
        waypoint_type=RosWaypoint,
    ))
    try:
        revision = server._window.snapshot().revision
        for _ in range(2):
            ticket = controller.request_waypoints(route.waypoints, route_tags=route.tags)
            transport.send_one()
            assert ticket not in transport.pending_deadlines() and transport.uploading_tags
            deadline = time.monotonic() + 8
            while transport.uploading_tags and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.02)
                controller._state._last_status_time = time.monotonic()
                transport.send_one()
            assert ticket in transport.pending_deadlines(), controller.results_after(0)
            request, disk, live = sent[-1]
            assert request.sequence == ticket and len(request.waypoints) == 6
            assert disk == live and set(live) == {0, 2, 4}
            assert live[4].yaw_rad == pytest.approx(math.pi / 2)
            assert live[4].size_m == pytest.approx(.18)
            assert server._window.snapshot().revision == revision + 1
        assert len(sent) == 2
    finally:
        executor.shutdown()
        client.destroy_node()
