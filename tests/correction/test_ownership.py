"""K1：捕获隔离机载独占失败或取消后的清理请求，按指定顺序交给真实校准回调。"""

import time

import pytest
from correction_interfaces.srv import SetCalibrationOwner, StartCorrection, StopCorrection

from tests.support.avoidance_node import avoidance_node
from tests.support.calibration_node import calibration_node, execute, point
from tests.support.correction_node import correction_node

pytestmark = pytest.mark.integration


@pytest.mark.parametrize("release_first", [False, True], ids=["stop-first", "release-first"])
def test_k1_rejected_claim_leaves_manual_job_running(
    correction_node, monkeypatch, release_first, request,
):
    """申请前手动采样抢先启动，自动清理不得停止其他来源的任务。"""
    # 校准节点初始化可能长于虚构飞控的租约，待它就绪再启动心跳。
    h, node = request.getfixturevalue("calibration_node"), correction_node
    h.calibration.service_instance_id = node._service_instance_id
    # 两个节点位于不同 ROS 域，只传递本次捕获的请求。保留真实准入，关闭采集和估计。
    monkeypatch.setattr(node, "_start_image_capture", lambda: None)
    monkeypatch.setattr(node, "_start_odometry_capture", lambda: None)
    monkeypatch.setattr(node, "_run_sampling_job", lambda job: None)

    def claim(acquire, response):
        """在机载最后一次空闲检查与服务处理申请之间插入手动作业。"""
        assert acquire.source_id and acquire.expected_service_instance_id == node._service_instance_id
        # 在手动准入前提供与夹具同会话的新鲜虚构导航状态。
        node._extnav.received_monotonic = time.monotonic()
        manual = node._on_start(StartCorrection.Request(
            source_id="manual", sequence=1, operation=StartCorrection.Request.OPERATION_FIRST,
            expected_tag_id=0, window_size=node._window.snapshot().size,
            expected_service_instance_id=node._service_instance_id,
        ), StartCorrection.Response())
        assert manual.accepted, manual.message
        node._job.lifecycle.camera_ready()
        rejection = node._on_set_calibration_owner(acquire, response)
        assert not rejection.accepted and not node._session.snapshot().source_id
        return rejection

    h.claim_calibration = claim
    assert execute(h, [point()]).accepted
    h.until(lambda: h.land_calls
            and h.status[-1].control_mode == h.status[-1].MODE_LAND
            and any(r.final and r.command == "waypoints" and r.status == r.STATUS_FAILED for r in h.results))
    # 异步释放可能晚于终态到达。
    h.until(lambda: any(not r.acquire for r in h.owner_requests))
    h.spin(.2)
    assert not h.starts and not h.clears
    job = node._job
    assert job.lifecycle.active and job.source_id == "manual" and not job.io.stop_event.is_set()
    acquire, *releases = h.owner_requests
    assert acquire.acquire and all(not r.acquire for r in releases)
    assert all(r.source_id == acquire.source_id for r in releases + h.stops)
    print(f"K1 Stop={len(h.stops)}, Release={len(releases)}, {release_first=}")
    # Stop 与 Release 是两个独立服务。固定两种到达顺序，不推断现场调度顺序。
    for request_msg in (releases + h.stops if release_first else h.stops + releases):
        if isinstance(request_msg, StopCorrection.Request):
            node._on_stop(request_msg, StopCorrection.Response())
        else:
            assert node._on_set_calibration_owner(request_msg, SetCalibrationOwner.Response()).accepted
    assert node._job is job and job.lifecycle.active
    assert (job.lifecycle.snapshot().user_stop, job.io.stop_event.is_set()) == (False, False)
    assert not h.stops and len(releases) == 1

    # 手动面板仍可显式停止本轮活动任务。
    manual_stop = StopCorrection.Request(
        source_id="manual", sequence=2, expected_service_instance_id=node._service_instance_id,
    )
    assert node._on_stop(manual_stop, StopCorrection.Response()).accepted
    assert job.lifecycle.snapshot().user_stop and job.io.stop_event.is_set()


@pytest.mark.parametrize("lost_reply,mode_change", [
    (SetCalibrationOwner, False), (StartCorrection, False), (StartCorrection, True),
], ids=["claim", "start", "start-mode"])
def test_k1_cancellation_without_job_id_releases_only_its_source(
    correction_node, monkeypatch, lost_reply, mode_change, request,
):
    """独占或启动响应丢失时，用同源释放拦截迟到申请或停止已启动的任务。"""
    from correction_interfaces.srv import ClearWindow
    from guided_interfaces.srv import FlightCommand

    h, node = request.getfixturevalue("calibration_node"), correction_node
    h.calibration.service_instance_id = node._service_instance_id
    service = next(s for s in h.node.services if s.srv_type is lost_reply)
    monkeypatch.setattr(service, "send_response", lambda *args: None)
    assert execute(h, [point()]).accepted
    h.until(lambda: h.owner_requests if lost_reply is SetCalibrationOwner else h.starts)
    if mode_change:
        h.state.mode = "LOITER"
        h.until(lambda: not h.status[-1].calibration_active)
    else:
        assert h.command(FlightCommand.Request.COMMAND_HOVER).accepted
    h.until(lambda: any(not r.acquire for r in h.owner_requests))
    h.spin(.2)
    acquire, release = h.owner_requests
    assert acquire.acquire and not release.acquire and acquire.source_id == release.source_id
    assert not h.stops and not h.land_calls

    if lost_reply is SetCalibrationOwner:
        assert not h.clears and not h.starts
        assert node._on_set_calibration_owner(release, SetCalibrationOwner.Response()).accepted
        assert not node._on_set_calibration_owner(acquire, SetCalibrationOwner.Response()).accepted
        assert not node._session.snapshot().source_id
        return

    # 将启动请求交给实际服务再释放，确认即便自动端没有 job ID 也能取消自己的作业。
    monkeypatch.setattr(node, "_start_image_capture", lambda: None)
    monkeypatch.setattr(node, "_start_odometry_capture", lambda: None)
    monkeypatch.setattr(node, "_run_sampling_job", lambda job: None)
    assert node._on_set_calibration_owner(acquire, SetCalibrationOwner.Response()).accepted
    clear, = h.clears
    start, = h.starts
    assert node._on_clear_window(clear, ClearWindow.Response()).accepted
    node._extnav.received_monotonic = time.monotonic()
    assert node._on_start(start, StartCorrection.Response()).accepted
    job = node._job
    assert job.source_id == release.source_id and not job.io.stop_event.is_set()
    assert node._on_set_calibration_owner(release, SetCalibrationOwner.Response()).accepted
    assert job.io.stop_event.is_set() and job.lifecycle.snapshot().user_stop
