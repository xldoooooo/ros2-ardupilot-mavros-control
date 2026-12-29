"""在合成时钟和冻结候选上验证服务端校准状态迁移，无需 ROS、相机和线程。"""

from dataclasses import FrozenInstanceError, replace

import pytest

from correction_service.application import ApplicationAttempt, ApplicationOutcome, ExtnavSnapshot
from correction_service.calibration_session import CalibrationSession, OwnerSnapshot
from correction_service.calibration_window import CalibrationWindow, WindowSnapshot
from correction_service.config import load_config
from correction_service.window import CalibrationKeyframe, RegistrationResult, WindowCandidate
from tests.support.correction_node import CONFIG_DIR


@pytest.fixture
def candidate():
    """一个已通过质量门、尚未写入窗口的首次标定。"""
    frame = CalibrationKeyframe(
        tag_id=3, world_x_m=1., world_y_m=2., odin_x_m=.9, odin_y_m=1.8,
        capture_start_ns=1, capture_end_ns=3_000_000_001, created_monotonic=10., created_ros_ns=4,
        samples_accepted=30, samples_rejected=1, independent_blocks=10, position_std_m=.01,
        effective_sigma_m=.012, reprojection_error_px=.2, odom_match_error_ms=1.,
        max_sync_motion_error_m=.001, correction_tilt_rad=.02, single_tag_yaw_rad=0.,
        odom_time_source="header", odin_session_id="A", config_fingerprint="config",
        source_job_id="first",
    )
    return WindowCandidate(
        keyframes=(frame,), x_m=.1, y_m=.2, yaw_rad=0., stage="rough_single_tag",
        odin_session_id="A", config_fingerprint="config", source_job_id="first",
        application_job_id="first-apply", base_window_revision=0, expected_extnav_revision=7,
        created_monotonic=10., created_ros_ns=4, valid=True, quality_reason="ok",
        position_std_m=.012, yaw_std_rad=.01, correction_tilt_rad=.02,
        reprojection_error_px=.2, odom_match_error_ms=1., odom_time_source="header",
        registration=RegistrationResult(True, "ok", .1, .2, 0.),
    )


def test_window_checks_revision_before_freshness_session_and_config(candidate, monkeypatch):
    """提交失败不消费旧版本，外部对账版本与窗口版本保持独立。"""
    monkeypatch.setattr("time.monotonic", lambda: 12.)
    extnav = ExtnavSnapshot(
        interface_version="2.0", received_monotonic=10., service_available=True,
        odin_available=True, odin_session_id="A", revision=7,
    )
    window = CalibrationWindow(WindowSnapshot(5))
    initial = window.snapshot()
    options = dict(
        base_revision=0, odin_session_id="A", config_fingerprint="config",
        extnav=extnav, max_age_s=2., application_state="not_requested", extnav_revision=None,
    )
    for conflict, error in [
        (dict(base_revision=1, max_age_s=1.), "window revision"),
        (dict(max_age_s=1., odin_session_id="B"), "过期"),
        (dict(odin_session_id="B", config_fingerprint="other"), "Odin session"),
        (dict(config_fingerprint="other"), "配置指纹"),
    ]:
        with pytest.raises(RuntimeError, match=error):
            window.commit(candidate, **(options | conflict))
        assert window.snapshot() is initial
    saved = window.commit(candidate, **options)
    committed = window.snapshot()
    assert committed.revision == committed.successful_calibrations == saved.saved_window_revision == 1
    assert committed.saved is saved and committed.keyframes == candidate.keyframes
    assert saved.expected_extnav_revision == 7 and committed.state() == "rough"
    assert initial.state() == "empty" and not initial.revision
    with pytest.raises(FrozenInstanceError):
        committed.revision = 2
    assert window.invalidate("clear")
    assert not window.invalidate("empty")
    assert window.snapshot() == WindowSnapshot(5, revision=3, message="empty")


def test_window_pending_and_saved_have_distinct_lifetimes(candidate):
    """临时候选未决或拒绝不能覆盖上次保存，应用已保存候选只更新记录。"""
    saved = replace(candidate, saved=True, saved_window_revision=2)
    original = WindowSnapshot(5, 2, 1, candidate.keyframes, saved)
    window = CalibrationWindow(original)
    pending = replace(candidate, application_job_id="next", application_state="pending")
    window.begin_application(pending)
    assert window.snapshot().state() == "application_unknown"
    assert window.snapshot().current_candidate() is pending
    window.application_unknown(pending)
    assert window.snapshot().saved is saved
    assert window.snapshot().pending.application_state == "unknown"
    window.application_rejected()
    assert window.snapshot() == original
    window.begin_application(saved)
    window.application_rejected()
    assert window.snapshot().saved.application_state == "rejected"
    window.begin_application(saved)
    confirmed = window.confirm_saved(replace(saved, application_state="applied_ack"), 8)
    assert window.snapshot().pending is saved
    window.application_confirmed()
    assert confirmed.expected_extnav_revision == 8
    assert window.snapshot() == replace(original, saved=confirmed)
    window.confirm_by_status(pending)
    assert window.snapshot().saved is confirmed
    late = replace(confirmed, application_state="applied_status", application_confirmed_by_status=True)
    window.confirm_by_status(late)
    assert window.snapshot() == replace(original, saved=late)


def test_window_time_warnings_are_deduplicated_without_rejecting_sampling(candidate, monkeypatch):
    """间隔、跨度仅告警，切换告警组合时重新提示。"""
    settings = replace(
        load_config(CONFIG_DIR).window, maximum_keyframe_gap_seconds=2., maximum_window_span_seconds=5.,
    )
    frame, = candidate.keyframes
    state = WindowSnapshot(5, keyframes=(frame, replace(frame, tag_id=4, created_monotonic=1.)))
    window = CalibrationWindow(state)
    monkeypatch.setattr("time.monotonic", lambda: 12.)
    assert window.time_warning(settings) == (2., 9.)
    assert window.time_warning(settings) is None
    monkeypatch.setattr("time.monotonic", lambda: 13.)
    assert window.time_warning(settings) == (3., 9.)
    assert window.snapshot() is state and state.state() == "two_point_limited"
    options = dict(first=False, odin_session_id="A", size=5, maximum_size=6, tag_id=2, configured=True)
    assert state.sampling_rejection(**options) == ""
    assert "首次" in state.sampling_rejection(**(options | dict(first=True, odin_session_id="B")))
    assert "锁定" in state.sampling_rejection(**(options | dict(size=4, tag_id=3)))
    assert "相同 Tag" in state.sampling_rejection(**(options | dict(tag_id=3)))


@pytest.mark.parametrize("retry, failure_state", [(False, "rejected"), (True, "unknown")])
def test_application_rechecks_after_discovery(candidate, monkeypatch, retry, failure_state):
    """发现服务前后分别核对 CAS，未发送本次请求不能推翻未知的历史提交。"""
    monkeypatch.setattr("time.monotonic", lambda: 12.)
    extnav = ExtnavSnapshot(
        interface_version="2.0", received_monotonic=10., service_available=True,
        odin_available=True, odin_session_id="A", revision=7,
    )
    attempt = ApplicationAttempt.for_saved(candidate, revision=7, retrying_unknown=retry)
    initial = attempt.snapshot()
    assert initial.increment_window_on_apply and not initial.request_sent
    pending = attempt.begin()
    assert pending.application_state == "pending"
    check = attempt.snapshot()
    assert check.before_discovery(extnav, 2.) is None
    conflict = check.before_discovery(replace(extnav, revision=8), 2.)
    assert conflict.state == failure_state and conflict.revision == 8 and "CAS" in conflict.message
    assert check.before_send(extnav, 2., stopped=False, window_changed=False) is None
    stopped = check.before_send(extnav, 1., stopped=True, window_changed=True)
    assert stopped.state == failure_state and "停止" in stopped.message and stopped.revision == 7
    changed = check.before_send(extnav, 2., stopped=False, window_changed=True)
    assert changed.state == failure_state and "window" in changed.message
    attempt.mark_sent()
    assert attempt.snapshot().request_sent and not initial.request_sent
    assert attempt.snapshot().before_send(extnav, 2., stopped=True, window_changed=False) is None


def test_application_late_confirmation_keeps_ack_and_saved_baseline(candidate, monkeypatch):
    """保存后到达的同一 ACK 版本可补足证据，旧快照和保存版本保持不变。"""
    monkeypatch.setattr("time.monotonic", lambda: 12.)
    saved = replace(candidate, saved=True, saved_window_revision=3)
    attempt = ApplicationAttempt.for_saved(saved, revision=7, retrying_unknown=False)
    assert not attempt.snapshot().increment_window_on_apply
    attempt.begin()
    attempt.mark_sent()
    acknowledged = attempt.resolve(ApplicationOutcome("applied_ack", 8, "ok"))
    attempt.record_saved(replace(acknowledged, expected_extnav_revision=8))
    ack = attempt.snapshot()
    assert ack.applied() and not ack.confirmed_by_status
    status = ExtnavSnapshot(
        interface_version="2.0", received_monotonic=10., service_available=True, odin_available=True,
        odin_session_id="A", revision=8, correction_valid=True, applied_job_id=saved.application_job_id,
        correction_x_m=saved.x_m, correction_y_m=saved.y_m, correction_yaw_rad=saved.yaw_rad,
    )
    for change in (dict(revision=9), dict(correction_x_m=.3), dict(received_monotonic=9.99)):
        assert attempt.confirm_late(replace(status, **change), base_revision=7, max_age_s=2.) is None
        assert attempt.snapshot() is ack
    confirmed = attempt.confirm_late(status, base_revision=7, max_age_s=2.)
    assert confirmed.saved_window_revision == 3 and confirmed.expected_extnav_revision == 8
    assert confirmed.application_confirmed_by_status and confirmed.application_state == "applied_status"
    assert attempt.snapshot().confirmed_by_status and not ack.confirmed_by_status
    assert attempt.confirm_late(status, base_revision=7, max_age_s=2.) is None


@pytest.mark.parametrize("state,automatic,success,outcome", [
    ("applied_ack", False, True, "applied_ack"),
    ("applied_ack", True, False, "applied_ack_without_status"),
    ("applied_status", True, True, "applied_status"),
    ("rejected", False, False, "application_rejected"),
    ("unknown", True, False, "application_unknown"),
])
def test_job_completion_keeps_application_evidence(state, automatic, success, outcome):
    """自动任务只收到 ACK 或本地提交失败时，已应用事实与任务成功相互独立。"""
    evidence = ApplicationOutcome(state, 8, "extnav", confirmed_by_status=state == "applied_status")
    result = evidence.completion(automatic=automatic)
    assert (result.success, result.outcome) == (success, outcome)
    if outcome == "applied_ack_without_status":
        assert "不能据 ACK 继续飞行" in result.message
    else:
        assert result.message == "extnav"
    if state.startswith("applied_"):
        failure = evidence.commit_failure("窗口冲突")
        assert not failure.success and failure.outcome == "applied_but_window_commit_failed"
        assert failure.message == "extnav；但本地窗口保存失败：窗口冲突"
        assert (evidence.state, evidence.revision) == (state, 8)


def test_session_renewal_expiry_and_release_do_not_revive_old_sources(monkeypatch):
    """尚未退出的任务保持独占，退休来源仍属于自动任务，不能再作为手动来源写入。"""
    session = CalibrationSession(15.)
    monkeypatch.setattr("time.monotonic", lambda: 100.)
    assert session.prepare_change("auto", acquire=True, instance_matches=True) == ""
    assert "活动 job" in session.acquire("auto", blocked=True)
    assert session.snapshot() == OwnerSnapshot()
    assert session.acquire("auto", blocked=False) == ""
    assert session.snapshot() == OwnerSnapshot("auto")
    session.renew()
    first = session.snapshot()
    assert first.deadline == 115. and not session.release_due()
    assert session.accept_write("auto", 1)[0]
    assert not session.accept_write("manual", 1)[0]
    assert session.last_sequence("manual") is None
    monkeypatch.setattr("time.monotonic", lambda: 110.)
    assert session.prepare_change("auto", acquire=True, instance_matches=True) == ""
    session.renew()
    assert session.snapshot().deadline == 125. and first.deadline == 115.
    monkeypatch.setattr("time.monotonic", lambda: 125.)
    assert session.release_due() and session.begin_release()
    assert not session.begin_release() and session.release_due()
    assert session.snapshot() == OwnerSnapshot("auto", 125., True)
    assert not session.accept_write("auto", 2)[0] and session.last_sequence("auto") == 1
    session.finish_release()
    assert not session.release_due() and session.snapshot() == OwnerSnapshot()
    assert session.is_automatic("auto") and not session.is_automatic("manual")
    assert session.accept_write("manual", 1)[0] and not session.accept_write("auto", 2)[0]


def test_session_out_of_order_release_only_retires_its_source():
    """另一来源的取消先到也必须阻止迟到申请，错误实例无权退休来源。"""
    session = CalibrationSession(15.)
    assert session.prepare_change("first", acquire=True, instance_matches=True) == ""
    assert session.acquire("first", blocked=False) == ""
    session.renew()
    first = session.snapshot()
    assert "独占" in session.prepare_change("late", acquire=False, instance_matches=True)
    assert "instance" in session.prepare_change("fresh", acquire=False, instance_matches=False)
    assert session.snapshot() == first
    assert session.begin_release()
    session.finish_release()
    assert "不能恢复" in session.prepare_change("late", acquire=True, instance_matches=True)
    assert session.prepare_change("fresh", acquire=True, instance_matches=True) == ""
    assert session.is_automatic("late") and not session.is_automatic("fresh")


def test_session_replay_check_consumes_sequences_per_trimmed_source():
    """无效或重复序号均不前移，互相独立的面板可以从同一序号开始。"""
    session = CalibrationSession(15.)
    assert not session.accept_write(" ", 1)[0]
    assert not session.accept_write("manual", 0)[0]
    assert session.last_sequence("manual") is None
    assert session.accept_write(" manual ", 5)[0]
    for number in (4, 5):
        assert not session.accept_write("manual", number)[0]
        assert session.last_sequence("manual") == 5
    assert session.accept_write("other", 5)[0]
    assert session.accept_write("manual", 6)[0]
