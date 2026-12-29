"""校准任务生命周期的纯事件回放，不启动节点、相机、线程或 Qt。"""

from dataclasses import FrozenInstanceError

import pytest

from correction_service.application import ApplicationOutcome
from correction_service.calibration_job import JobLifecycle, JobPhase, StopEffect, UserStopped


def test_capture_counts_release_and_commit_are_independent():
    """已收敛、已释放和已保存是三个不同的事实。"""
    run = JobLifecycle("启动相机")
    first = run.snapshot()
    run.received_frame()
    run.camera_ready()
    run.rejected_sample("未见目标")
    run.received_frame()
    run.accepted_sample()
    assert run.snapshot().message == "未见目标"
    run.quality_published("稳定")
    capture = run.snapshot()
    assert (capture.frames_received, capture.samples_accepted, capture.samples_rejected) == (2, 1, 1)
    assert capture.phase is JobPhase.SAMPLING and capture.message == "稳定"
    run.converged()
    assert run.snapshot().phase is JobPhase.CONVERGED
    run.releasing_capture("")
    assert run.active and run.snapshot().phase is JobPhase.STOPPING
    assert not run.snapshot().resources_released
    run.capture_closed(True)
    assert run.snapshot().resources_released and not run.snapshot().window_saved
    run.window_committed()
    run.dry_run_saved()
    run.finish(now=5., success=True, message="done")
    done = run.snapshot()
    assert done.window_saved and done.outcome == "saved_unapplied"
    assert done.finished_monotonic == 5. and not run.active and not done.last_error
    assert run.request_stop("late", request_sent=False) is StopEffect.IGNORE
    assert run.snapshot() == done and first.phase is JobPhase.STARTING
    with pytest.raises(FrozenInstanceError):
        first.message = "覆盖历史"


def test_failure_precedes_an_earlier_stop_and_later_faults():
    """首个异步错误继续优先，后续失败不能替换诊断或重复唤醒。"""
    run = JobLifecycle()
    assert run.request_stop("stop", request_sent=False) is StopEffect.SIGNAL
    assert run.snapshot().user_stop and run.snapshot().phase is JobPhase.STOPPING
    with pytest.raises(UserStopped):
        run.check_interruption(request_sent=False)
    assert run.fail("raw fault") and not run.fail("late fault")
    assert run.snapshot().last_error == "raw fault"
    with pytest.raises(RuntimeError, match="raw fault"):
        run.check_interruption(request_sent=True)
    run.finish(now=3., success=False, message="release failed")
    assert run.snapshot().outcome == "failed" and run.snapshot().failure_reason == "raw fault"
    assert run.snapshot().last_error == "release failed"


@pytest.mark.parametrize("saved", [False, True])
def test_pre_send_cancellation_preserves_its_specific_outcome(saved):
    run = JobLifecycle()
    run.request_stop("stop", request_sent=False)
    if saved:
        run.cancelled_saved_application()
    else:
        run.cancelled_before_commit()
    run.capture_closed(False)
    run.finish(now=5., success=False, message="stop")
    assert run.snapshot().outcome == ("stopped_before_apply" if saved else "stopped_before_commit")
    assert not run.snapshot().window_saved and not run.snapshot().resources_released


@pytest.mark.parametrize("automatic", [False, True])
def test_stop_after_send_and_late_status_do_not_rewrite_task_success(automatic):
    """已发请求继续对账，迟到状态可以补充普通 ACK 但不能恢复自动失败。"""
    run = JobLifecycle()
    run.capture_closed(True)
    run.applying()
    assert run.request_stop("stop", request_sent=True) is StopEffect.RECONCILE
    assert run.active and run.snapshot().phase is JobPhase.APPLYING and run.snapshot().user_stop
    run.check_interruption(request_sent=True)
    run.window_committed()
    completion = ApplicationOutcome("applied_ack", 6, "ACK").completion(automatic=automatic)
    run.application_completed(completion)
    run.finish(now=10., success=completion.success, message=completion.message)
    prior = run.snapshot()
    run.confirmed_late()
    after = run.snapshot()
    assert not run.active and after.window_saved and after.resources_released
    assert after.phase is (JobPhase.FAILED if automatic else JobPhase.SUCCEEDED)
    assert after.outcome == ("applied_ack_without_status" if automatic else "applied_status")
    assert after.last_error == prior.last_error and after.finished_monotonic == prior.finished_monotonic
