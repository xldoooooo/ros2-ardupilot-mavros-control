"""K4：私有 DDS 域内阻塞服务发现，核验面板关闭与实际发送的顺序。"""

import threading
from concurrent.futures import Future

import pytest
from correction_interfaces.srv import ApplySavedCorrection, ConfigureTags
from correction_service.ros_client import CorrectionPanelClient
from rclpy.client import Client

pytestmark = pytest.mark.integration


def test_closing_panel_cancels_discovering_and_queued_requests(monkeypatch):
    """关闭后发现才返回，取消尚未发送的写入和查询，重开不消费旧请求。"""
    client = CorrectionPanelClient(domain_id=225)
    discovering, unblock, submitted = threading.Event(), threading.Event(), threading.Event()
    sent, errors = [], []

    def discover(_client, timeout_sec):
        """让服务发现在 close 的等待上限之后才返回。"""
        discovering.set()
        return unblock.wait(timeout=10)

    def send(_client, request):
        """只记录实际调用，不向外部服务提交。"""
        sent.append(request)
        submitted.set()
        return Future()

    def receive(_payload, error):
        """每个未发送请求必须获得一次取消通知。"""
        errors.append(error)

    monkeypatch.setattr(Client, "wait_for_service", discover)
    monkeypatch.setattr(Client, "call_async", send)
    client.request_apply_saved("instance", 0, 0, receive)
    worker = client._thread
    try:
        assert discovering.wait(timeout=10), client.status()
        client.request_clear("instance", 0, receive)
        client.request_tags(callback=receive)
        client.request_tags(save=True, csv="edit", callback=receive)
        client.close()
        retained = client._thread
    finally:
        unblock.set()
        worker.join(timeout=10)
    assert not worker.is_alive()
    assert not sent
    assert retained is worker
    assert len(errors) == 4 and all("未发送" in error for error in errors)
    client.request_clear("instance", 0, receive)
    assert len(errors) == 5 and "未发送" in errors[-1]
    client.start()
    try:
        client.request_tags()
        assert submitted.wait(timeout=10), client.status()
    finally:
        client.close()
    request, = sent
    assert isinstance(request, ConfigureTags.Request) and not request.save


@pytest.mark.parametrize("stage,expected", [("discover", "未发送"), ("submit", "未知")])
def test_closing_panel_reports_error_for_dequeued_command(monkeypatch, stage, expected):
    """出队后发现或提交异常，关闭也应恰好一次说明请求是否有机会到达。"""
    client = CorrectionPanelClient(domain_id=225)
    entered, errors = threading.Event(), []

    def discover(_client, timeout_sec):
        """连接关闭打断发现，服务从未收到此次请求。"""
        if stage == "discover":
            entered.set()
            assert client._stop_requested.wait(timeout=10)
            raise RuntimeError("discovery interrupted")
        return True

    def send(_client, request):
        """提交本身抛错，不能宣称远端没收到。"""
        entered.set()
        raise RuntimeError("submit interrupted")

    monkeypatch.setattr(Client, "wait_for_service", discover)
    monkeypatch.setattr(Client, "call_async", send)
    client.request_clear("instance", 0, lambda _payload, error: errors.append(error))
    try:
        assert entered.wait(timeout=10), client.status()
    finally:
        client.close()
    assert len(errors) == 1 and expected in errors[0]


@pytest.mark.parametrize("received", [False, True], ids=["pending", "ack"])
def test_closing_panel_does_not_cancel_submitted_remote_job(monkeypatch, received):
    """申请已发，关闭不能额外发 Stop、重复回执或误报为未发送。"""
    client = CorrectionPanelClient(domain_id=225)
    submitted = threading.Event()
    sent, errors = [], []
    reply = Future()
    result = ApplySavedCorrection.Response(accepted=True, job_id="applied")

    def send(_client, request):
        """对照已发无回执和即时回执。"""
        sent.append(request)
        submitted.set()
        if received:
            reply.set_result(result)
        return reply

    def receive(_payload, error):
        """模拟关闭反馈瞬间到达迟到回执，不能重入同一通知。"""
        errors.append(error)
        if not reply.done():
            reply.set_result(result)

    monkeypatch.setattr(Client, "wait_for_service", lambda _client, timeout_sec: True)
    monkeypatch.setattr(Client, "call_async", send)
    client.request_apply_saved("instance", 0, 0, receive)
    try:
        assert submitted.wait(timeout=10), client.status()
    finally:
        client.close()
    request, = sent
    assert isinstance(request, ApplySavedCorrection.Request)
    if received:
        assert errors == [""]
    else:
        assert len(errors) == 1 and "已提交" in errors[0] and "未知" in errors[0]
