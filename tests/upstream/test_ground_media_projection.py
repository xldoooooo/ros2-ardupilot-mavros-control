"""验证实时录像优先交付、失败终结及晚到照片的08/09关联。"""

from __future__ import annotations

import io
import json
import threading
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from types import SimpleNamespace

from ground_station_core.event_log import EventLog
from ground_station_core.ground_media_reader import GroundMediaReader, processed_download
from ground_station_core.models import CommandResult, FlightMode, VehicleSnapshot, VideoCaptureEvent, VideoServiceSnapshot
from ground_station_core.waypoint_io import Waypoint
from ground_station_core.upstream.status_projector import UpstreamStatusProjector


def _record(kind: str = "image", **changes) -> dict:
    """构造含内部任务身份和FTP公开路径的已处理媒体。"""
    return {
        "id": kind, "aircraft_id": "refresh", "session_id": "session",
        "mission_sequence": 8, "waypoint_index": 1, "photo_no": "-3",
        "kind": kind, "variant": "rebuilt" if kind == "video" else "experiment",
        "state": "ready", "ftp_path": f"/refresh/session/{kind}",
        "download_url": f"http://ground/api/file?id={kind}",
        "metadata": {"source_id": "gui-one", "sequence": 42},
        **changes,
    }


def _projector(sent: list) -> UpstreamStatusProjector:
    """建立真实投影器并绑定一次带身份的巡检任务。"""
    projector = UpstreamStatusProjector(
        lambda: "UAV01001", lambda payload: not sent.append(dict(payload)), EventLog()
    )
    projector.begin_mission(8, "inspection", (10,), source_id="gui-one", aircraft_id="refresh")
    return projector


def _complete(projector: UpstreamStatusProjector) -> None:
    """交付可靠飞行与降落终态。"""
    projector.observe_result(CommandResult(1, 8, "waypoints", True, "完成"))
    projector.begin_landing(9)
    projector.observe_result(CommandResult(2, 9, "land", True, "完成"))


def test_finished_flight_waits_for_media_and_reports_completion_only_once() -> None:
    """落地不发送空08，成品可下载后一次交付，重建和轮询不补发。"""
    sent = []
    projector = _projector(sent)
    projector.observe_video_capture(VideoCaptureEvent(1, "gui-one", 42, True, 2, 8, 1, "-3", "/aircraft/raw.jpg", "已保存"))
    _complete(projector)
    assert [item["uavStatus"] for item in sent] == ["07"]
    projector.reset_runtime()
    projector.observe_ground_media((_record(), _record("video")))
    assert all(isinstance(item["timestamp"], int) and item["type"] == 0 for item in sent)
    assert [{k: v for k, v in item.items() if k not in {"timestamp", "type"}} for item in sent[-2:]] == [
        {"clientNo": "UAV01001", "uavStatus": "09", "data": {
            "pointNo": "10", "pointName": "巡检点位 10", "pointPic": "/refresh/session/image",
        }},
        {"clientNo": "UAV01001", "uavStatus": "08", "data": {
            "videoPath": "/refresh/session/video", "JPGPath": "/refresh/session/",
        }},
    ]
    count = len(sent)
    projector.observe_ground_media((_record(), _record("video")))
    projector.observe_ground_media((_record(), _record("video", ftp_path="/refresh/session/new-rebuild.mp4")))
    assert len(sent) == count
    assert not projector._completed_missions


def test_active_mission_grant_is_independent_of_current_owner() -> None:
    """交接时现持权与执行中命令来自不同实例，只按原指令的完整身份上报到点。"""
    from guided_interfaces.msg import ControlStatus
    from ground_station_core.config import INTERFACE_VERSION
    from ground_station_core.ros_controller import GroundStationRosController

    sent, failures = [], []
    projector = _projector(sent)
    projector.begin_mission(8, "inspection", (10,), source_id="gui-one", lease_generation=42)
    projector._fail_delivery = failures.append
    client = GroundStationRosController(source_id="gui-one")
    current = _record(lease_generation=42)
    projector.observe_ground_media((current,))
    for source, active, owner in (("gui-one", 41, 42), ("other", 42, 42), ("gui-one", 42, 43)):
        client._state.update(ControlStatus(
            interface_version=INTERFACE_VERSION, lease_owner="gui-one", lease_generation=owner,
            active_command_sequence=8, active_command_source_id=source, active_command_lease_generation=active,
            control_mode=4, waypoint_count=2, waypoint_index=2,
        ))
        projector.observe_vehicle(client.snapshot(), "hardware")
        events = [msg["uavStatus"] for msg in sent if msg["uavStatus"] in ("03", "09")]
        assert events == (["03", "09"] if owner == 43 else [])

    _complete(projector)
    projector.observe_ground_media((current, _record(
        "video", lease_generation=42, metadata={"source_id": "gui-one", "lease_generation": 41},
    )))
    assert not any(msg["uavStatus"] == "08" for msg in sent)
    projector.observe_ground_media((current, _record("delivery", state="failed", lease_generation=42)))
    assert failures[0]["lease_generation"] == 42


def test_old_and_new_failure_notifications_do_not_coalesce(tmp_path) -> None:
    """同源同号的多代次失败通知各自保留，重启后仍按原代次投递。"""
    reader = GroundMediaReader(lambda *args: None, config_path=tmp_path / "media.json")
    for generation in (41, 42, 42):
        reader.fail_delivery({"source_id": "gui-one", "mission_sequence": 8, "lease_generation": generation})
    reader._persist_failures()
    reader = GroundMediaReader(lambda *args: None, config_path=tmp_path / "media.json")
    reader._restore_failures()
    assert [value["lease_generation"] for value in reader._pending_failures.values()] == [41, 42]


def test_media_identity_rejects_other_aircraft_source_task_and_photo() -> None:
    """相同任务序号或photoNo不得冒充本轮，HTTP路径也不能交给FTP客户端。"""
    sent = []
    projector = _projector(sent)
    projector.observe_video_capture(VideoCaptureEvent(1, "gui-one", 42, True, 2, 8, 1, "-3", "", ""))
    _complete(projector)
    projector.observe_ground_media((
        _record(aircraft_id="new"),
        _record(metadata={"source_id": "old-gui", "sequence": 42}),
        _record(mission_sequence=7), _record(photo_no="4"),
        _record(waypoint_index=2),
        _record(metadata={"source_id": "gui-one", "sequence": 43}),
        _record(variant="original"),
        _record("video", metadata={"source_id": "old-gui"}),
    ))
    assert [item["uavStatus"] for item in sent] == ["07"]
    projector.observe_ground_media((_record(),))
    assert sent[-1]["uavStatus"] == "09"
    assert not any(item["uavStatus"] == "08" for item in sent)
    projector.observe_ground_media((_record(), _record("video")))
    assert sent[-1]["uavStatus"] == "08"


def test_playable_incomplete_live_recording_is_delivered_without_waiting_for_rebuild() -> None:
    """可播放实时录像即使缺段也交付，后备成品到达不补发08。"""
    sent = []
    projector = _projector(sent)
    _complete(projector)
    fragment = _record("video", variant="experiment", state="incomplete", error="流中断")
    projector.observe_ground_media((_record(), fragment))
    assert sent[-1]["data"] == {"videoPath": "/refresh/session/video", "JPGPath": "/refresh/session/"}
    assert any("不完整" in event.message for event in projector._events.snapshot())
    count = len(sent)
    rebuilt = _record("video", ftp_path="/refresh/session/full.mp4")
    projector.observe_ground_media((_record(), fragment, rebuilt))
    assert len(sent) == count


def test_delivery_log_uses_this_video_error_not_another_sessions_retry() -> None:
    """目录仍可用时，旧轮通知告警不能取代当前票的交付原因。"""
    sent = []
    projector = _projector(sent)
    _complete(projector)
    fragment = _record("video", variant="experiment", state="incomplete", error="本轮流中断")
    projector.observe_ground_media((_record(), fragment), "旧轮通知待重试")
    assert sent[-1]["uavStatus"] == "08"
    messages = [event.message for event in projector._events.snapshot() if "ticket=8" in event.message]
    assert any("不完整" in m and "本轮流中断" in m for m in messages)
    assert not any("旧轮通知" in m for m in messages)


def test_processing_and_local_paths_are_never_downloads() -> None:
    """暂存、原片和HTTP URL都不能当作FTP虚拟根文件路径。"""
    for change in (
        {"state": "processing"}, {"state": "error"}, {"variant": "original"},
        {"ftp_path": ""}, {"ftp_path": "http://ground/api/file?id=image"},
        {"ftp_path": "relative/image.jpg"}, {"ftp_path": "/../internal/original.jpg"},
    ):
        assert processed_download(_record(**change)) == ""
    assert processed_download(_record()) == "/refresh/session/image"


def test_failed_capture_reports_short_failure_only() -> None:
    """抓拍失败不发空09或成功08，错误细节仅留本地。"""
    sent = []
    projector = _projector(sent)
    error = VideoServiceSnapshot(last_error="视频节点离线")
    projector.observe_video_status(error)
    projector.observe_video_status(error)
    assert sum("视频节点离线" in event.message for event in projector._events.snapshot()) == 1
    projector.observe_video_capture(VideoCaptureEvent(1, "gui-one", 42, False, 2, 8, 1, "-3", "", "相机错误"))
    _complete(projector)
    assert [item["uavStatus"] for item in sent] == ["07"]
    projector.observe_ground_media((_record("video"),))
    assert [item["uavStatus"] for item in sent] == ["07", "0D"]
    assert any("相机错误" in event.message for event in projector._events.snapshot())
    assert sent[-1]["data"] == {"reason": "巡检照片未交付"}


def test_photo_processing_or_retry_does_not_block_video_completion() -> None:
    """已确认失败走0D，未终结重试仍可晚到补09。"""
    for state in ("processing_error", "deleted", "missing", "retry"):
        sent = []
        projector = _projector(sent)
        _complete(projector)
        message = f"ground media {state}"
        projector.observe_ground_media((
            _record(state=state, error=message, ftp_path=""), _record("video"),
        ))
        terminal = "08" if state == "retry" else "0D"
        assert [item["uavStatus"] for item in sent] == ["07", terminal]
        if state != "retry":
            assert any(message in event.message for event in projector._events.snapshot())
        projector.observe_ground_media((_record(), _record("video")))
        assert [item["uavStatus"] for item in sent].count(terminal) == 1
        if state == "retry":
            assert sent[-1]["uavStatus"] == "09"


def test_live_recording_precedes_rebuild_and_broken_live_uses_rebuild() -> None:
    """同时存在时首选实时录像；实时文件不可交付时允许后备成品。"""
    for state, expected in (("ready", "live.mp4"), ("error", "full.mp4")):
        sent = []
        projector = _projector(sent)
        _complete(projector)
        projector.observe_ground_media((
            _record("video", variant="experiment", state=state,
                    ftp_path="/refresh/session/live.mp4"),
            _record("video", ftp_path="/refresh/session/full.mp4"),
        ))
        assert sent[-1]["data"]["videoPath"] == f"/refresh/session/{expected}"


def test_authoritative_delivery_waits_for_selected_merged_record() -> None:
    """整轮合并结束前不抢发ready片段，只交付媒体中心指定的成品。"""
    sent = []
    projector = _projector(sent)
    _complete(projector)
    fragment = _record("video", id="fragment", variant="experiment", ftp_path="/refresh/session/part.mkv")
    merged = _record("video", id="merged", variant="experiment", ftp_path="/refresh/session/merged.mkv")
    for state in ("waiting", "fallback"):
        projector.observe_ground_media((fragment, merged, _record("delivery", state=state)))
        assert not any(item["uavStatus"] == "08" for item in sent)
    projector.observe_ground_media((fragment, merged, _record("delivery", state="ready", record_id="merged")))
    assert sent[-1]["data"]["videoPath"] == "/refresh/session/merged.mkv"


def test_real_catalog_requires_its_own_grant_and_selected_session_before_08() -> None:
    """旧服务会保留录像扩展字段，实际交付决定却没有代次，不能只看片段。"""
    sent = []
    projector = _projector(sent)
    projector.begin_mission(8, "inspection", (), source_id="gui-one", lease_generation=42)
    _complete(projector)
    video = _record("video", lease_generation=42)
    decision = _record("delivery", record_id=video["id"], lease_generation=42)
    policy = {"kind": "delivery_policy", "delivery_timeout_seconds": 600}
    for other in ((), (_record("delivery", state="waiting"),), (_record("delivery", state="failed"),),
                  (dict(decision, session_id="other"),), (dict(decision, aircraft_id="other"),),
                  (dict(decision, record_id="different"),), (dict(decision, state="waiting"),)):
        projector.observe_ground_media((video, policy, *other))
        assert [msg["uavStatus"] for msg in sent] == ["07"]
    projector.observe_ground_media((video, policy, decision))
    assert [msg["uavStatus"] for msg in sent] == ["07", "08"]


def test_legacy_failed_delivery_neither_releases_09_nor_fails_new_mission() -> None:
    """旧服务把任务字段保留在照片而丢在决定中，不应借用这个会话的照片。"""
    sent = []
    projector = _projector(sent)
    projector.begin_mission(8, "inspection", (10,), source_id="gui-one", lease_generation=42)
    _complete(projector)
    policy = {"kind": "delivery_policy"}
    photo = _record(lease_generation=42)
    previous = _record("delivery", state="failed")
    projector.observe_ground_media((photo, previous, policy))
    assert [msg["uavStatus"] for msg in sent] == ["07"]
    projector.observe_ground_media((photo, dict(previous, lease_generation=42, state="waiting"), policy))
    assert [msg["uavStatus"] for msg in sent] == ["07", "09"]


def test_failed_delivery_sends_failure_and_releases_next_mission() -> None:
    """明确失败发0D并释放后轮；晚到视频或图片不能复活失败轮。"""
    sent, failures = [], []
    projector = _projector(sent)
    projector._fail_delivery = failures.append
    _complete(projector)
    projector.begin_mission(10, "inspection", (), source_id="gui-one", aircraft_id="refresh")
    projector.observe_result(CommandResult(3, 10, "waypoints", True, "完成"))
    projector.begin_landing(11)
    projector.observe_result(CommandResult(4, 11, "land", True, "完成"))
    projector.observe_ground_media((
        _record("delivery", state="failed", error="存储权限需要人工处理"),
        _record("video", mission_sequence=10),
    ))
    completed = [item for item in sent if item["uavStatus"] in ("08", "0D")]
    assert [item["uavStatus"] for item in completed] == ["0D", "08"]
    assert completed[0]["data"] == {"reason": "录像交付失败"}
    assert completed[1]["data"]["videoPath"] == "/refresh/session/video"
    assert failures == [{
        "aircraft_id": "refresh", "source_id": "gui-one", "mission_sequence": 8,
        "session_id": "session", "error": "存储权限需要人工处理",
    }]
    count = len(sent)
    projector.observe_ground_media((_record(), _record("video")))
    assert len(sent) == count
    assert not projector._completed_missions


def test_landing_timeout_without_media_freezes_failure_while_offline(monkeypatch) -> None:
    """无媒体目录也从落地开始超时，离线仍通知停止且重连后只发一次0D。"""
    now = [100.0]
    monkeypatch.setattr("ground_station_core.upstream.status_projector.time.monotonic", lambda: now[0])
    sent, failures = [], []
    projector = _projector(sent)
    projector._fail_delivery = failures.append
    projector.observe_ground_media(({"kind": "delivery_policy", "delivery_timeout_seconds": 2},))
    projector.observe_result(CommandResult(1, 8, "waypoints", True, "完成"))
    now[0] = 1000.0
    projector.observe_ground_media(())
    assert not failures  # 飞行结束尚未落地，不能开始交付超时。
    projector.begin_landing(9)
    projector.observe_result(CommandResult(2, 9, "land", True, "完成"))
    projector._emit = lambda payload: False
    now[0] = 1001.9
    projector.observe_ground_media((), "地面站不可达")
    assert not failures
    now[0] = 1002.0
    projector.observe_ground_media((), "地面站不可达")
    assert len(failures) == 1
    assert failures[0]["source_id"] == "gui-one"
    assert failures[0]["mission_sequence"] == 8
    assert "session_id" not in failures[0]
    projector.observe_ground_media((_record(), _record("video")))
    assert len(failures) == 1
    projector._emit = lambda payload: not sent.append(dict(payload))
    projector.observe_ground_media((_record(), _record("video")))
    assert sent[-1]["data"] == {"reason": "录像交付超时"}
    assert [item["uavStatus"] for item in sent].count("0D") == 1
    assert not any(item["uavStatus"] == "09" for item in sent)


def test_invalid_timeout_uses_ten_minutes(monkeypatch) -> None:
    """非法非正超时配置恢复600秒，避免误终止任务。"""
    sent = []
    projector = _projector(sent)
    for value in (0, -1, "invalid", float("nan"), float("inf")):
        projector.observe_ground_media(({"kind": "delivery_policy", "delivery_timeout_seconds": value},))
        assert projector._delivery_timeout_seconds == 600.0
    now = [50.0]
    monkeypatch.setattr("ground_station_core.upstream.status_projector.time.monotonic", lambda: now[0])
    _complete(projector)
    now[0] = 649.9
    projector.observe_ground_media(())
    assert not any(item["uavStatus"] == "08" for item in sent)
    now[0] = 650.0
    projector.observe_ground_media(())
    assert sent[-1]["uavStatus"] == "0D"
    assert sent[-1]["data"] == {"reason": "录像交付超时"}


def test_photo_after_video_and_next_submission_keeps_the_original_grant() -> None:
    """已发08后上一轮抓拍才回执，新轮同票同抓拍序号仍分别补09。"""
    sent = []
    projector = _projector(sent)
    projector.begin_mission(8, "inspection", (10,), source_id="gui-one", lease_generation=41)
    _complete(projector)
    projector.observe_ground_media((_record("video", lease_generation=41),))
    assert sent[-1]["uavStatus"] == "08"
    projector.begin_mission(8, "inspection", (20,), source_id="gui-one", lease_generation=42)
    projector.observe_ground_media((_record(lease_generation=42, ftp_path="/new.jpg"),))
    event = VideoCaptureEvent(1, "gui-one", 42, True, 2, 8, 1, "-3", "", "", 41)
    projector.observe_video_capture(event)
    assert not any(msg["uavStatus"] == "09" for msg in sent)
    projector.observe_ground_media((_record(lease_generation=42, ftp_path="/new.jpg"),
                                    _record(lease_generation=41, ftp_path="/old.jpg")))
    projector.observe_video_capture(replace(event, lease_generation=42))
    assert [(msg["data"]["pointNo"], msg["data"]["pointPic"]) for msg in sent
            if msg["uavStatus"] == "09"] == [("10", "/old.jpg"), ("20", "/new.jpg")]


def test_late_photo_after_success_does_not_block_later_completion() -> None:
    """首轮照片晚到仍补09，第二轮08无需等待该照片。"""
    sent = []
    projector = _projector(sent)
    _complete(projector)
    projector.observe_ground_media((_record("video"),))
    assert sent[-1]["uavStatus"] == "08"
    projector.begin_mission(10, "inspection", (), source_id="gui-one", aircraft_id="refresh")
    projector.observe_result(CommandResult(3, 10, "waypoints", True, "完成"))
    projector.begin_landing(11)
    projector.observe_result(CommandResult(4, 11, "land", True, "完成"))
    projector.observe_ground_media((_record("video", mission_sequence=10),))
    assert [item["uavStatus"] for item in sent].count("08") == 2
    projector.observe_ground_media((_record(),))
    assert sent[-1]["uavStatus"] == "09"
    assert sent[-1]["data"]["pointNo"] == "10"
    assert not projector._photo_missions


def test_late_photos_after_reconnect_keep_route_order_and_identity() -> None:
    """先交付视频，第二点照片先到；重连后仍按本轮业务点号顺序补齐 09。"""
    sent = []
    projector = UpstreamStatusProjector(lambda: "UAV01001", lambda item: not sent.append(item), EventLog())
    projector.begin_mission(8, "inspection", (23, 11), source_id="gui-one",
                            aircraft_id="refresh", command_id="round-1")
    _complete(projector)
    second = _record(waypoint_index=2, ftp_path="/round/second.jpg")
    projector.observe_ground_media((second, _record("video")))
    projector.reset_runtime()
    projector.connection_restored()
    projector.observe_ground_media((_record(aircraft_id="other"), second))
    assert [item["uavStatus"] for item in sent] == ["07", "08"]

    for _ in range(2):
        projector.observe_ground_media((second, _record(ftp_path="/round/first.jpg")))
    assert [item["uavStatus"] for item in sent] == ["07", "08", "09", "09"]
    assert [(item["id"], item["data"]["pointNo"], item["data"]["pointPic"]) for item in sent[2:]] == [
        ("round-1", "23", "/round/first.jpg"), ("round-1", "11", "/round/second.jpg"),
    ]


def test_unchanged_waypoint_retries_rejected_09_once() -> None:
    """首次 09 入队被拒，下一次同进度快照仍须重试，成功后不重发。"""
    attempts = []

    def emit(payload):
        if payload["uavStatus"] != "09":
            return True
        attempts.append(payload["data"]["pointNo"])
        return len(attempts) > 1

    projector = UpstreamStatusProjector(lambda: "UAV01001", emit, EventLog())
    projector.begin_mission(8, "inspection", (23, 11), source_id="gui-one", aircraft_id="refresh")
    projector.observe_ground_media((_record(),))
    snapshot = VehicleSnapshot(active_mode=FlightMode.WAYPOINT, active_command_sequence=8,
                               waypoint_index=2, waypoint_count=2)
    projector.observe_vehicle(snapshot, "hardware", now=0)
    assert attempts == ["23"]
    projector.connection_restored()
    for _ in range(2):
        projector.observe_vehicle(snapshot, "hardware", now=0)
        assert attempts == ["23", "23"]


def test_reader_network_and_callback_run_outside_caller(tmp_path, monkeypatch) -> None:
    """慢网络不会阻塞启动；配置覆盖与目录回调均在后台执行。"""
    config = tmp_path / "media.json"
    config.write_text(json.dumps({"api_url": "http://media.test:8090"}))
    monkeypatch.setenv("GROUND_MEDIA_CONFIG", str(config))
    entered, release, completed = threading.Event(), threading.Event(), threading.Event()
    observed = []

    def open_media(url, timeout):
        """在模拟网络中停留，确认主线程已经从 start 返回。"""
        observed.append((url, threading.get_ident()))
        entered.set()
        release.wait(2.0)
        return io.StringIO(json.dumps({"records": [_record()], "error": "storage capacity exceeded"}))

    def on_snapshot(records, error):
        """记录后台目录快照与调用线程。"""
        observed.append((records, error, threading.get_ident()))
        completed.set()

    monkeypatch.setattr("ground_station_core.ground_media_reader.urlopen", open_media)
    reader = GroundMediaReader(on_snapshot, interval=10.0)
    main_thread = threading.get_ident()
    reader.start()
    try:
        assert entered.wait(1.0)
        assert not completed.is_set()
        release.set()
        assert completed.wait(1.0)
        assert observed[0] == ("http://media.test:8090/api/media", observed[0][1])
        assert observed[0][1] != main_thread
        assert observed[1][0][0]["metadata"]["source_id"] == "gui-one"
        assert observed[1][1] == "storage capacity exceeded"
        assert observed[1][2] != main_thread
    finally:
        release.set()
        assert reader.stop()


def test_reader_posts_terminal_failure_in_background_and_projects_delivery(tmp_path, monkeypatch) -> None:
    """失败终态只在后台POST，任务身份和超时配置一并送入投影器。"""
    posted, snapshots = [], []
    completed = threading.Event()

    def open_media(target, timeout):
        """返回任务状态，并记录POST发生的线程和完整身份。"""
        if not isinstance(target, str):
            posted.append((json.loads(target.data), threading.get_ident()))
            return io.StringIO('{"ok":true}')
        return io.StringIO(json.dumps({
            "records": [], "delivery_timeout_seconds": 15,
            "deliveries": [{
                "aircraft_id": "refresh", "session_id": "session", "source_id": "gui-one",
                "mission_sequence": 8, "state": "failed", "error": "原片丢失",
            }],
        }))

    def on_snapshot(records, error):
        """保存完整快照用于验证synthetic记录。"""
        snapshots.extend(records)
        completed.set()

    monkeypatch.setattr("ground_station_core.ground_media_reader.urlopen", open_media)
    reader = GroundMediaReader(on_snapshot, config_path=tmp_path / "media.json", interval=10.0)
    payload = {"source_id": "gui-one", "mission_sequence": 8, "error": "交付超时"}
    reader.fail_delivery(payload)
    assert not posted
    reader.start()
    try:
        assert completed.wait(1.0)
        assert posted[0][0] == {**payload, "action": "fail"}
        assert posted[0][1] != threading.get_ident()
        delivery = next(record for record in snapshots if record["kind"] == "delivery")
        assert delivery["metadata"] == {"source_id": "gui-one"}
        assert delivery["state"] == "failed"
        assert delivery["session_id"] == "session"
        policy = next(record for record in snapshots if record["kind"] == "delivery_policy")
        assert policy["delivery_timeout_seconds"] == 15
    finally:
        assert reader.stop()


def test_reader_restores_unsent_failure_after_restart(tmp_path, monkeypatch) -> None:
    """离线退出前保存终态通知，重启后先通知后台终止再读取媒体。"""
    config = tmp_path / "media.json"
    config.write_text('{"api_url":"http://media.test"}')
    failed = threading.Event()

    def offline(target, timeout):
        """模拟失败通知尚未送达后台。"""
        failed.set()
        raise OSError("网络中断")

    monkeypatch.setattr("ground_station_core.ground_media_reader.urlopen", offline)
    reader = GroundMediaReader(lambda records, error: None, config_path=config, interval=10.0)
    payload = {"aircraft_id": "refresh", "source_id": "gui-one", "mission_sequence": 8,
               "error": "落地后交付超时"}
    reader.fail_delivery(payload)
    reader.start()
    assert failed.wait(1.0)
    assert reader.stop()
    spool = tmp_path / "media-delivery-failures.json"
    assert json.loads(spool.read_text()) == [{**payload, "action": "fail"}]
    restored, completed = [], threading.Event()

    def online(target, timeout):
        """验证重启后的第一项网络操作就是终态通知。"""
        restored.append(target)
        return io.StringIO('{"ok":true}' if not isinstance(target, str) else '{"records":[]}')

    monkeypatch.setattr("ground_station_core.ground_media_reader.urlopen", online)
    resumed = GroundMediaReader(lambda records, error: completed.set(), config_path=config, interval=10.0)
    resumed.start()
    try:
        assert completed.wait(1.0)
        assert json.loads(restored[0].data) == {**payload, "action": "fail"}
        assert restored[1] == "http://media.test/api/media"
        assert json.loads(spool.read_text()) == []
    finally:
        assert resumed.stop()


def test_simulated_media_keeps_command_identity_across_rounds_and_mode_changes(tmp_path) -> None:
    """仿真到点使用样例图，落地交付样例视频，延迟结果保留本轮03身份。"""
    from ground_station_core.models import VehicleSnapshot, FlightMode
    from ground_station_core.upstream.simulation_media import SimulationMedia

    public = tmp_path / 'public'
    (public / 'examples/pictures').mkdir(parents=True)
    (public / 'examples/videos').mkdir(parents=True)
    (public / 'examples/pictures/sample.jpg').write_bytes(b'image')
    (public / 'examples/videos/sample.mp4').write_bytes(b'video')
    config = tmp_path / 'simulation.json'
    config.write_text(json.dumps({'public_root': str(public)}))
    sent = []
    media = SimulationMedia(EventLog(), config)
    projector = UpstreamStatusProjector(
        lambda: 'UAV01001', lambda payload: not sent.append(dict(payload)),
        EventLog(), simulation_media=media,
    )
    ready = VehicleSnapshot(connected=True, onboard_available=True, local_position_valid=True, x=8)
    for ticket, command_id in ((10, 'mission-one'), (20, 'mission-two')):
        projector.observe_vehicle(ready, 'simulation', now=0, can_takeoff=True)
        projector.report_waypoints_staged('stage-' + command_id)
        projector.begin_mission(ticket, 'inspection', (7,), command_id=command_id)
        projector.observe_vehicle(VehicleSnapshot(
            active_mode=FlightMode.WAYPOINT, active_command_sequence=ticket,
        ), 'simulation', now=0)
        projector.observe_result(CommandResult(ticket, ticket, 'waypoints', True, '到点'))
        projector.begin_landing(ticket + 1, command_id)
        # 切换当前遥测类型也不能改变已关联任务和LAND的消息身份。
        projector.observe_vehicle(ready, 'hardware', now=0)
        projector.observe_result(CommandResult(ticket + 1, ticket + 1, 'land', True, '落地'))
        mission = [p for p in sent if p.get('id') == command_id]
        assert [p['uavStatus'] for p in mission] == ['03', '09', '07', '08']
        assert all(p['type'] == 1 and isinstance(p['timestamp'], int) for p in mission)
        assert mission[1]['data']['pointPic'] == '/examples/pictures/sample.jpg'
        assert mission[-1]['data'] == {
            'videoPath': '/examples/videos/sample.mp4', 'JPGPath': '/examples/pictures/',
        }
    assert not projector._completed_missions
    assert any(p['uavStatus'] == '01' and p['type'] == 1 for p in sent)


def test_mixed_point_types_skip_ordinary_and_report_combined_during_calibration() -> None:
    """普通/纯校准点不取仿真图或发09，组合点不等校准完成且保持原点号。"""
    sent, photos = [], []
    projector = UpstreamStatusProjector(
        lambda: "UAV01001", lambda payload: not sent.append(dict(payload)), EventLog(),
        simulation_media=SimpleNamespace(photo_path=lambda: photos.append("selected") or "/photo.jpg"),
    )
    points = (
        Waypoint(0.0, 0.0, 1.0, 0.0),
        Waypoint(1.0, 0.0, 1.0, 0.0, is_calibration=True),
        Waypoint(2.0, 0.0, 1.0, 0.0, True, True, 7, True),
        Waypoint(3.0, 0.0, 1.0, 0.0, is_inspection=True),
    )
    projector.observe_vehicle(VehicleSnapshot(), "simulation", now=0)
    projector.begin_mission(8, "inspection", (10, 20, 30, 40), waypoints=points, source_id="gui-one")
    snapshot = VehicleSnapshot(
        active_mode=FlightMode.WAYPOINT, active_command_sequence=8,
        waypoint_index=1, waypoint_count=4, calibration_active=True,
    )
    projector.observe_vehicle(snapshot, "simulation", now=0)
    # 即使收到错误关联的普通点抓拍，类型仍是硬过滤条件。
    projector.observe_video_capture(VideoCaptureEvent(1, "gui-one", 42, True, 2, 8, 1, "ordinary", "", ""))
    projector.observe_vehicle(replace(snapshot, waypoint_index=2), "simulation", now=0)
    assert photos == []
    assert not any(item["uavStatus"] == "09" for item in sent)
    projector.observe_vehicle(replace(snapshot, waypoint_index=3, active_command_sequence=9), "simulation", now=0)
    assert photos == []  # 其他任务的校准不能推进本轮。
    enroute = replace(snapshot, waypoint_index=3, tag_search_id=7, tag_search_seen=True, tag_search_phase="enroute")
    projector.observe_vehicle(replace(enroute, calibration_active=False), "simulation", now=0)
    projector.observe_vehicle(enroute, "simulation", now=0)
    assert photos == []  # 途中见码不算到达，即使混入了错误的校准状态。
    projector.observe_vehicle(replace(enroute, tag_search_phase="observe"), "simulation", now=0)
    assert photos == ["selected"]
    assert [item["data"]["pointNo"] for item in sent if item["uavStatus"] == "09"] == ["30"]
    for phase in ("backward", "braking", "recheck", "sampling", "fusion"):
        projector.observe_vehicle(replace(enroute, tag_search_phase=phase), "simulation", now=0)
    assert len(photos) == 1
    projector.observe_result(CommandResult(1, 8, "waypoints", True, "完成"))
    assert [item["data"]["pointNo"] for item in sent if item["uavStatus"] == "09"] == ["30", "40"]


def test_capture_receipt_reports_combined_point_without_waiting_for_index_or_job() -> None:
    """同源抓拍加地面成品即可发09；末点校准未结束不发08，取消后迟到不重启。"""
    sent = []
    projector = _projector(sent)
    projector.begin_mission(
        8, "inspection", (10,), source_id="gui-one", aircraft_id="refresh",
        waypoints=(Waypoint(0.0, 0.0, 1.0, 0.0, True, True, 7, False),),
    )
    projector.observe_vehicle(VehicleSnapshot(
        active_mode=FlightMode.WAYPOINT, active_command_sequence=8, waypoint_index=1,
        waypoint_count=1, calibration_active=False,
    ), "hardware", now=0)
    projector.observe_ground_media((_record(),))
    assert not any(item["uavStatus"] == "09" for item in sent)
    event = VideoCaptureEvent(1, "gui-one", 42, True, 2, 8, 1, "-3", "/aircraft/raw.jpg", "已保存")
    projector.observe_video_capture(event)
    projector.observe_video_capture(event)
    assert [item["uavStatus"] for item in sent].count("09") == 1
    assert not any(item["uavStatus"] == "08" for item in sent)
    projector.observe_result(CommandResult(1, 8, "waypoints", False, "用户取消"))
    count = len(sent)
    projector.observe_video_capture(event)
    projector.observe_ground_media((_record(), _record("video")))
    assert len(sent) == count


def test_combined_capture_media_and_calibration_callbacks_report_once_concurrently() -> None:
    """抓拍、媒体和校准遥测并发到达时只发一次09，不等校准结束或误发08。"""
    sent = []
    projector = _projector(sent)
    projector.begin_mission(
        8, "inspection", (10,), source_id="gui-one", aircraft_id="refresh",
        waypoints=(Waypoint(0.0, 0.0, 1.0, 0.0, True, True, 7, False),),
    )
    snapshot = VehicleSnapshot(
        active_mode=FlightMode.WAYPOINT, active_command_sequence=8,
        waypoint_index=1, waypoint_count=1, calibration_active=True,
    )
    projector.observe_vehicle(replace(snapshot, calibration_active=False), "hardware", now=0)
    event = VideoCaptureEvent(1, "gui-one", 42, True, 2, 8, 1, "-3", "", "已保存")
    start = threading.Barrier(3)

    def observe(callback) -> None:
        """同步三个既有回调入口，线程异常由 Future 回传给测试。"""
        start.wait(timeout=5.0)
        callback()

    callbacks = (
        lambda: projector.observe_vehicle(snapshot, "hardware", now=0),
        lambda: projector.observe_video_capture(event),
        lambda: projector.observe_ground_media((_record(),)),
    )
    with ThreadPoolExecutor(max_workers=3) as executor:
        futures = [executor.submit(observe, callback) for callback in callbacks]
        for future in futures:
            future.result(timeout=5.0)
    assert [item["uavStatus"] for item in sent] == ["03", "09"]
    assert sent[-1]["data"]["pointNo"] == "10"
    mission = projector._mission
    assert mission is not None and not mission.flight_completed
    assert mission.reported_points == 1
    for callback in callbacks:
        callback()
    assert [item["uavStatus"] for item in sent] == ["03", "09"]
    projector.observe_result(CommandResult(1, 8, "waypoints", False, "用户取消"))
    for callback in callbacks:
        callback()
    assert projector._mission is None
    assert [item["uavStatus"] for item in sent] == ["03", "09"]


def test_idle_vehicle_updates_do_not_rescan_media() -> None:
    """首点前和已报点后的空轮询不遍历媒体目录，用遍历次数代替耗时门限。"""
    class Catalog(tuple):
        scans = 0

        def __iter__(self):
            self.scans += 1
            return super().__iter__()

    sent = []
    projector = _projector(sent)
    catalog = Catalog((_record(),))
    projector.observe_ground_media(catalog)
    snapshot = VehicleSnapshot(
        active_mode=FlightMode.WAYPOINT, active_command_sequence=8,
        waypoint_index=1, waypoint_count=1,
    )
    scans = catalog.scans
    projector.observe_vehicle(snapshot, "hardware", now=0)
    assert catalog.scans == scans
    projector.observe_video_capture(VideoCaptureEvent(1, "gui-one", 42, True, 2, 8, 1, "-3", "", "完成"))
    assert [item["uavStatus"] for item in sent] == ["03", "09"]
    scans = catalog.scans
    projector.observe_vehicle(snapshot, "hardware", now=0)
    assert catalog.scans == scans
