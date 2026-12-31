"""离线核对隔离机载抓拍、上位机身份与独立的样例交付。"""

from dataclasses import replace

import pytest

from ground_station_core.event_log import EventLog
from ground_station_core.models import (
    CommandResult,
    FlightMode,
    VehicleSnapshot,
    VideoCaptureEvent,
)
from ground_station_core.upstream.models import CommandOrigin, SimulationCapture
from ground_station_core.upstream.service import UpstreamCommunicationService
from ground_station_core.upstream.simulation_media import SampleFiles
from ground_station_core.upstream.status_projector import UpstreamStatusProjector
from ground_station_core.waypoint_io import Waypoint

# 机载原票 74，经隔离会话映射到宿主票 11。两个巡检点沿用重复的负照片号。
_CAPTURE = SimulationCapture("first", 11, 74, "station", 9, 3, "-4", 2, 101)
_LAST = replace(_CAPTURE, waypoint_index=4, sequence=102)
_WAYPOINTS = CommandResult(1, 11, "waypoints", True, "完成", source_id="station", lease_generation=9)
_LAND = replace(_WAYPOINTS, sequence=2, ticket=12, command="land")
_ORIGIN = CommandOrigin("ws://old.invalid", "UAV01001", 1)


def _samples(root, name="first"):
    """每轮只有一份可选样例，路径能直接标识归属。"""
    pictures = root / name / "pictures"
    videos = root / name / "videos"
    pictures.mkdir(parents=True)
    videos.mkdir()
    (pictures / "sample.jpg").write_bytes(b"photo")
    (videos / "sample.mp4").write_bytes(b"video")
    return SampleFiles(root, videos, pictures, "", EventLog())


def _begin(projector, samples, session="first", origin=_ORIGIN, *, ticket=11, command_id=""):
    """连续普通点、纯校准、组合点、纯巡检，身份由每轮 03 冻结。"""
    projector.begin_mission(
        ticket, "inspection", (2, 6, 23, 8), source_id="station", lease_generation=9,
        origin=origin, command_id=command_id or session, simulation_session=session,
        sample_files=samples, photo_nos=("-4",) * 4,
        waypoints=(
            Waypoint(0, 0, 1, 0), Waypoint(1, 0, 1, 0, is_calibration=True),
            Waypoint(2, 0, 1, 0, True, True, 7), Waypoint(3, 0, 1, 0, is_inspection=True),
        ),
    )


def _finish(projector, ticket=11):
    projector.observe_result(replace(_WAYPOINTS, ticket=ticket))
    projector.begin_landing(ticket + 1)
    projector.observe_result(replace(_LAND, ticket=ticket + 1))


@pytest.fixture
def projection(tmp_path):
    sent = []
    projector = UpstreamStatusProjector(
        lambda: "UAV01002", lambda item: not sent.append(item), EventLog(),
        emit_to=lambda item, origin: not sent.append(dict(item, url=origin.url)),
        simulation_media=_samples(tmp_path, "legacy"),
    )
    return projector, sent


def test_only_mapped_onboard_captures_release_ordered_photos(projection, tmp_path):
    """遥测、实机同号图片和前后乱序抓拍均不能绕开机载身份核对。"""
    projector, sent = projection
    _begin(projector, _samples(tmp_path))
    snapshot = VehicleSnapshot(
        active_mode=FlightMode.WAYPOINT, active_command_sequence=11,
        active_command_source_id="station", active_command_lease_generation=9,
        waypoint_index=3, waypoint_count=4, calibration_active=True,
    )
    projector.observe_vehicle(snapshot, "simulation", now=0)
    projector.observe_ground_media(({
        "kind": "image", "state": "ready", "variant": "rebuilt", "mission_sequence": 11,
        "lease_generation": 9, "waypoint_index": 3, "metadata": {"source_id": "station"},
        "ftp_path": "/field/other.jpg", "download_url": "http://ground.invalid/api/file?id=1",
    },))
    projector.observe_video_capture(VideoCaptureEvent(1, "station", 101, False, 2, 11, 3, "-4", "", "", 9))
    for change in (
        {"session_id": "other"}, {"ticket": 74}, {"mission_sequence": 0}, {"sequence": 0},
        {"source_id": "other"}, {"lease_generation": 10}, {"photo_no": "4"}, {"kind": 1},
        *({"waypoint_index": index} for index in (0, 1, 2, 5)),
    ):
        projector.observe_simulation_capture(replace(_CAPTURE, **change))
    projector.observe_simulation_capture(_LAST)
    projector.observe_simulation_capture(replace(_CAPTURE, mission_sequence=75))
    projector.observe_simulation_capture(replace(_CAPTURE, sequence=_LAST.sequence))
    assert [item["uavStatus"] for item in sent] == ["03"]

    projector.observe_simulation_capture(_CAPTURE)
    assert [item["data"]["pointNo"] for item in sent[1:]] == ["23", "8"]
    assert all(item["data"]["pointPic"] == "/first/pictures/sample.jpg" for item in sent[1:])
    projector.observe_vehicle(replace(snapshot, tag_search_phase="recheck"), "simulation", now=0)
    projector.observe_simulation_capture(replace(_CAPTURE, sequence=103))
    _finish(projector)
    assert [item["uavStatus"] for item in sent] == ["03", "09", "09", "07", "08"]
    messages = [event.message for event in projector._events.snapshot()]
    assert sum("仿真样例图09" in message and "photoNo=-4" in message for message in messages) == 2
    assert sum("仿真样例视频08" in message for message in messages) == 1


def test_only_reliable_matching_completion_and_landing_settle_inspection(projection, tmp_path):
    """07 可以早于落地，跨票、失权或只有 LAND 回读均不能证明 08。"""
    projector, sent = projection
    _begin(projector, _samples(tmp_path))
    for change in ({"final": False}, {"ticket": 10}, {"source_id": "other"}, {"lease_generation": 8}):
        projector.observe_result(replace(_WAYPOINTS, **change))
    with pytest.raises(ValueError):
        projector.begin_landing(12)
    projector.observe_result(_WAYPOINTS)
    with pytest.raises(ValueError):
        projector.begin_landing(12, "first", origin=replace(_ORIGIN, client_no="UAV01002"))
    projector.begin_landing(10)
    projector.begin_landing(12, "first", origin=_ORIGIN)
    for change in ({"ticket": 10}, {"source_id": ""}, {"lease_generation": 8}):
        projector.observe_result(replace(_LAND, **change))
    assert not sent
    projector.observe_result(replace(_LAND, final=False, message="飞控已回读 LAND，等待落地和解除武装"))
    projector.observe_vehicle(VehicleSnapshot(
        active_mode=FlightMode.LAND, active_command_sequence=12, active_command_source_id="station",
        active_command_lease_generation=9, autopilot_mode="LAND", lease_owner="station",
        lease_active=True, control_authority=True, onboard_available=True, connected=True, armed=True,
    ), "simulation", now=0)
    assert [item["uavStatus"] for item in sent] == ["07"]
    projector.observe_result(_LAND)
    projector.observe_result(_LAND)
    assert [item["uavStatus"] for item in sent] == ["07", "08"]


@pytest.mark.parametrize("stop", ["waypoints", "land", "takeover"])
def test_aborted_flight_cannot_be_revived_by_late_receipts(projection, tmp_path, stop):
    """失败和接管的 0D 由任务层产生，投影器不能再结算一次。"""
    projector, sent = projection
    _begin(projector, _samples(tmp_path))
    projector.observe_result(replace(_WAYPOINTS, success=stop != "waypoints"))
    if stop != "waypoints":
        projector.begin_landing(12)
        if stop == "takeover":
            projector.cancel_inspection()
        else:
            projector.observe_result(replace(_LAND, success=False, source_id="", lease_generation=0))
    projector.observe_result(_WAYPOINTS)
    projector.observe_result(_LAND)
    projector.observe_simulation_capture(_CAPTURE)
    assert not sent


def test_late_photo_after_restart_keeps_original_files_and_station(projection, tmp_path):
    """08 可先到，重开复用请求号也不能把迟到 09 交给新一轮。"""
    projector, sent = projection
    _begin(projector, _samples(tmp_path))
    projector.observe_simulation_capture(_LAST)
    _finish(projector)
    assert [item["uavStatus"] for item in sent] == ["07", "08"]
    projector.reset_runtime()
    new = CommandOrigin("ws://new.invalid", "UAV01002", 1)
    _begin(projector, _samples(tmp_path, "second"), "second", new)
    projector.observe_simulation_capture(_CAPTURE)
    projector.observe_simulation_capture(_CAPTURE)
    projector.observe_simulation_capture(replace(_CAPTURE, session_id="second"))
    _finish(projector)
    assert [item["uavStatus"] for item in sent] == ["07", "08", "09", "09", "09", "07", "08"]
    for msg in sent:
        target = _ORIGIN if msg["id"] == "first" else new
        assert (msg["url"], msg["clientNo"], msg["type"]) == (target.url, target.client_no, 1)
        if msg["uavStatus"] == "09":
            assert msg["data"]["pointPic"] == f"/{msg['id']}/pictures/sample.jpg"
        if msg["uavStatus"] == "08":
            assert msg["data"]["videoPath"] == f"/{msg['id']}/videos/sample.mp4"


@pytest.mark.parametrize("missing_video", [False, True])
def test_late_temporary_projection_never_reaches_identical_fixed_station(tmp_path, missing_video):
    """同名固定站已恢复时，临时 03 的 07、08/0D、迟到 09 都只能留在内存里。"""
    origin = CommandOrigin("ws://127.0.0.1:1/ws", "UAV01001", 1, temporary=True)
    service = UpstreamCommunicationService(
        event_log=EventLog(), on_command=lambda _: None, auto_connect=False,
        url=origin.url, client_no=origin.client_no, config_path=tmp_path / "upstream.json",
    )
    samples = _samples(tmp_path)
    if missing_video:
        (tmp_path / "first/videos/sample.mp4").unlink()
    projector = service._projector
    _begin(projector, samples, origin=origin)
    _finish(projector)
    projector.observe_simulation_capture(_CAPTURE)
    assert not service._pending_events and not service._terminal_path.exists()
    expected = ["07", "0D"] if missing_video else ["07", "08", "09"]
    assert [msg["data"]["uavStatus"] for _, msg in service._temporary_events] == expected


def test_reconnect_retries_unsent_events_without_field_polling(projection, tmp_path):
    projector, sent = projection
    _begin(projector, _samples(tmp_path))
    emit = projector._emit_to
    projector._emit_to = lambda *_: False
    projector.observe_simulation_capture(_CAPTURE)
    _finish(projector)
    projector.reset_runtime()
    assert not sent
    projector._emit_to = emit
    projector.connection_restored()
    projector.connection_restored()
    assert [item["uavStatus"] for item in sent] == ["07", "09", "08"]
    assert all(item["url"] == _ORIGIN.url for item in sent)


def _land_field_mission(projector, indexes=(), *, photo_nos=()):
    """现场轮故意和后续仿真复用票号与持权代次。"""
    original = replace(_ORIGIN, flight_type=0)
    projector.begin_mission(
        11, "inspection", indexes, origin=original, command_id="field", source_id="station", lease_generation=9,
        photo_nos=photo_nos,
    )
    projector.observe_result(_WAYPOINTS)
    projector.begin_landing(12, "field", origin=original)
    projector.observe_result(_LAND)
    projector.reset_runtime()


@pytest.mark.parametrize("delivery", ["waiting", "rejected", "shutdown"])
def test_failed_capture_before_first_fresh_directory_prevents_success(projection, delivery):
    """可靠失败不能随 GUI 游标消失，也不能在查到恢复目录前结算。"""
    projector, sent = projection
    _land_field_mission(projector, (18,))
    video = {
        "kind": "video", "state": "ready", "variant": "experiment", "mission_sequence": 11,
        "lease_generation": 9, "metadata": {"source_id": "station"}, "ftp_path": "/field/ready.mp4",
    }
    if delivery != "waiting":
        emit = projector._emit_to
        projector._emit_to = lambda *_: False
        projector.observe_ground_media((video,))
        projector._emit_to = emit
    projector.set_ground_media_enabled(False)
    projector.set_ground_media_enabled(True)
    projector.observe_video_capture(VideoCaptureEvent(1, "station", 7, False, 2, 11, 1, "P1", "", "失败", 9))
    projector.observe_ground_media((), "仍在恢复")
    projector.connection_restored()
    assert [msg["uavStatus"] for msg in sent] == ["07"]
    if delivery == "shutdown":
        projector.finish_on_shutdown()
    else:
        projector.observe_ground_media((video,))
    assert [msg["uavStatus"] for msg in sent] == ["07", "0D"]
    assert sent[-1]["data"] == {"reason": "地面站退出" if delivery == "shutdown" else "巡检照片未交付"}


def test_paused_field_keeps_only_its_own_capture_identity(projection):
    """暂停时保留现场到点证据，首份有效目录按原照片号和序号排除错误候选。"""
    projector, sent = projection
    _land_field_mission(projector, (18,), photo_nos=("P1",))
    image = {
        "kind": "image", "state": "ready", "variant": "experiment", "mission_sequence": 11,
        "lease_generation": 9, "metadata": {"source_id": "station", "sequence": 7},
        "waypoint_index": 1, "photo_no": "P1", "ftp_path": "/field/ok.jpg",
    }
    other = dict(image, metadata={"source_id": "station", "sequence": 8}, state="missing")
    projector.observe_ground_media((other,))
    projector.set_ground_media_enabled(False)
    event = VideoCaptureEvent(1, "station", 7, False, 2, 11, 1, "P1", "", "失败", 9)
    for change in (
        {"source_id": "other"}, {"lease_generation": 10}, {"mission_sequence": 12},
        {"waypoint_index": 2}, {"kind": 0}, {"photo_no": "P2"},
    ):
        projector.observe_video_capture(replace(event, **change))
    projector.observe_simulation_capture(replace(_CAPTURE, waypoint_index=1, photo_no="P1"))
    projector.observe_video_capture(replace(event, success=True))
    projector.set_ground_media_enabled(True)
    projector.connection_restored()
    assert [msg["uavStatus"] for msg in sent] == ["07"]
    projector.observe_ground_media((other, image, dict(image, kind="video", ftp_path="/field/ok.mp4")))
    assert [msg["uavStatus"] for msg in sent] == ["07", "09", "08"]
    assert sent[1]["data"]["pointPic"] == "/field/ok.jpg"


def test_pending_field_media_cannot_delay_or_supply_simulation(projection, tmp_path, monkeypatch):
    """跨过现场超时仍独立结算仿真，切回后第一份有效目录交付现场轮。"""
    projector, sent = projection
    now, failures = [10.0], []
    monkeypatch.setattr("ground_station_core.upstream.status_projector.time.monotonic", lambda: now[0])
    projector._fail_delivery = failures.append
    _land_field_mission(projector)
    projector.set_ground_media_enabled(False)
    now[0] += 1000
    projector.observe_vehicle(VehicleSnapshot(), "simulation")
    projector.connection_restored()
    projector.observe_ground_media(({
        "kind": "delivery", "state": "failed", "mission_sequence": 11,
        "lease_generation": 9, "metadata": {"source_id": "station"},
    },))
    _begin(projector, _samples(tmp_path))
    _finish(projector)
    projector.set_ground_media_enabled(True)
    projector.observe_ground_media((), "现场目录暂时不可达")
    projector.observe_vehicle(VehicleSnapshot(), "hardware")
    projector.connection_restored()
    assert not failures
    assert [(msg["id"], msg["uavStatus"]) for msg in sent] == [
        ("field", "07"), ("first", "07"), ("first", "08"),
    ]
    projector.observe_ground_media(({
        "kind": "video", "state": "ready", "variant": "experiment", "mission_sequence": 11,
        "lease_generation": 9, "metadata": {"source_id": "station"},
        "ftp_path": "/field/actual.mp4", "download_url": "http://ground.invalid/api/file?id=1",
    },), "其他任务告警")
    assert [(msg["id"], msg["data"]["videoPath"]) for msg in sent if msg["uavStatus"] == "08"] == [
        ("first", "/first/videos/sample.mp4"), ("field", "/field/actual.mp4"),
    ]


def test_field_timeout_resumes_with_remaining_budget_after_fresh_read(projection, monkeypatch):
    """中途切换仿真模式不重新计时，恢复后仍按剩余时长判定真实超时。"""
    projector, sent = projection
    now, failures = [10.0], []
    monkeypatch.setattr("ground_station_core.upstream.status_projector.time.monotonic", lambda: now[0])
    projector._fail_delivery = failures.append
    policy = ({"kind": "delivery_policy", "delivery_timeout_seconds": 2},)
    projector.observe_ground_media(policy)
    _land_field_mission(projector)
    now[0] = 11
    projector.set_ground_media_enabled(False)
    now[0] = 100
    projector.set_ground_media_enabled(False)
    projector.set_ground_media_enabled(True)
    now[0] = 200
    projector.observe_ground_media(policy)
    assert not failures
    now[0] += 1
    projector.observe_vehicle(VehicleSnapshot(), "hardware")
    projector.connection_restored()
    assert len(failures) == 1
    assert [msg["uavStatus"] for msg in sent] == ["07", "0D"]


def test_paused_field_replays_frozen_terminal_but_needs_new_directory_for_photos(projection):
    """已冻结终态可补发，尚未入队的现场照片不能读取旧缓存。"""
    projector, sent = projection
    emit = projector._emit_to
    projector._emit_to = lambda *_: False
    _land_field_mission(projector, (18,))
    video = {
        "kind": "video", "state": "ready", "variant": "experiment", "mission_sequence": 11,
        "lease_generation": 9, "metadata": {"source_id": "station"}, "ftp_path": "/field/ready.mp4",
    }
    image = dict(video, kind="image", waypoint_index=1, ftp_path="/field/stale.jpg")
    projector.observe_ground_media((video, image))
    assert not sent
    projector.set_ground_media_enabled(False)
    projector._emit_to = emit
    projector.connection_restored()
    projector.set_ground_media_enabled(True)
    projector.connection_restored()
    assert [msg["uavStatus"] for msg in sent] == ["07", "08"]
    assert sent[-1]["data"]["videoPath"] == "/field/ready.mp4"
    projector.observe_ground_media((dict(image, ftp_path="/field/new.jpg"),))
    assert [msg["uavStatus"] for msg in sent] == ["07", "08", "09"]
    assert sent[-1]["data"]["pointPic"] == "/field/new.jpg"
    assert all((msg["url"], msg["clientNo"], msg["type"]) == (_ORIGIN.url, _ORIGIN.client_no, 0) for msg in sent)


@pytest.mark.parametrize("missing", ["samples", "photo", "video", "selected"])
def test_missing_sample_never_borrows_legacy_media_or_sends_empty_paths(projection, tmp_path, missing):
    """缺图在乱序事件到达时即锁定，缺视频不撤回已上报的 09。"""
    projector, sent = projection
    files = _samples(tmp_path)
    _begin(projector, None if missing == "samples" else files)
    image = files.pictures_dir / "sample.jpg"
    if missing == "photo":
        image.unlink()
    projector.observe_simulation_capture(_LAST)
    if missing == "photo":
        image.write_bytes(b"replacement")
    projector.observe_simulation_capture(_CAPTURE)
    if missing == "video":
        (files.videos_dir / "sample.mp4").unlink()
    if missing == "selected":
        image.rename(files.pictures_dir / "other.jpg")
    _finish(projector)
    projector.observe_simulation_capture(_LAST)
    projector.connection_restored()
    expected = {"samples": 0, "photo": 1, "video": 2, "selected": 2}[missing]
    assert [item["uavStatus"] for item in sent] == ["09"] * expected + ["07", "0D"]
    assert all(msg["data"]["pointPic"] for msg in sent if msg["uavStatus"] == "09")
    assert sum("结算为0D" in event.message for event in projector._events.snapshot()) == 1

    # 同一会话同一授权恢复资源并重新下发，旧轮回执不能替新轮拍照。
    _begin(projector, _samples(tmp_path, "restored"), ticket=13, command_id="retry")
    projector.observe_simulation_capture(_CAPTURE)
    assert sent[-1]["uavStatus"] == "0D"
    for event in (_CAPTURE, _LAST):
        projector.observe_simulation_capture(replace(event, ticket=13, mission_sequence=83))
    _finish(projector, ticket=13)
    assert [msg["uavStatus"] for msg in sent if msg["id"] == "retry"] == ["09", "09", "07", "08"]
    assert sent[-1]["data"]["videoPath"] == "/restored/videos/sample.mp4"
