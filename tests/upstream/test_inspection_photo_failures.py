"""验证照片明确失败与乱序、重连、跨轮交付下的巡检终态。

原版按点序遇到首图重试便漏掉后点失败，曾误发 08。到点后已知的同次失败不能被后续
ready 擦掉。到点前恢复、同一快照有可用备份或迟到回执排除了错误身份时仍允许 08。
"""

import pytest

from ground_station_core.event_log import EventLog
from ground_station_core.models import CommandResult, VideoCaptureEvent
from ground_station_core.upstream.status_projector import UpstreamStatusProjector
from ground_station_core.waypoint_io import Waypoint


def _media(index=0, state="ready", *, ticket=8, **changes):
    """零号代表整轮成品视频，正号是航点索引。"""
    return {
        "kind": "image" if index else "video", "variant": "experiment", "state": state,
        "aircraft_id": "A", "mission_sequence": ticket, "waypoint_index": index,
        "metadata": {"source_id": "gui", "sequence": 40 + index}, "photo_no": str(index),
        "ftp_path": f"/round-{ticket}/{index}.jpg" if index else f"/round-{ticket}/video.mp4",
        **changes,
    }


def _land(projector, ticket=8, *, waypoints=None, points=(23, 11)):
    """两轮复用同样的业务点号，只有票和命令 ID 不同。"""
    command = f"round-{ticket}"
    projector.begin_mission(ticket, "inspection", points, source_id="gui", aircraft_id="A",
                            command_id=command, waypoints=waypoints)
    projector.observe_result(CommandResult(ticket, ticket, "waypoints", True, "完成"))
    projector.begin_landing(ticket + 1, command)
    projector.observe_result(CommandResult(ticket + 1, ticket + 1, "land", True, "完成"))


@pytest.mark.parametrize("state", ["error", "processing_error", "deleted", "missing"])
def test_later_failure_outranks_video_while_first_photo_retries(state):
    """第二点明确失败时只排 0D，重连后不补照片也不重复终结。"""
    sent, attempts, log = [], [], EventLog()

    def emit(payload):
        attempts.append(payload["uavStatus"])
        if payload["uavStatus"] == "0D" and attempts.count("0D") == 1:
            return False
        sent.append(payload)
        return True

    projector = UpstreamStatusProjector(lambda: "UAV", emit, log)
    _land(projector)
    projector.observe_ground_media((_media(2, state, error="内部细节"), _media(), _media(1, "retry")))
    assert attempts == ["07", "0D"]
    projector.reset_runtime()
    projector.connection_restored()
    for _ in range(2):
        projector.observe_ground_media((_media(), _media(1), _media(2)))
    assert attempts == ["07", "0D", "0D"]
    assert [p["uavStatus"] for p in sent] == ["07", "0D"]
    assert sent[-1]["data"] == {"reason": "巡检照片未交付"}
    assert any("pointNo=11" in event.message and "内部细节" in event.message for event in log.snapshot())


def test_photo_failure_survives_catalog_change_behind_an_older_round():
    """旧轮待录像，新轮已知失败。目录暂时不可用及旧轮补图不应改变两轮的终态。"""
    sent = []
    projector = UpstreamStatusProjector(lambda: "UAV", lambda p: not sent.append(p), EventLog())
    _land(projector)
    _land(projector, 10)
    projector.observe_ground_media((_media(2, "deleted", ticket=10), _media(ticket=10)))
    projector.observe_ground_media((), "目录暂时不可用")
    projector.observe_ground_media((_media(),))
    projector.observe_ground_media((_media(2), _media(1, ticket=10)))
    assert [(p["id"], p["uavStatus"]) for p in sent] == [
        ("round-8", "07"), ("round-10", "07"), ("round-8", "08"), ("round-10", "0D"),
    ]
    projector.observe_ground_media((_media(2), _media(1), _media(2, ticket=10)))
    assert [(p["id"], p["data"]["pointNo"]) for p in sent[4:]] == [
        ("round-8", "23"), ("round-8", "11"),
    ]


def test_failure_before_video_is_accepted_changes_pending_success():
    """录像虽已选定，08 入队被拒后新到的失败证据仍须生效。"""
    attempts = []

    def emit(payload):
        attempts.append(payload["uavStatus"])
        return payload["uavStatus"] != "08"

    projector = UpstreamStatusProjector(lambda: "UAV", emit, EventLog())
    _land(projector)
    projector.observe_ground_media((_media(),))
    projector.observe_ground_media((_media(2, "deleted"),))
    projector.observe_ground_media((_media(2), _media(1)))
    assert attempts == ["07", "08", "0D"]


def test_failure_seen_before_capture_receipt_survives_a_directory_outage():
    """先有目录、再有到点证据，落地前目录失联也不能丢掉已经确认的失败。"""
    sent = []
    projector = UpstreamStatusProjector(lambda: "UAV", lambda p: not sent.append(p), EventLog())
    projector.begin_mission(8, "inspection", (23, 11), source_id="gui", aircraft_id="A")
    projector.observe_ground_media((_media(2, "missing"),))
    projector.observe_video_capture(VideoCaptureEvent(1, "gui", 42, True, 2, 8, 2, "2", "", "完成"))
    projector.observe_ground_media((), "目录暂时不可用")
    projector.observe_result(CommandResult(1, 8, "waypoints", True, "完成"))
    projector.begin_landing(9)
    projector.observe_result(CommandResult(2, 9, "land", True, "完成"))
    projector.observe_ground_media((_media(),))
    assert [p["uavStatus"] for p in sent] == ["07", "0D"]


def test_only_matching_inspection_photos_count_before_success():
    """两图都晚到，别轮、别机和错误抓拍身份均不能误判。"""
    sent = []
    projector = UpstreamStatusProjector(lambda: "UAV", lambda p: not sent.append(p), EventLog())
    _land(projector)
    projector.observe_video_capture(VideoCaptureEvent(1, "gui", 42, True, 2, 8, 2, "2", "", "完成"))
    projector.observe_ground_media((
        _media(), _media(1, "retry"), _media(2, "retry"), _media(2, "missing", ticket=7),
        _media(2, "error", aircraft_id="other"), _media(2, "missing", photo_no="other"),
        _media(2, "error", metadata={"source_id": "gui", "sequence": 99}),
        _media(2, "error", metadata={"source_id": "other"}),
    ))
    assert [p["uavStatus"] for p in sent] == ["07", "08"]
    projector.observe_ground_media((_media(2), _media(1)))
    assert [p["data"]["pointNo"] for p in sent[2:]] == ["23", "11"]


@pytest.mark.parametrize("inspection", [False, True])
def test_calibration_or_an_available_replacement_is_not_a_failed_photo(inspection):
    """纯校准点无照片义务，同点可交付成品优先于失效副本。"""
    sent = []
    projector = UpstreamStatusProjector(lambda: "UAV", lambda p: not sent.append(p), EventLog())
    _land(projector, waypoints=(Waypoint(0, 0, 1, 0, True), Waypoint(0, 0, 1, 0, inspection, True, 7)))
    records = (_media(), _media(2, "deleted"))
    if inspection:
        records += (_media(2, variant="rebuilt"),)
    projector.observe_ground_media(records)
    assert [p["uavStatus"] for p in sent] == ["07", "08"]


def test_later_failures_share_one_mission_lookup():
    """首图迟到时，后续失败点增多不能增加完整目录遍历次数。"""
    class Catalog(tuple):
        scans = 0

        def __iter__(self):
            self.scans += 1
            return super().__iter__()

    def scans(last):
        sent = []
        projector = UpstreamStatusProjector(lambda: "UAV", lambda p: not sent.append(p), EventLog())
        _land(projector, points=tuple(range(1, last + 1)))
        failures = [_media(i, "missing") for i in range(2, last + 1)]
        records = Catalog((_media(), _media(1, "retry"), *failures))
        projector.observe_ground_media(records)
        assert [p["uavStatus"] for p in sent] == ["07", "0D"]
        return records.scans

    assert scans(100) == scans(2)


@pytest.mark.parametrize(("early", "status"), [
    ((_media(1, "missing", ticket=10),), "0D"),
    ((_media(1, "retry", ticket=10),), "08"),
    ((_media(1, "deleted", ticket=8),), "08"),
    ((_media(1, "missing", ticket=10, photo_no="wrong"),), "08"),
    ((_media(1, "missing", ticket=10, metadata={"source_id": "gui", "sequence": 99}),), "08"),
    ((_media(1, "missing", ticket=10), _media(1, ticket=10, variant="rebuilt")), "08"),
    ((), "08"),
])
def test_single_point_evidence_waits_for_matching_capture(early, status):
    """旧轮等录像时新轮目录先到后消失，只认本轮同一抓拍的明确失败。"""
    sent = []
    projector = UpstreamStatusProjector(lambda: "UAV", lambda p: not sent.append(p), EventLog())
    _land(projector, points=())
    projector.begin_mission(10, "inspection", (23,), source_id="gui", aircraft_id="A", command_id="new")
    projector.observe_ground_media(early)
    projector.observe_ground_media((), "目录失联")
    projector.observe_video_capture(VideoCaptureEvent(1, "gui", 41, True, 2, 10, 1, "1", "", "完成"))
    projector.observe_result(CommandResult(3, 10, "waypoints", True, "完成"))
    projector.begin_landing(11, "new")
    projector.observe_result(CommandResult(4, 11, "land", True, "完成"))
    projector.observe_ground_media((_media(), _media(ticket=10)))
    assert [(p["id"], p["uavStatus"]) for p in sent] == [
        ("round-8", "07"), ("new", "07"), ("round-8", "08"), ("new", status),
    ]


def test_delivery_blocking_09_cannot_hide_a_single_photo_failure():
    """目录曾禁止 09，失联后也要保留唯一一个点已经确认的失败。"""
    sent = []
    projector = UpstreamStatusProjector(lambda: "UAV", lambda p: not sent.append(p), EventLog())
    projector.begin_mission(8, "inspection", (23,), source_id="gui", aircraft_id="A")
    projector.observe_ground_media((_media(1, "deleted"), _media(kind="delivery", state="failed")))
    projector.observe_result(CommandResult(1, 8, "waypoints", True, "完成"))
    projector.observe_ground_media((), "目录失联")
    projector.begin_landing(9)
    projector.observe_result(CommandResult(2, 9, "land", True, "完成"))
    projector.observe_ground_media((_media(),))
    assert [p["uavStatus"] for p in sent] == ["07", "0D"]


@pytest.mark.parametrize("index", [1, 2])
@pytest.mark.parametrize("wrong", [
    {"photo_no": "other"}, {"metadata": {"source_id": "gui", "sequence": 88}},
])
def test_late_capture_excludes_another_photo_before_terminal(index, wrong):
    """已落地但尚未终结，迟到抓拍身份可以排除首点或后续点的错误记录。"""
    sent, log = [], EventLog()
    projector = UpstreamStatusProjector(lambda: "UAV", lambda p: not sent.append(p), log)
    _land(projector)
    failure = _media(index, "missing", error="别次抓拍", **wrong)
    projector.observe_ground_media((_media(1, "retry"), failure) if index == 2 else (failure,))
    projector.observe_video_capture(VideoCaptureEvent(1, "gui", 40 + index, True, 2, 8, index, str(index), "", "完成"))
    projector.observe_ground_media((_media(1), _media(2), _media()))
    assert [p["uavStatus"] for p in sent] == ["07", "09", "09", "08"]
    assert [p["data"]["pointNo"] for p in sent[1:3]] == ["23", "11"]
    assert not any("别次抓拍" in event.message for event in log.snapshot())


@pytest.mark.parametrize("matching_first", [True, False])
@pytest.mark.parametrize("other", [
    {"photo_no": "other"}, {"metadata": {"source_id": "gui", "sequence": 99}},
])
def test_early_same_point_failures_keep_each_capture_identity(matching_first, other):
    """目录先于抓拍且多次刷新，早到或晚到的同点异身份都不能覆盖真实失败。"""
    sent, log = [], EventLog()
    projector = UpstreamStatusProjector(lambda: "UAV", lambda p: not sent.append(p), log)
    projector.begin_mission(8, "inspection", (23,), source_id="gui", aircraft_id="A")
    match = _media(1, "missing", error="本次抓拍")
    stale = _media(1, "deleted", error="别次抓拍", **other)
    for record in ((match, stale) if matching_first else (stale, match)):
        for _ in range(2):
            projector.observe_ground_media((record,))
    projector.observe_ground_media((), "目录失联")
    projector.observe_video_capture(VideoCaptureEvent(1, "gui", 41, True, 2, 8, 1, "1", "", "完成"))
    projector.observe_result(CommandResult(1, 8, "waypoints", True, "完成"))
    projector.begin_landing(9)
    projector.observe_result(CommandResult(2, 9, "land", True, "完成"))
    projector.observe_ground_media((_media(),))
    assert [p["uavStatus"] for p in sent] == ["07", "0D"]
    assert sum("本次抓拍" in event.message for event in log.snapshot()) == 1
    assert not any("别次抓拍" in event.message for event in log.snapshot())


@pytest.mark.parametrize("metadata", [{"source_id": "gui"}, {"source_id": "gui", "sequence": 42}])
def test_matching_late_capture_keeps_failure_with_optional_sequence(metadata):
    """照片号匹配时旧目录可省略序列号；抓拍成功不能抵消交付失败。"""
    sent = []
    projector = UpstreamStatusProjector(lambda: "UAV", lambda p: not sent.append(p), EventLog())
    _land(projector)
    projector.observe_ground_media((_media(1, "retry"), _media(2, "missing", metadata=metadata)))
    projector.observe_ground_media((), "目录失联")
    projector.observe_video_capture(VideoCaptureEvent(1, "gui", 42, True, 2, 8, 2, "2", "", "完成"))
    projector.observe_ground_media((_media(),))
    assert [p["uavStatus"] for p in sent] == ["07", "0D"]


def test_first_capture_binds_source_before_video_can_finish():
    """任务尚无来源时不认领目录，抓拍补齐来源后须核实后点失败。"""
    sent = []
    projector = UpstreamStatusProjector(lambda: "UAV", lambda p: not sent.append(p), EventLog())
    projector.begin_mission(8, "inspection", (23, 11), aircraft_id="A")
    projector.observe_result(CommandResult(1, 8, "waypoints", True, "完成"))
    projector.begin_landing(9)
    projector.observe_result(CommandResult(2, 9, "land", True, "完成"))
    projector.observe_ground_media((_media(1, "retry"), _media(2, "missing"), _media()))
    assert [p["uavStatus"] for p in sent] == ["07"]
    projector.observe_video_capture(VideoCaptureEvent(1, "gui", 42, True, 2, 8, 2, "2", "", "完成"))
    assert [p["uavStatus"] for p in sent] == ["07", "0D"]


def test_usable_alternative_before_capture_still_wins():
    """到点前出现同一抓拍的可用备份，不把旧目录的候选直接升级为失败。"""
    sent = []
    projector = UpstreamStatusProjector(lambda: "UAV", lambda p: not sent.append(p), EventLog())
    projector.begin_mission(8, "inspection", (23,), source_id="gui", aircraft_id="A")
    projector.observe_ground_media((_media(1, "deleted"),))
    projector.observe_ground_media((_media(1, variant="rebuilt"), _media()))
    projector.observe_video_capture(VideoCaptureEvent(1, "gui", 41, True, 2, 8, 1, "1", "", "完成"))
    projector.observe_result(CommandResult(1, 8, "waypoints", True, "完成"))
    projector.begin_landing(9)
    projector.observe_result(CommandResult(2, 9, "land", True, "完成"))
    assert [p["uavStatus"] for p in sent] == ["09", "07", "08"]


@pytest.mark.parametrize(("capture", "expected"), [
    ("absent", "0D"), ("matching", "0D"), ("different", "08"),
])
def test_ready_after_arrival_does_not_erase_same_capture_failure(capture, expected):
    """后续目录曾把明确失败改成成功。只有抓拍身份不符时才排除该记录。"""
    sent, log = [], EventLog()
    projector = UpstreamStatusProjector(lambda: "UAV", lambda p: not sent.append(p), log)
    _land(projector)
    metadata = {"source_id": "gui", "sequence": 88 if capture == "different" else 42}
    failure = _media(2, "missing", metadata=metadata, error="图片丢失")
    projector.observe_ground_media((_media(1, "retry"), failure))
    projector.observe_ground_media((_media(1, "retry"), _media(2, metadata=metadata)))
    if capture != "absent":
        projector.observe_video_capture(VideoCaptureEvent(1, "gui", 42, True, 2, 8, 2, "2", "", "完成"))
    projector.observe_ground_media((_media(1), _media(2), _media()))
    assert [p["uavStatus"] for p in sent] == ["07", "09", "09", expected]
    expected_errors = 1 if expected == "0D" else 0
    assert sum("图片丢失" in event.message for event in log.snapshot()) == expected_errors
