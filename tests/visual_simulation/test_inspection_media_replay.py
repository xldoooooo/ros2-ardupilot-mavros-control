"""Resident recordings share the time axis but restart each encoder's PTS at zero."""

import json
from types import SimpleNamespace

import pytest
from PySide6.QtWidgets import QApplication

from visual_simulation.camera_rig import load_rig
from visual_simulation.inspection_media.rig_video import frame_path
from visual_simulation.recording import sha256
from visual_simulation.workbench import gimbal
from visual_simulation.workbench.rig_replay import ExposureIndex, ExposureMovie
from visual_simulation.workbench.routes import _media_routes


def test_qt_joins_navigation_movie_and_original_on_the_exact_source_frame(tmp_path):
    rig = load_rig("04")
    truth = {"seq": 17, "source_s": 1.0, "stamp_ns": 250}
    manifest = {"scene": {}, "experiment": {"camera_rig": rig},
                "rig_pipeline": {"session_id": "local"}, "rig_capture": {"origin_source_ns": 1_000_000_000}}
    record = SimpleNamespace(path=tmp_path, manifest=manifest,
                             at=lambda stream, t, max_age: truth if (stream, t, max_age) == ("truth", 2, 0) else None)
    index = ExposureIndex(record)
    down = index.cameras["down"]
    original = {"camera_id": "down", "rig_hash": rig["rig_hash"], "session_id": "local", "path": frame_path(down, 0),
                "width": down["width"], "height": down["height"], "sha256": "1" * 64, "seq": 0, "t": 2, "sample_ns": 250,
                "exposure_ns": 0, "source_s": 1.0, "source_ns": 0, "sample_delta_ns": 0, "frame": 17}
    navigation = dict(original, source_frame=17, frame=1)
    assert index.validate("down", navigation) == index.validate("down", original)
    for changes in ({"session_id": "other"}, {"source_frame": 18}, {"sample_ns": 251}, {"t": 2.01},
                    {"source_ns": 1, "sample_delta_ns": 1}):
        with pytest.raises(ValueError):
            index.validate("down", dict(navigation, **changes))
    stream = {"frames_path": "frames.jsonl", "video_path": "movie.mp4", "video_sha256": "digest"}
    movie = ExposureMovie(tmp_path, stream, {}, index)
    # The video is already indexed. Only the receipt-to-source join is under test.
    movie.video = SimpleNamespace(read=lambda _: SimpleNamespace(shape=(down["height"], down["width"], 3)))
    movie.pts = movie.offsets = {0: 0}
    movie.first_ns = 0
    movie.frames.write_text(json.dumps(dict(original, pts_ms=0)) + "\n")
    assert movie.read(navigation).shape[0] == down["height"]
    movie.frames.write_text(json.dumps(dict(original, pts_ms=0, sample_ns=251)) + "\n")
    with pytest.raises(ValueError, match="录像索引"):
        movie.read(navigation)


def test_each_resident_route_is_bound_to_wire_session_and_submission(tmp_path):
    events, rounds, submitted = [], [], []
    record = SimpleNamespace(path=tmp_path, streams={"events": events})
    point = {"x": 1, "y": 2, "z": 1, "yaw": 0, "is_inspection": True, "is_calibration": False,
             "continue_window": False}
    for i in (1, 2):
        command = f"run-{i}"
        endpoint = {"client": "SITL", "command_id": command}
        folder = f"media/round-{i:02d}"
        root = tmp_path / folder
        root.mkdir(parents=True)
        rounds.append({"round": i, "ticket": 3*i, "directory": folder, "endpoint": endpoint,
                       "command_id": command, "start_t": i*10, "end_t": i*10+8})
        events.append({"stage": "inspection", "t": i*10+1, "round": i, "endpoint": endpoint})
        # Identical waypoints, photos and client in both rounds. Only the command identity changes.
        submitted.append({"ticket": 3*i, "points": [point], "photo_nos": ["37A"], "t": i*10+2})
        payload = {"commandNo": "02", "type": 1, "id": f"route-{i}", "clientNo": "SITL",
                   "taskPoints": [{"index": 4, "x": 1, "y": 2, "z": 1, "forwardAngle": 0,
                                   "photoNo": "37A", "cameraAngle": 0}]}
        execute = {"commandNo": "03", "type": 1, "id": command, "clientNo": "SITL"}
        (root / "route.json").write_text(json.dumps({"payload": payload,
                                                     "points": [dict(point, pointNo=4, photoNo="37A")]}))
        (root / "wire.jsonl").write_text("".join(
            json.dumps({"receiver": "station", "frame": {"data": data}}) + "\n" for data in (payload, execute)))
    record.manifest = {"inspection": {"rounds": 2, "command_ids": ["run-1", "run-2"]}, "inspections": rounds}
    routes = list(_media_routes(record, submitted))
    assert [time for _, time, _ in routes] == [0, 12, 21, 22]
    assert routes[-1][0] == "第 2 轮 · 03 执行 #6"
    assert (routes[-1][2][0]["index"], routes[-1][2][0]["photo_no"]) == (4, "37A")
    with pytest.raises(ValueError, match="03"):
        list(_media_routes(record, [submitted[0], dict(submitted[1], t=12)]))
    (root / "route.json").write_bytes((root.parent / "round-01/route.json").read_bytes())
    with pytest.raises(ValueError, match="第 2 轮"):
        list(_media_routes(record, submitted))
    # Historical single-round recordings have no per-round directories or start events.
    (root.parent / "route.json").write_bytes((root / "route.json").read_bytes())
    record.manifest = {"inspection": {"endpoint": rounds[0]["endpoint"], "ticket": 3}}
    assert [r[0] for r in _media_routes(record, submitted[:1])] == ["02 原航线", "03 执行 #3"]


def test_resident_timeline_never_reuses_previous_round(tmp_path, monkeypatch):
    app = QApplication.instance() or QApplication([])
    closed = []

    class Replay:
        def __init__(self, path):
            self.session = path.parent.name

        def __len__(self):
            return 2

        def metadata(self, index):
            return {"time_base": "1/1000", "pts": index*33}

        def close(self):
            closed.append(self.session)

    monkeypatch.setattr(gimbal, "FlightReplay", Replay)
    rows = []
    for i, session in enumerate(["first", "second"], 1):
        folder = f"media/round-{i:02d}"
        root = tmp_path / folder
        public = root / "public/sitl" / session
        public.mkdir(parents=True)
        frames = [{"frame": j, "t": i*10.0 + j*.033, "pts_ms": j*33} for j in range(2)]
        (root / "gimbal.jsonl").write_text("".join(json.dumps(f)+"\n" for f in frames))
        rows.append({"directory": folder, "round": i, "ticket": i, "command_id": session, "photos": 1})
        entries = []
        for kind in ("video", "image"):
            path = public / kind
            path.write_text(session)
            entries.append({"ftp_path": f"/sitl/{session}/{kind}", "session_id": session,
                            "state": "ready", "kind": kind, "processed_sha256": sha256(path),
                            "metadata": {"command_id": session, "mission_sequence": i,
                                         "exposure": {"t": frames[1]["t"], "frame": 1}, "photo_no": "A", "point_no": 1}})
        (root / "inventory.json").write_text(json.dumps(entries))
    transport = SimpleNamespace(timer=SimpleNamespace(isActive=lambda: False))
    panel = gimbal.GimbalPanel(transport)
    shown = []
    monkeypatch.setattr(panel.capture, "video", lambda replay, i, frame: shown.append((replay.session, i)))
    try:
        panel.load(SimpleNamespace(path=tmp_path, manifest={"inspection": {"rounds": 2}, "inspections": rows}))
        assert panel.products.count() == 3
        assert "第 2 轮" in panel.products.itemText(2)
        panel.products.setCurrentIndex(2)
        monkeypatch.setattr(panel.capture, "photo", lambda path, meta: None)
        panel.display(20.033)
        assert panel.current["exposure"]["pts_ms"] == 33
        panel.display(10.0)
        panel.display(15.0)
        assert "无云台曝光" in panel.capture.caption.text()
        panel.display(20.001)
        assert panel.current["command_id"] == "second"
        panel.display(10.04)
        assert panel.current["command_id"] == "first"
        assert shown == [("first", 0), ("second", 0), ("first", 1)]
    finally:
        panel.capture.shutdown()
        panel.reset()
        panel.close()
        app.processEvents()
    assert closed == ["first", "second"]
