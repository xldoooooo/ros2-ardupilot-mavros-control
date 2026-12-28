"""Exercise rig editor round-trips and source-frame replay with generated test patterns."""

from __future__ import annotations

import hashlib
import json
import tarfile
from contextlib import nullcontext
from copy import deepcopy
from io import BytesIO
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from PySide6.QtGui import QVector3D
from PySide6.QtWidgets import QApplication

from tests.visual_simulation.test_workbench import until
from visual_simulation.camera import load_camera
from visual_simulation.camera_rig import ExposureClock, cameras, editable_rig, load_rig
from visual_simulation.experiment import load_experiment
from visual_simulation.inspection_media.rig_video import frame_path
from visual_simulation.recording import Recorder, Recording, write_json
from visual_simulation.scene import load_scene
from visual_simulation.workbench.rig_replay import ExposureIndex
from visual_simulation.workbench.settings import Settings
from visual_simulation.workbench.window import WorkbenchWindow


def _record(path, *, live=False, packed=False, direct=False):
    if direct:
        spec = editable_rig("04")
        for camera in spec["instances"]:
            camera["output_size"] = [160, 96]
        cfg = load_experiment("inspection04", camera_rig=spec)
        cfg["rig_video"] = "nvenc"
    else:
        cfg = load_experiment("inspection04", rig_retention="full")
    rig = cfg["camera_rig"]
    scene, lens = load_scene("standard"), load_camera("refresh")
    writer = Recorder(path, scene, lens, lens, cfg, 42, "sample")
    active = cameras(rig)
    clock = ExposureClock(active)
    writer.update(rig_pipeline={"session_id": clock.session_id})
    media = path / "media"
    media.mkdir()
    images = {}
    volume = path / "b-images-01abcdef-001.tar"
    archive = tarfile.open(volume, "x", format=tarfile.USTAR_FORMAT) if packed else nullcontext()
    with (path / "exposures.jsonl").open("w") as stream, archive as tar:
        for seq in range(3):
            stamp = 1. + seq/30
            writer.append("truth", t=stamp, pose=[0, 0, 1.25, 0, 0, 0], velocity=[0, 0, 0])
            for i, (name, camera) in enumerate(active.items()):
                image = np.zeros((camera["height"], camera["width"], 3), np.uint8)
                image[:, :, i] = 128 + seq * 60
                data = cv2.imencode(".jpg", image)[1].tobytes()
                target = frame_path(camera, seq)
                item = {"camera_id": name, "seq": seq, "frame": seq*4, "t": stamp, "fps": camera["fps"],
                        "exposure_ns": clock.time_ns(name, seq), "sample_ns": round(stamp*1e9), "path": target,
                        "sha256": hashlib.sha256(data).hexdigest(), "session_id": clock.session_id,
                        "rig_hash": rig["rig_hash"], "width": camera["width"], "height": camera["height"]}
                if seq == 2 and name == "gimbal_right":
                    stream.write(json.dumps(dict(item, status="drop", reason="test_drop"))+"\n")
                    continue
                if not packed or seq == 1:
                    destination = path / target
                    destination.parent.mkdir(parents=True, exist_ok=True)
                    destination.write_bytes(data)
                if seq == 1:
                    images[name] = dict(item, original_path="../" + target)
                if packed:
                    member = tarfile.TarInfo(target)
                    member.size = len(data)
                    item.update(volume=volume.name, jpeg_offset=tar.offset + tarfile.BLOCKSIZE, jpeg_bytes=len(data))
                    tar.addfile(member, BytesIO(data))
                stream.write(json.dumps(dict(item, status="ok"))+"\n")
                if name == "down":
                    writer.append("frames", **dict(item, frame=seq+1, source_frame=item["frame"]))
    command = "qt-rig"
    event = {"event_id": command+":1", "command_id": command, "point_no": 4, "photo_no": "A01-L01-B01",
             "exposure_ns": clock.time_ns("down", 1), "rig_hash": rig["rig_hash"], "images": images}
    (media / "events.jsonl").write_text(json.dumps(event) + "\n")
    write_json(media / "summary.json", {"command_id": command, "rig_hash": rig["rig_hash"]})
    inspection = {"command_id": command, "endpoint": {"client": "qt"}, "ticket": None}
    write_json(media / "route.json", {"payload": {"commandNo": "02", "clientNo": "qt", "taskPoints": []}})
    writer.close("running" if live else "complete", inspection=inspection)
    return event


def test_settings_preserve_frozen_assembly_and_require_one_backend(tmp_path, monkeypatch):
    app = QApplication.instance() or QApplication([])
    cfg = load_experiment("inspection04")
    form = Settings(None, cfg, 42)
    form.show()
    app.processEvents()
    assert form.updated() == cfg
    assert "gimbal2" in form.rig_info.text() and "仿真估计" in form.rig_info.text()
    form.rig.setCurrentText("03")
    assert "−Y" in form.rig_info.text() and "旧科研镜头在 +Y" in form.rig_info.text()
    form.rig.setCurrentText("04")
    assert not form.rate.isEnabled() and not form.calibration.isEnabled()
    form.ue.click()
    assert not form.gpu.isChecked()
    assert form.updated() == load_experiment("inspection04-ue")
    assert "2564.884 µs" in form.rig_info.text()
    form.gpu.click()
    assert form.updated() == cfg
    form.ue.click()
    form.rig.setCurrentText("04-fixed")
    changed = form.updated()
    assert "gate" in cameras(changed["camera_rig"])
    path = tmp_path / "camera_rig.json"
    monkeypatch.setattr("visual_simulation.workbench.settings.QFileDialog.getSaveFileName", lambda *_a: (str(path), ""))
    form.export_rig()
    assert load_rig(path) == changed["camera_rig"]
    form.rig.setCurrentText("01")
    monkeypatch.setattr("visual_simulation.workbench.settings.QFileDialog.getOpenFileName", lambda *_a: (str(path), ""))
    form.open_rig()
    assert form.updated() == changed
    assert "8333.333 µs，标准 2564.884 µs" in form.rig_info.text()
    form.ue.click()
    with pytest.raises(ValueError, match="backend"):
        form.updated()
    form.rig.setCurrentIndex(0)
    assert form.rate.isEnabled() and form.updated()["camera_rig"] is None
    assert cfg == load_experiment("inspection04")
    form.close()


def test_04_retention_tracks_inspection_and_keeps_an_explicit_choice():
    app = QApplication.instance() or QApplication([])
    form = Settings(None, load_experiment(), 42)
    form.rig.setCurrentText("04")
    form.inspection.click()
    assert form.updated()["rig_retention"] == "checkpoints"
    form.retention.setCurrentIndex(form.retention.findData("events"))
    form.ue.click()
    assert form.updated()["rig_retention"] == "events"
    form.inspection.click()
    assert not form.retention.isEnabled() and form.updated()["rig_retention"] == "full"
    form.inspection.click()
    assert form.updated()["rig_retention"] == "events"
    form.populate(load_experiment("inspection04", rig_retention="full"))
    assert form.updated()["rig_retention"] == "full"
    form.close()
    app.processEvents()


def test_failed_04_change_keeps_the_displayed_and_effective_backend_together(tmp_path, monkeypatch):
    from visual_simulation.cameras import schema

    app = QApplication.instance() or QApplication([])
    cfg = load_experiment("inspection04")
    form = Settings(None, cfg, 42)
    monkeypatch.setattr(schema, "CAMERAS", tmp_path)
    form.ue.click()
    app.processEvents()
    assert form.error.text() and "无法对照" in form.rig_info.text()
    assert form.gpu.isChecked() and not form.ue.isChecked()
    assert form.updated() == cfg
    form.close()


def test_two_side_originals_share_capture_event_and_never_substitute_a_missing_frame(tmp_path, monkeypatch):
    monkeypatch.delenv("VISUAL_SIM_UE", raising=False)
    monkeypatch.delenv("VISUAL_SIM_UE_PORT", raising=False)
    app = QApplication.instance() or QApplication([])
    event = _record(tmp_path / "session")
    w = WorkbenchWindow(record=tmp_path / "session")
    try:
        w.resize(1500, 920)
        w.show()
        app.processEvents()
        panel = w.rig_panel
        assert not panel.isHidden() and len(panel.views) == 2
        assert panel.photos.count() == 2
        panel.photos.setCurrentIndex(1)
        panel._select_photo(1)
        frames = [w.image, *[view for _, _, view in panel.views]]
        until(lambda: all(v.shown and v.shown[0] == v.target for v in frames))
        assert w.transport.t == event["images"]["down"]["t"]
        assert w.frame_details["capture"]["seq"] == 1
        assert panel.event[1] == event
        assert [v.picture.height() for v in frames] == [1200, 1080, 1080]
        # The navigation delivery index starts at one. All exposure labels start at zero.
        assert all("#1 " in v.caption.text() for v in frames)
        for i, view in enumerate(frames):
            color = view.picture.pixelColor(0, 0)
            assert (color.blue(), color.green(), color.red())[i] > 180
        w.transport.seek(1. + 2/30)
        assert not panel.event and not panel.photos.currentIndex()
        assert "test_drop" in frames[-1].note and not frames[-1].picture
        original = tmp_path / "session" / event["images"]["gimbal_left"]["path"]
        original.write_bytes(b"test-corrupt")
        w.transport.seek(1.)
        until(lambda: all(v.shown and v.shown[0] == v.target for v in frames))
        w.transport.seek(1. + 1/30)
        until(lambda: "摘要" in frames[1].note)
        assert frames[2].picture
        assert w.load_scene("standard") and not panel.views and panel.index is None
    finally:
        w.close()
        app.processEvents()


@pytest.mark.parametrize("live", [False, True])
def test_volume_reads_only_the_selected_original_and_keeps_business_stills(tmp_path, monkeypatch, live):
    monkeypatch.delenv("VISUAL_SIM_UE", raising=False)
    monkeypatch.delenv("VISUAL_SIM_UE_PORT", raising=False)
    app = QApplication.instance() or QApplication([])
    path = tmp_path / "packed"
    event = _record(path, live=live, packed=True)
    rows = list(map(json.loads, (path / "exposures.jsonl").read_text().splitlines()))
    # Damage two members with valid loose stills. Only selecting the event may use those stills.
    for row in rows:
        if row["seq"] == 1 and row["camera_id"] != "gimbal_right":
            with (path / row["volume"]).open("r+b") as stream:
                stream.seek(row["jpeg_offset"] + 8)
                stream.write(b"corrupt")
    window = WorkbenchWindow()
    try:
        assert window.open_record(path, live=live)
        panel = window.rig_panel
        views = [window.image, *(v for _, _, v in panel.views)]
        window.display(1.)
        until(lambda: all(v.picture and v.caption.text().startswith("原片 · #0 ") for v in views))
        assert all(not (path / row["path"]).exists() for row in rows if row["seq"] == 0)
        window.display(event["images"]["down"]["t"])
        until(lambda: all("摘要" in v.note and not v.picture for v in views[:2]))
        until(lambda: views[2].picture and "#1 " in views[2].caption.text())
        if not live:
            panel.photos.setCurrentIndex(1)
            panel._select_photo(1)
            until(lambda: all(v.picture and "#1 " in v.caption.text() for v in views))
            assert all("抓拍" in v.caption.text() for v in views[1:])
        (path / rows[0]["volume"]).unlink()
        window.display(1. + 2/30)
        until(lambda: all("本地缺少原片" in v.note and not v.picture for v in views[:2]))
    finally:
        window.close()
        app.processEvents()


def test_comparison_validates_its_own_clock_and_rejects_foreign_clearance(tmp_path, monkeypatch):
    monkeypatch.delenv("VISUAL_SIM_UE", raising=False)
    monkeypatch.delenv("VISUAL_SIM_UE_PORT", raising=False)
    app = QApplication.instance() or QApplication([])
    a, b = tmp_path / "a", tmp_path / "b"
    left, right = _record(a)["images"]["down"], _record(b)["images"]["down"]
    write_json(a / "metrics.json", {"rig_capture": {"session_id": right["session_id"]},
                                    "clearance": {"clearance_m": 1, "t": 1, "box": "rack", "part": "arm"}})
    manifest = json.loads((b / "manifest.json").read_text())
    del manifest["experiment"]["camera_rig"]
    write_json(b / "manifest.json", manifest)
    timeline = b / "timeline.jsonl"
    rows = list(map(json.loads, timeline.read_text().splitlines()))
    for row in rows:
        if row["stream"] == "frames" and row["seq"] == 1:
            row["session_id"] = left["session_id"]
    timeline.write_text("".join(json.dumps(r) + "\n" for r in rows))
    window = WorkbenchWindow(record=a)
    try:
        assert window.nearest.isHidden()
        window.compare_to(b)
        window.alignment.setCurrentIndex(0)
        window.image.source.setCurrentIndex(1)
        window.display(1.)
        assert window.frame_details["capture"]["session_id"] == right["session_id"]
        window.display(right["t"])
        assert window.frame_details is None and not window.image.info.isEnabled()
        window.image.source.setCurrentIndex(0)
        window.display(left["t"])
        assert window.frame_details["capture"]["session_id"] == left["session_id"]
    finally:
        window.close()
        app.processEvents()


def test_partial_live_rows_and_wrong_channels_are_never_displayed(tmp_path):
    path = tmp_path / "rig"
    event = _record(path, live=True)
    source = path / "exposures.jsonl"
    content = source.read_bytes()
    source.write_bytes(content[:-2])
    index = ExposureIndex(Recording(path))
    index.refresh()
    assert len(index.rows["gimbal_right"]) == 2
    with source.open("ab") as stream:
        stream.write(content[-2:])
    index.refresh()
    assert len(index.rows["gimbal_right"]) == 3
    with pytest.raises(ValueError, match="缺帧"):
        index.at("gimbal_right", 1. + 2/30)
    image = event["images"]["gimbal_left"]
    with pytest.raises(ValueError, match="通道"):
        index.validate("gimbal_right", image)
    with pytest.raises(ValueError, match="越出"):
        index.path("../other-run/original.jpeg")
    broken = deepcopy(event)
    broken["images"]["gimbal_left"]["sample_ns"] += 1
    with pytest.raises(ValueError, match="抓拍"):
        index.at("gimbal_left", image["t"], (path / "media", broken))
    source.write_bytes(b'{"camera_id":"unknown"}\n' + content)
    salvaged = ExposureIndex(Recording(path))
    with pytest.raises(ValueError, match="错路"):
        salvaged.refresh()
    assert salvaged.at("gimbal_left", image["t"])[1]["sha256"] == image["sha256"]


def test_reject_stale_layout_rig_and_invalid_sensor_selection_without_losing_the_previous_view(tmp_path, monkeypatch):
    monkeypatch.delenv("VISUAL_SIM_UE", raising=False)
    monkeypatch.delenv("VISUAL_SIM_UE_PORT", raising=False)
    app = QApplication.instance() or QApplication([])
    path = tmp_path / "session"
    _record(path)
    window = WorkbenchWindow(record=path)
    try:
        original = window.record
        index = window.rig_panel.index
        assert original and index
        options = original.manifest["experiment"]
        for changes in ({"rig_hash": "stale"}, {"layout_hash": "stale"},
                        {"experiment": dict(options, camera_rig="04")},
                        {"experiment": dict(options, sensors=["absent"])}):
            write_json(path / "manifest.json", dict(original.manifest, **changes))
            assert not window.open_record(path)
            assert window.record is original and window.rig_panel.index is index
    finally:
        window.close()
        app.processEvents()


def test_mounted_views_follow_recorded_optical_centres_and_never_attach_a_tripod(monkeypatch):
    """Exercise the Qt transforms before requiring a GPU-backed Quick window."""
    monkeypatch.delenv("VISUAL_SIM_UE", raising=False)
    monkeypatch.delenv("VISUAL_SIM_UE_PORT", raising=False)
    app = QApplication.instance() or QApplication([])
    window = WorkbenchWindow()
    panel = window.world
    captured = {}
    try:
        window.options = load_experiment(camera_rig="04-fixed", backend="egl")
        window._scene_changed(window.editor.scene)
        assert [panel.optic.itemText(i) for i in range(panel.optic.count())] == ["gimbal_left", "gimbal_right"]
        panel.world = SimpleNamespace(root=SimpleNamespace(setProperty=captured.__setitem__), farm=None)
        for side, label in [(-1, "gimbal_left"), (1, "gimbal_right")]:
            panel.optic.setCurrentText(label)
            panel._sync_mounts([0.] * 6, -1)
            lens = captured["mountedOptic"]
            assert lens["at"].z() == pytest.approx(side * 4.8)
            assert lens["rotation"].rotatedVector(QVector3D(0, 0, -1)).z() == pytest.approx(side)
            assert len(captured["mountedFrusta"]) == 24
        samples = {"gimbals": {"gimbal": [.3, 0, 0]}}
        panel.map.record = SimpleNamespace(at=lambda *_a, **_k: samples)
        panel._sync_mounts([0.] * 6, 2.)
        assert captured["mountedOptic"]["at"] != lens["at"]
        warnings = []
        panel.warning.connect(warnings.append)
        samples["gimbals"] = {"gimbal": [1]}
        panel._sync_mounts([0.] * 6, 3.)
        assert warnings and "云台实录" in warnings[0]
    finally:
        panel.world = panel.map.record = None
        window.close()
        app.processEvents()


def test_checkpoint_startup_and_photos_do_not_wait_for_unrelated_movies(tmp_path, monkeypatch):
    """The camera gate can open later and close earlier than the inspection round."""
    monkeypatch.delenv("VISUAL_SIM_UE", raising=False)
    monkeypatch.delenv("VISUAL_SIM_UE_PORT", raising=False)
    path = tmp_path / "gated"
    event = _record(path)
    manifest = json.loads((path / "manifest.json").read_text())
    manifest["experiment"]["rig_retention"] = "checkpoints"
    write_json(path / "manifest.json", manifest)
    summary = path / "media/summary.json"
    data = json.loads(summary.read_text())
    # No video file is needed for an original outside the window or a selected business still.
    data["per_camera"] = {
        name: dict(first_seq=1, last_seq=1, video_path=f"{name}.mp4", frames_path=f"{name}.jsonl",
                   video_sha256="0" * 64)
        for name in event["images"]
    }
    write_json(summary, data)
    app = QApplication.instance() or QApplication([])
    window = WorkbenchWindow(record=path)
    try:
        panel = window.rig_panel
        views = [window.image, *(view for _, _, view in panel.views)]
        assert panel.source.currentIndex() == 1
        until(lambda: all(v.picture and v.caption.text().startswith("原片 · #0 ") for v in views))
        panel.photos.setCurrentIndex(1)
        panel.photos.activated.emit(1)
        until(lambda: all(v.picture and "#1 " in v.caption.text() for v in views))
        assert window.frame_details["capture"]["seq"] == 1 and all("录像" not in v.caption.text() for v in views)
        window.transport.seek(1. + 2/30)
        until(lambda: all(v.picture and v.caption.text().startswith("原片 · #2 ") for v in views[:2]))
        assert not views[-1].picture and "test_drop" in views[-1].note
        assert all(not movie.error and movie.video is None for movies in panel.index.movies.values() for movie in movies)
    finally:
        window.close()
        app.processEvents()


@pytest.mark.parametrize("mode,name,channel", [("events", "gimbal_left", 1), ("checkpoints", "down", 0)])
def test_event_only_recording_uses_exact_per_camera_pts(tmp_path, monkeypatch, mode, name, channel):
    """Exercise a real local MJPEG stream with missing raw frames and a deliberate PTS mismatch."""
    from fractions import Fraction

    import av

    path = tmp_path / "compact"
    event = _record(path)
    manifest = json.loads((path / "manifest.json").read_text())
    manifest["experiment"]["rig_retention"] = mode
    write_json(path / "manifest.json", manifest)
    if name == "down":
        timeline = path / "timeline.jsonl"
        samples = list(map(json.loads, timeline.read_text().splitlines()))
        for sample in samples:
            if sample["stream"] == "frames":
                sample["retention"] = mode
        timeline.write_text("".join(json.dumps(r) + "\n" for r in samples))
    rows = [json.loads(line) for line in (path / "exposures.jsonl").read_text().splitlines()]
    for row in rows:
        if row["camera_id"] == name:
            row["retention"] = mode
    (path / "exposures.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    rows = [r for r in rows if r["camera_id"] == name]
    width, height = rows[0]["width"], rows[0]["height"]
    folder = path / "media"
    video = folder / "left.mkv"
    with av.open(str(video), "w") as container:
        track = container.add_stream("mjpeg", rate=30)
        track.width, track.height, track.pix_fmt = width, height, "yuvj420p"
        track.time_base = Fraction(1, 1000)
        for row in rows:
            target = path / row["path"]
            packet = av.Packet(target.read_bytes())
            packet.stream = track
            packet.time_base = Fraction(1, 1000)
            packet.pts = packet.dts = row["pts_ms"] = round(row["exposure_ns"] / 1e6)
            container.mux(packet)
            if row["seq"] != 1:
                target.unlink()
    # The down camera must also reject a valid PTS belonging to another exposure.
    rows[-1]["pts_ms"] = 0 if mode == "checkpoints" else rows[-1]["pts_ms"] + 1
    frames = folder / "left.jsonl"
    frames.write_text("".join(json.dumps(r) + "\n" for r in rows))
    summary = json.loads((folder / "summary.json").read_text())
    summary["per_camera"] = {name: {"video_path": video.name, "frames_path": frames.name,
                                    "video_sha256": hashlib.sha256(video.read_bytes()).hexdigest()}}
    write_json(folder / "summary.json", summary)
    index = ExposureIndex(Recording(path))
    index.refresh()
    list(index.add_round(folder, manifest["inspection"]))
    movie, = index.movies[name]
    try:
        assert index.event_only and index.movie_at(name, 1.) is movie
        assert movie.read(index.at(name, 1.)[1]).shape == (height, width, 3)
        assert movie.read(index.at(name, 1. + 1/30)[1])[0, 0, channel] > 180
        with pytest.raises(ValueError, match="PTS"):
            movie.read(index.at(name, 1. + 2/30)[1])
        exposure = index.at(name, 1. + 1/30, index.events[event["event_id"]])
        assert exposure[0].is_file()
    finally:
        movie.close()

    # Switching away from video clears an ordinary frame. An actual retained JPEG
    # at the next exposure must still be selectable on the same timeline.
    monkeypatch.delenv("VISUAL_SIM_UE", raising=False)
    monkeypatch.delenv("VISUAL_SIM_UE_PORT", raising=False)
    app = QApplication.instance() or QApplication([])
    window = WorkbenchWindow(record=path)
    try:
        panel = window.rig_panel
        view = window.image if name == "down" else next(
            view for _, selector, view in panel.views if selector.currentText() == name)
        assert panel.source.currentIndex() == 1 and mode in panel.source.toolTip()
        window.transport.seek(1.)
        until(lambda: view.picture and view.caption.text().startswith("录像 · #0"))
        panel.source.setCurrentIndex(0)
        panel.source.activated.emit(0)
        assert not view.picture and "未留原片" in view.note and "录像" in view.note
        window.transport.seek(event["images"][name]["t"])
        until(lambda: view.picture and view.caption.text().startswith("原片 · #1"))
    finally:
        window.close()
        app.processEvents()


def _direct_record(path):
    """Use CPU-encoded H.264 for a two-frame recording followed by one navigation sample."""
    from fractions import Fraction

    import av

    event = _record(path, direct=True)
    media = path / "media"
    summary = json.loads((media / "summary.json").read_text())
    summary.update(rig_video="nvenc", rig_retention="checkpoints", per_camera={})
    rows = list(map(json.loads, (path / "exposures.jsonl").read_text().splitlines()))
    for name, photo in event["images"].items():
        frames = [row for row in rows if row["camera_id"] == name and row["seq"] < 2]
        movie, index = media / f"{name}.mp4", media / f"{name}.jsonl"
        with av.open(str(movie), "w") as container:
            track = container.add_stream("libx264", rate=30)
            track.width, track.height, track.pix_fmt = photo["width"], photo["height"], "yuv420p"
            track.options = {"tune": "zerolatency", "preset": "ultrafast", "threads": "1"}
            for row in frames:
                target = path / row["path"]
                frame = av.VideoFrame.from_ndarray(cv2.imread(str(target)), format="bgr24")
                frame.pts, frame.time_base = row["seq"], Fraction(1, 30)
                packet, = track.encode(frame)
                row.update(encoding="h264", retention="checkpoints", h264_bytes=packet.size,
                           h264_sha256=hashlib.sha256(bytes(packet)).hexdigest(), keyframe=packet.is_keyframe,
                           jpeg_bytes=target.stat().st_size)
                container.mux(packet)
                if row["seq"] == 0:
                    row.update(jpeg_bytes=0, sha256=None)
                    target.unlink()
                else:
                    photo.update(row)
        index.write_text("".join(json.dumps(dict(r, pts_ms=round(r["exposure_ns"] / 1e6))) + "\n" for r in frames))
        summary["per_camera"][name] = dict(
            video_path=movie.name, frames_path=index.name, first_seq=0, last_seq=1, expected=len(frames),
            video_sha256=hashlib.sha256(movie.read_bytes()).hexdigest())
    write_json(media / "summary.json", summary)
    (media / "events.jsonl").write_text(json.dumps(event) + "\n")
    down = [row for row in rows if row["camera_id"] == "down"]
    gray = cv2.imread(str(path / down[2]["path"]), cv2.IMREAD_GRAYSCALE)
    down[2].update(encoding="mono8", retention="navigation", gray_bytes=gray.size,
                   gray_sha256=hashlib.sha256(gray).hexdigest(), jpeg_bytes=0, sha256=None)
    (path / "exposures.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    timeline = path / "timeline.jsonl"
    samples = list(map(json.loads, timeline.read_text().splitlines()))
    for sample in samples:
        if sample["stream"] == "frames":
            sample.update(down[sample["seq"]], frame=sample["frame"])
    timeline.write_text("".join(json.dumps(r) + "\n" for r in samples))
    return down


def test_direct_video_requires_real_jpeg_for_stills_and_clears_gray_only_frames(tmp_path, monkeypatch):
    monkeypatch.delenv("VISUAL_SIM_UE", raising=False)
    monkeypatch.delenv("VISUAL_SIM_UE_PORT", raising=False)
    app = QApplication.instance() or QApplication([])
    path = tmp_path / "direct"
    first, photo, gray = _direct_record(path)
    window = WorkbenchWindow(record=path)
    try:
        panel = window.rig_panel
        views = [window.image, *(view for _, _, view in panel.views)]
        until(lambda: all(v.picture and v.caption.text().startswith("录像 · #0") for v in views))
        with pytest.raises(ValueError, match="身份"):
            panel.index.movies["down"][0].read(dict(first, h264_bytes=first["h264_bytes"] + 1))
        with pytest.raises(ValueError, match="抓拍"):
            panel.index.validate_photo(first, first)
        with pytest.raises(ValueError, match="抓拍"):
            panel.index.validate_photo(dict(photo, jpeg_bytes=1), photo)
        with pytest.raises(ValueError, match="曝光"):
            panel.index.validate("down", dict(gray, path=first["path"], seq=0, exposure_ns=first["exposure_ns"]))
        panel.photos.setCurrentIndex(1)
        panel.photos.activated.emit(1)
        until(lambda: all(v.picture and "#1 " in v.caption.text() and "录像" not in v.caption.text() for v in views))
        window.transport.seek(gray["t"])
        # A stray JPEG at the logical path cannot supply missing navigation pixels.
        assert window.frame_details["capture"]["seq"] == 2 and window.image.info.isEnabled()
        assert not window.image.picture and "灰度摘要" in window.image.note
        window.transport.seek(first["t"])
        until(lambda: all(v.picture and v.caption.text().startswith("录像 · #0") for v in views))
        panel.source.setCurrentIndex(0)
        panel.source.activated.emit(0)
        assert all(not v.picture and "未留原片" in v.note for v in views)
        with (path / photo["path"]).open("ab") as stream:
            stream.write(b"x")
        panel.photos.setCurrentIndex(1)
        panel.photos.activated.emit(1)
        until(lambda: not window.image.picture and "JPEG 长度" in window.image.note)
    finally:
        window.close()
        app.processEvents()


@pytest.mark.parametrize("direct", [False, True])
def test_owned_checkpoint_preview_tracks_real_exposures_without_writing_jpegs(tmp_path, monkeypatch, direct):
    from visual_simulation.sitl.rig_outputs import PreviewReaders

    monkeypatch.delenv("VISUAL_SIM_UE", raising=False)
    monkeypatch.delenv("VISUAL_SIM_UE_PORT", raising=False)
    path = tmp_path / "compact-live"
    frames = _record(path, live=True, direct=direct)["images"]
    images = {name: (path / row["path"]).read_bytes() for name, row in frames.items()}
    for row in frames.values():
        (path / row["path"]).unlink()
    for source in ("timeline.jsonl", "exposures.jsonl"):
        rows = list(map(json.loads, (path / source).read_text().splitlines()))
        for row in rows:
            if row.get("seq") == 1 and row.get("camera_id") in frames:
                row.update(retention="checkpoints", jpeg_bytes=len(images[row["camera_id"]]))
                if direct:
                    row.update(encoding="h264", h264_bytes=37, h264_sha256="a" * 64, keyframe=True)
        (path / source).write_text("".join(json.dumps(row) + "\n" for row in rows))
    app = QApplication.instance() or QApplication([])
    window = WorkbenchWindow()
    readers = PreviewReaders(path, frames, transient=True)
    try:
        manifest = json.loads((path / "manifest.json").read_text())
        manifest["experiment"]["rig_retention"] = "checkpoints"
        manifest["rig_pipeline"]["preview_socket"] = readers.endpoint
        write_json(path / "manifest.json", manifest)
        window.show()
        window.pending = path
        assert window.open_record(path, live=True)
        until(lambda: readers.active == set(frames))
        for name, row in frames.items():
            readers.offer(row, images[name])
        window.display(frames["down"]["t"])
        views = [window.image, *(v for _, _, v in window.rig_panel.views)]
        until(lambda: all(v.picture and v.caption.text().startswith("实时预览 · #1") for v in views))
        assert window.frame_details["capture"]["seq"] == 1
        window.rig_panel.preview.click()
        until(lambda: readers.active == {"down"})
        window.transport.freeze.click()
        until(lambda: not readers.active)
        assert not any((path / row["path"]).exists() for row in frames.values())
    finally:
        window.pending = None
        window.close()
        readers.close()
        app.processEvents()


def test_live_preview_heartbeat_cannot_write_archives_and_stops_on_freeze(tmp_path, monkeypatch):
    monkeypatch.delenv("VISUAL_SIM_UE", raising=False)
    monkeypatch.delenv("VISUAL_SIM_UE_PORT", raising=False)
    path = tmp_path / "acquisition"
    _record(path, live=True)
    app = QApplication.instance() or QApplication([])
    w = WorkbenchWindow()
    try:
        w.show()
        assert w.open_record(path, live=True)
        app.processEvents()
        panel = w.rig_panel
        panel._subscribe()
        assert not list(path.glob(".preview-*"))
        w.pending = path
        assert w.open_record(path, live=True)
        app.processEvents()
        expected = {path / f".preview-{name}" for name in ("gimbal_left", "gimbal_right")}
        assert panel.preview_files == expected and all(p.read_bytes() == b"" for p in expected)
        panel.preview.click()
        assert all(not p.exists() for p in expected)
        panel.preview.click()
        assert all(p.exists() for p in expected)
        w.transport.freeze.click()
        assert all(not p.exists() for p in expected)
        w.transport.freeze.click()
        assert all(p.exists() for p in expected)
        w.pending = None
        assert w.load_scene("standard")
        assert all(not p.exists() for p in expected)
    finally:
        w.pending = None
        w.close()
        app.processEvents()
