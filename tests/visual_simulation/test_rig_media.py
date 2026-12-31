"""Multi-camera recording tests with synthetic exposures and private business callbacks."""

import hashlib
import json
import multiprocessing
import os
import queue
import signal
import subprocess
import sys
from collections import deque
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from ground_station_core.models import CommandResult
from visual_simulation.camera_rig import ExposureClock, cameras, editable_rig, load_rig
from visual_simulation.experiment import load_experiment
from visual_simulation.frames import inputs
from visual_simulation.inspection_media import Inspection, rig_video
from visual_simulation.inspection_media.__main__ import _wire
from visual_simulation.inspection_media.gimbal import PlateReader, _plate
from visual_simulation.inspection_media.handoff import (
    Handoff,
    archive_capacity,
    check_sync,
    render_capacity,
)
from visual_simulation.inspection_media.rig import RigStorage
from visual_simulation.inspection_media.rig_review import receipts, tracks
from visual_simulation.inspection_media.worker import SOURCE, Delivery, run
from visual_simulation.recording import ROOT
from visual_simulation.scene import load_scene
from visual_simulation.sitl.isolation import check_namespace, local_env
from visual_simulation.sitl.rig_feed import _Channel


def test_handoff_recovers_order_and_counts_tail_loss():
    received = []
    sink = Handoff(cameras("04"), "rig", lambda row: received.append(row["seq"]) is None)
    rows = [{"camera_id": "down", "session_id": "current", "rig_hash": "rig", "seq": i, "frame": i,
             "exposure_ns": i, "sample_ns": i} for i in range(8)]
    for row in rows:
        sink.expect(row)
    sink.receive(dict(rows[0], session_id="old"))
    sink.receive(rows[1])
    assert not received
    sink.receive(rows[0])
    sink.receive(rows[0])
    sink.receive(rows[2], "model")
    sink.receive(rows[3])
    sink.receive(rows[5])
    sink.receive(rows[6])
    stats = sink.finish()["down"]
    assert received == [0, 1, 3, 5, 6]
    assert stats["expected"] == 8 and stats["posted"] == 5
    assert stats["wrong_route"] == stats["duplicates"] == 1
    assert stats["out_of_order"] >= 1
    assert stats["losses"] == {"model": 1, "missing_reply": 2}


@pytest.mark.parametrize("fps", [30, 60])
def test_handoff_accounts_for_writer_and_rendering_without_evicting_saved_images(fps):
    """Reproduce full 04 writeback queues. A reservation can precede a storage rejection."""
    active = cameras("04")
    active["down"]["fps"] = fps
    sink = Handoff(active, "rig", lambda row: True)
    assert archive_capacity(active["down"]) >= 150 + 167
    assert render_capacity(active["down"]) == (8 if fps == 30 else 15)
    count = archive_capacity(active["down"]) + render_capacity(active["down"]) + 2
    rows = [{"camera_id": "down", "session_id": "test", "rig_hash": "rig", "seq": i, "frame": i,
             "exposure_ns": i, "sample_ns": i} for i in range(count)]
    for row in rows:
        sink.expect(row)
    sink.receive(rows[-1], "archive_overload")
    for row in rows[:-1]:
        sink.receive(row)
    stats = sink.finish()["down"]
    assert stats["posted"] == count - 1 and not stats["duplicates"]
    assert stats["losses"] == {"archive_overload": 1}


def test_plate_reader_uses_pixels_and_distinguishes_three_digits():
    """Read an actual small face with several visually similar labels in the library."""
    reader = PlateReader([{"id": n} for n in (1, 10, 100, 108, 109, 120)])
    frame = np.full((240, 320, 3), 61, np.uint8)
    for number in (100, 108, 109):
        frame[40:115, 80:155] = cv2.resize(_plate(number), (75, 75), interpolation=cv2.INTER_AREA)
        encoded = cv2.imencode(".jpg", frame)[1]
        assert set(reader.detect(encoded)) == {number}
    assert not reader.detect(cv2.imencode(".jpg", np.zeros_like(frame))[1])


def test_event_retention_requires_explicit_opt_in_and_full_navigation():
    media = object.__new__(Inspection)
    media.cameras = cameras("04")
    media.retention = "full"
    with pytest.raises(ValueError, match="不允许省略"):
        media.offer({"camera_id": "gimbal_left", "retention": "events"}, b"")
    media.retention = "events"
    with pytest.raises(ValueError, match="不允许省略"):
        media.offer({"camera_id": "down", "retention": "events"}, b"")
    with pytest.raises(ValueError, match="不允许省略"):
        media.offer({"camera_id": "down", "retention": "checkpoints"}, b"")
    media.retention = "checkpoints"
    media.cameras["down"]["outputs"]["record"] = False
    with pytest.raises(ValueError, match="不允许省略"):
        media.offer({"camera_id": "down", "retention": "checkpoints"}, b"")


def test_checkpoints_requires_inspection_and_navigation_recording():
    cfg = {"rig_retention": "checkpoints", "inspection": True, "correction": "multi", "video": {"backend": "ue"}}
    with pytest.raises(ValueError, match="rig_retention"):
        load_experiment(cfg)
    with pytest.raises(ValueError, match="rig_retention"):
        load_experiment(dict(cfg, camera_rig="04", inspection=False))
    with pytest.raises(ValueError, match="inspection"):
        load_experiment(dict(cfg, camera_rig="04", sensors="down"))
    rig = editable_rig("04")
    rig["instances"][0]["outputs"]["record"] = False
    with pytest.raises(ValueError, match="同步录像"):
        load_experiment(dict(cfg, camera_rig=rig))


@pytest.mark.parametrize("mode", ["full", "events", "checkpoints"])
def test_mixed_rate_originals_video_and_receipts(tmp_path, mode, monkeypatch):
    """Use real JPEGs, lane writers and MJPEG movies without ROS, networking or a renderer."""
    spec = editable_rig("04")
    for c in spec["instances"]:
        c["output_size"] = [160, 96]
        c["outputs"].update(ros=False, codec="mjpeg")
        if c["role"] == "navigation":
            c["fps"] = 60
    cfg = load_experiment({"camera_rig": spec, "rig_retention": mode, "inspection": True,
                           "correction": "multi", "video": {"backend": "ue"}})
    active, digest = cameras(cfg["camera_rig"]), cfg["camera_rig"]["rig_hash"]
    clock = ExposureClock(active)
    nav, delivered, exposures, packets = [], [], [], []
    diagnostics = dict(queued=0, physics_ms=0.5, rpm=[1200] * 4, plant_source_s=0.0)

    def complete(row, media, status):
        exposures.append(dict(row, status=status))

    feed = SimpleNamespace(cfg=cfg, renderer=SimpleNamespace(annotations=lambda *_a, **_k: {}),
                           _publish=lambda _row, jpeg: delivered.append(jpeg) is None)
    rec = SimpleNamespace(path=tmp_path, append=lambda _stream, **row: nav.append(row))
    source = SimpleNamespace(rec=rec, feed=feed, complete=complete, annotator=None,
                             previews=None, volumes=None, direct=False)
    media = object.__new__(Inspection)
    media.cameras, media.retention = active, mode
    media.handoff = Handoff(active, digest, lambda row: packets.append(row) is None)
    lanes = {n: _Channel(source, c) for n, c in active.items()}
    try:
        for i in range(6):
            for row in clock.due(clock.time_ns("down", i)):
                name = row["camera_id"]
                jpeg = cv2.imencode(".jpg", np.full((96, 160, 3), 10*i + len(name), np.uint8))[1].tobytes()
                row.update(frame=i, t=i/60, source_s=i/60, source_ns=row["exposure_ns"], sample_delta_ns=0,
                           session_id=clock.session_id, rig_hash=digest, sample_ns=i, sample_mono_ns=i, stamp_ns=i,
                           width=160, height=96, occluded=False, T_world_camera=np.eye(4).tolist(),
                           future_stage_ms=1.25, **diagnostics,
                           sha256=hashlib.sha256(jpeg).hexdigest(), jpeg_bytes=len(jpeg))
                if i < 5:
                    media.expect(row)
                lanes[name]._publish(row, media if i < 5 else None, None, jpeg)
    finally:
        for lane in lanes.values():
            lane.close()
    assert len(delivered) == len(nav) == 6 and len(packets) == 11
    assert all("saved_ns" not in r and hashlib.sha256(r["_jpeg"]).hexdigest() == r["sha256"] for r in packets)
    assert len({row["sha256"] for row in packets}) == len(packets)
    for i, row in enumerate(nav):
        assert row["seq"] == row["source_frame"] == i and row["frame"] == i + 1
        assert row["sha256"] == hashlib.sha256(delivered[i]).hexdigest() and row["jpeg_bytes"] == len(delivered[i])
        if mode == "checkpoints" and i < 5:
            assert row["retention"] == mode and "saved_ns" not in row and "write_s" not in row
            assert not (tmp_path / row["path"]).exists()
        else:
            assert "saved_ns" in row and (tmp_path / row["path"]).read_bytes() == delivered[i]
    path = tmp_path / "exposures.jsonl"
    path.write_text("".join(json.dumps(r) + "\n" for r in exposures))
    root = tmp_path / "media"
    root.mkdir()
    scene = {"waypoints": [{"index": 1}], "world": {"targets": []}}
    mission = {"mission_sequence": 1, "command_id": "synthetic"}
    request = dict(mission, sequence=1, waypoint_index=1, photo_no="CP1", arrival_ns=2)
    rig = RigStorage(root, tmp_path, scene, active, digest)
    finish = rig_video.Track.finish

    def verify(track, *args, **kwargs):
        assert all(not lane.worker.is_alive() for lane in rig.tracks.values())
        drained = track.stats["drain_ms"]
        finish(track, *args, **kwargs)
        assert track.stats["drain_ms"] == drained

    monkeypatch.setattr(rig_video.Track, "finish", verify)
    try:
        for packet in sorted(packets, key=lambda p: p["frame"]):
            group = rig.frame(packet, request)
            if group:
                rig.photo(request, group)
                request = None
        rig.finalize(mission, media.handoff.finish())
        (root / "inventory.json").write_text(json.dumps(rig.inventory))
        summary = dict(rig.summary(), terminal="08", command_id="synthetic", ticket=1, frames=3, rig_retention=mode)
    finally:
        rig.close()
    manifest = {"experiment": cfg, "scene": scene, "rig_pipeline": {"session_id": clock.session_id}}
    samples, (_, _, shots) = tracks(tmp_path, root, manifest, summary, {})
    assert len(samples) == 5 and len(shots) == 1 and shots[0]["images"].keys() == active.keys()
    for row in [*exposures, *nav, *shots[0]["images"].values()]:
        assert all(row[key] == value for key, value in diagnostics.items())
    for name, image in shots[0]["images"].items():
        assert image["frame"] == 2 and image["pts_ms"] == 33
        assert summary["per_camera"][name]["decoded"] == (5 if name == "down" else 3)
        assert (tmp_path / image["path"]).read_bytes() == (root / image["original_path"]).read_bytes()
        index = root / summary["per_camera"][name]["frames_path"]
        for row in map(json.loads, index.read_text().splitlines()):
            assert diagnostics.keys().isdisjoint(row) and row["future_stage_ms"] == 1.25
            assert "archive_depth" not in row and "archive_wait_s" not in row
    assert len(list((tmp_path / "frames").glob("*.jpeg"))) == (2 if mode == "checkpoints" else 6)
    assert len(list((tmp_path / "rig_frames").glob("*/*.jpeg"))) == (6 if mode == "full" else 2)
    if mode == "checkpoints":
        source = SimpleNamespace(path=tmp_path, streams={"frames": nav}, manifest={"scene": {"tags": []}})
        with pytest.raises(ValueError, match="逐帧下视原片"):
            next(inputs(source))
        original = path.read_text()
        down = next(row for row in exposures if row["camera_id"] == "down" and not row["seq"])
        path.write_text(original + json.dumps(down) + "\n")
        with pytest.raises(ValueError, match="曝光重复"):
            tracks(tmp_path, root, manifest, summary, {})
        path.write_text(original.replace(json.dumps(down), json.dumps(dict(down, jpeg_bytes=1))))
        with pytest.raises(ValueError, match="字节数"):
            tracks(tmp_path, root, manifest, summary, {})
        path.write_text(original.replace(json.dumps(down) + "\n", ""))
        with pytest.raises(ValueError, match="缺少对应曝光"):
            tracks(tmp_path, root, manifest, summary, {})
        path.write_text(original)
        (tmp_path / nav[2]["path"]).unlink()
        with pytest.raises(FileNotFoundError):
            tracks(tmp_path, root, manifest, summary, {})


def test_ipc_burst_cannot_starve_another_camera():
    media = object.__new__(Inspection)
    media.high_water, media.events = 0, queue.Queue()
    context = multiprocessing.get_context("spawn")
    media.credits = {n: context.BoundedSemaphore(1) for n in ("down", "side")}
    assert media._frame({"camera_id": "side"})
    assert not media._frame({"camera_id": "side"})
    assert media._frame({"camera_id": "down"})


@pytest.mark.parametrize("failure, expected", [
    (EOFError(), ("EOF", "pid=123", f"exitcode={-signal.SIGSEGV}", "SIGSEGV")),
    (queue.Full(), ("媒体事件队列已满",)),
    (OSError(), ("OSError",)),
    (TimeoutError("媒体进程未返回结果"), ("媒体进程未返回结果",)),
])
def test_delivery_failure_keeps_terminal_unknown(tmp_path, failure, expected):
    """Preserve IPC diagnostics in the saved summary without inventing a terminal."""
    def fail(*args, **kwargs):
        raise failure

    media = object.__new__(Inspection)
    media.root = tmp_path / "media"
    media.root.mkdir()
    media.rec = SimpleNamespace(path=tmp_path, seconds=lambda: 1, event=lambda *a, **kw: None)
    media.node = SimpleNamespace(extnav=None)
    media.rig = media.error = None
    media.round, media.slot, media.started = 1, -1, 0
    media.fps = media.capacity = 30
    media.dropped = media.source_drops = media.overload = media.high_water = 0
    media.events = SimpleNamespace(put=fail) if isinstance(failure, queue.Full) else queue.Queue()
    media.responses = SimpleNamespace(poll=lambda _: not isinstance(failure, TimeoutError), recv=fail)
    media.child = SimpleNamespace(pid=123, exitcode=None)
    media.child.join = lambda timeout: setattr(media.child, "exitcode", -signal.SIGSEGV)
    summary = media.finish(landed=True, error=None)
    assert summary == json.loads((media.root / "summary.json").read_text())
    assert summary["terminal"] is None and summary["error"].startswith("媒体交付结果未知")
    assert all(part in summary["error"] for part in expected)


def test_only_mandatory_capture_clocks_need_a_common_exposure():
    active = cameras("04-fixed")
    active["gate"]["phase_ns"] = 10_000_000
    active["down"]["fps"] = 60
    assert check_sync(active) == {"down", "gimbal_left", "gimbal_right"}
    active["gimbal_left"]["phase_ns"] = 10_000_000
    with pytest.raises(ValueError, match="无法同刻曝光"):
        check_sync(active)
    # Same phase to within rounded-nanosecond scheduling at a later sequence.
    active["gimbal_left"]["phase_ns"] = 33_333_333
    check_sync(active)
    active["gimbal_right"]["phase_ns"] = 33_333_334
    with pytest.raises(ValueError, match="无法同刻曝光"):
        check_sync(active)


def test_capture_backlog_preserves_later_groups_and_never_borrows_a_different_stop():
    """Simulate a slow lane, a stalled photo transaction and two outstanding requests."""
    submitted, recorded = [], []

    def submit(_photo, metadata, group, **_options):
        submitted.append((metadata["waypoint_index"], group["L"]["frame"]))
        return SimpleNamespace(done=lambda: False)

    def delivery():
        rig = object.__new__(RigStorage)
        rig.group_limit = archive_capacity(cameras("04")["down"])
        rig.tracks = {n: SimpleNamespace(submit=recorded.append) for n in ("L", "R", "down")}
        rig.primary, rig.snapshot, rig.paired, rig.pending = "L", {"L", "R"}, set(rig.tracks), {}
        rig.photos, rig.photo = SimpleNamespace(submit=submit), None
        sink = object.__new__(Delivery)
        sink.media, sink.scenario, sink.uuid = rig, "normal", "test"
        sink.peer = SimpleNamespace(route=SimpleNamespace(point_indexes=[1, 2], waypoints=[]))
        sink.pending = [{"waypoint_index": 1, "arrival_ns": 9}, {"waypoint_index": 2, "arrival_ns": 19}]
        sink.ready, sink.saving, sink.errors = deque(), None, []
        sink._publish_photo = lambda *_: None
        return sink

    def frame(sink, name, stamp, fdm=None):
        sink.frame({"camera_id": name, "frame": stamp, "sample_ns": stamp, "exposure_ns": stamp,
                    "fdm_arrival_ns": stamp if fdm is None else fdm, "posted_ns": 1000})

    sink = delivery()
    for name in ("L", "R", "down"):
        frame(sink, name, 9, fdm=8)  # Clock fit leads actual reception before the trigger.
    assert not submitted
    for name in ("L", "R", "down"):
        frame(sink, name, 10)
        frame(sink, name, 20)
    assert submitted == [(1, 10)] and len(sink.ready) == 1 and not sink.errors
    sink._collect_photo(wait=True)
    assert submitted == [(1, 10), (2, 20)] and len(recorded) == 9
    sink = delivery()
    submitted.clear()
    for name in ("L", "R", "down"):
        frame(sink, name, 20)
    assert submitted == [(2, 20)] and "检查点 1" in sink.errors[0]


def test_cpu_h264_keeps_missing_exposure_gap(tmp_path, monkeypatch):
    """Exercise the actual software fallback and the timestamps of an incomplete MP4."""
    movie = rig_video._movie

    def no_nvenc(path, camera, codec):
        if codec == "h264_nvenc":
            raise ValueError("simulated unavailable encoder")
        return movie(path, camera, codec)

    monkeypatch.setattr(rig_video, "_movie", no_nvenc)
    cam = cameras("04")["gimbal_left"]
    root = tmp_path / "media"
    track = rig_video.Track(root, tmp_path, "fallback", cam)
    try:
        assert track.stats["encoder"] == "libx264" and "NVENC" in track.stats["encoder_warning"]
        jpeg = cv2.imencode(".jpg", np.zeros((cam["height"], cam["width"], 3), np.uint8))[1].tobytes()
        for seq in (0, 1, 3):
            name = rig_video.frame_path(cam, seq)
            (tmp_path / name).parent.mkdir(parents=True, exist_ok=True)
            (tmp_path / name).write_bytes(jpeg)
            track.submit({"camera_id": cam["camera_id"], "path": name, "seq": seq,
                          "width": cam["width"], "height": cam["height"], "sha256": hashlib.sha256(jpeg).hexdigest(),
                          "sample_ns": seq, "arrival_ns": seq + 1, "exposure_ns": round(seq * 1e9 / cam["fps"])})
        with pytest.raises(ValueError, match="缺失 1"):
            track.finish({}, {"expected": 4, "wrong_route": 0, "duplicates": 0})
        assert track.stats["decoded"] == 3 and track.pts == [0, 33, 100]
        assert track.archive.inventory[-1]["state"] == "incomplete"
    finally:
        track.close()


def _exercise(record, *, stress=False):
    """Deliver real 02/03, JPEG, Matroska, inbox and 09/08 on synthetic callbacks only."""
    class Replies(list):
        send = list.append

        def close(self):
            pass

    check_namespace()
    scene = load_scene("fuyang")
    scene["waypoints"] = scene["waypoints"][:2]
    for i, point in enumerate(scene["waypoints"], 1):
        point["target_ids"] = {"gimbal_left": i, "gimbal_right": i + 2}
    source = editable_rig("04-fixed")
    for camera in source["instances"]:
        camera["outputs"]["codec"] = "mjpeg"
        if camera["camera_id"] == "down":
            camera["fps"] = 60
    rig = load_rig(source)
    active = cameras(rig)
    clock = ExposureClock(active)
    frames, images = [], {}
    for i in range(5):
        for row in clock.due(clock.time_ns("down", i)):
            name = row["camera_id"]
            cam = active[name]
            folder = record / ("frames" if name == "down" else "rig_frames/" + name)
            folder.mkdir(parents=True, exist_ok=True)
            path = folder / f"{row['seq'] + 1:07d}.jpeg"
            image = np.full((cam["height"], cam["width"], 3), 42 + i, np.uint8)
            if name.startswith("gimbal"):
                label = (1 if i < 4 else 2) + 2 * int(name == "gimbal_right")
                image[100:200, 140:240] = cv2.resize(_plate(label), (100, 100))
            jpeg = cv2.imencode(".jpg", image)[1].tobytes()
            if stress and name != "down":
                row["retention"] = "events"
                images[name, row["seq"]] = jpeg
            else:
                path.write_bytes(jpeg)
            row.update(session_id=clock.session_id, rig_hash=rig["rig_hash"], frame=i, t=i/60, fdm_arrival_ns=i,
                       sample_ns=i, stamp_ns=i, source_s=i/60, arrival_ns=i + 10, source_ns=row["exposure_ns"],
                       sample_delta_ns=0, sha256=hashlib.sha256(jpeg).hexdigest(), path=str(path.relative_to(record)),
                       width=cam["width"], height=cam["height"], T_world_camera=np.eye(4).tolist())
            frames.append(row)

    root = record / "media"
    root.mkdir()
    context = multiprocessing.get_context("spawn")
    events, replies = context.Queue(maxsize=64) if stress else queue.Queue(), Replies()
    normal_requests = []
    scenarios = ("normal",) if stress else ("normal", "missing", "failed_photo", "failed_video", "late_photo")
    if stress:
        (record / "exposures.jsonl").write_text("".join(json.dumps(dict(r, status="ok")) + "\n" for r in frames))
    for i, scenario in enumerate(scenarios):
        ticket = i * 3 + 1
        directory = root / scenario
        directory.mkdir()
        mode = "normal" if scenario == "missing" else scenario
        media = object.__new__(Inspection)
        media.events, media.high_water = events, 0
        media.credits = {n: context.BoundedSemaphore(8) for n in active}
        sink = Handoff(active, rig["rig_hash"], media._frame)
        media.cameras, media.handoff, media.retention = active, sink, "events" if stress else "full"
        for command in (("begin", (directory, mode)), ("bind", ticket), ("running", ticket), ("control", True)):
            events.put(command)
        # In the stress run one complete camera arrives after both capture commands.
        ordered = sorted(frames, key=lambda r: r["camera_id"] == "gimbal_right") if stress else frames
        for row in ordered:
            name = row["camera_id"]
            if row["frame"] in (1, 3) and name == "down":
                j = (row["frame"] + 1) // 2
                request = {"kind": 2, "waypoint_index": j, "photo_no": str(j), "sequence": j + i * 2,
                           "source_id": SOURCE, "mission_sequence": ticket, "stamp_ns": j, "arrival_ns": row["sample_ns"]}
                if scenario == "normal":
                    normal_requests.append(request)
                events.put(("capture", request))
            sink.expect(row)
            # A broken optional camera must not stall or invalidate a healthy required group.
            failed = name == "gate" or (scenario == "missing" and name == "gimbal_right" and row["frame"] == 0)
            if failed:
                media.drop(row, "model")
            else:
                media.offer(row, images.get((name, row["seq"])))
        events.put(("result", CommandResult(0, ticket, "waypoints", True, "completed")))
        events.put(("control", False))
        events.put(("result", CommandResult(1, ticket + 1, "land", True, "landed")))
        events.put(("finish", {"landed": True, "dropped": 0, "error": None, "channels": sink.finish()}))
    events.put(("close", None))
    if stress:
        # Exercise the actual spill-free IPC path in a child process.
        receiver, sender = context.Pipe(duplex=False)
        child = context.Process(target=run, args=(root, scene, events, sender),
                                kwargs={"cameras": active, "rig_hash": rig["rig_hash"], "credits": media.credits})
        child.start()
        sender.close()
        try:
            for _ in range(2):
                assert receiver.poll(15)
                replies.append(receiver.recv())
            child.join(15)
            assert child.exitcode == 0
            assert all(c.get_value() == 8 for c in media.credits.values())
        finally:
            if child.is_alive():
                child.kill()
                child.join()
            receiver.close()
            events.close()
            events.join_thread()
    else:
        run(root, scene, events, replies, cameras=active, rig_hash=rig["rig_hash"])
    rows = replies[1::2]
    expected = ["08"] if stress else ["08", "0D", "0D", "0D", "08"]
    assert [s["terminal"] for s in rows] == expected, replies
    assert len({s["command_id"] for s in rows}) == len(rows)
    summary = rows[0]
    folder = root / "normal"
    route = json.loads((folder / "route.json").read_text())
    statuses, reports, terminal = _wire(folder, route, summary)
    assert statuses == ["02", "03", "09", "09", "07", "08"]
    assert summary["photos"] == 2 and summary["photos_by_camera"] == {"gimbal_left": 2, "gimbal_right": 2}
    assert [summary["per_camera"][n]["decoded"] for n in active] == [5, 3, 3, 0]
    assert list(summary["optional_errors"]) == ["gate"]
    manifest = {"scene": scene, "experiment": {"camera_rig": rig, "sensors": "all"}}
    if stress:
        summary["rig_retention"] = manifest["experiment"]["rig_retention"] = "events"
        for name in ("gimbal_left", "gimbal_right"):
            present = sorted(p.name for p in (record / "rig_frames" / name).glob("*.jpeg"))
            assert present == ["0000002.jpeg", "0000003.jpeg"]
    else:
        assert rows[1]["per_camera"]["gimbal_right"]["missing"] == 1
        assert rows[2]["rejected_transfer_only"] and rows[3]["rejected_transfer_only"]
        for scenario, item in zip(scenarios[1:], rows[1:], strict=True):
            tracks(record, root / scenario, manifest, item, route)
        fragment = root / "failed_video/cameras/gimbal_left/received.mkv"
        fragment.write_bytes(b" " * 32)
        with pytest.raises(ValueError, match="残片"):
            tracks(record, root / "failed_video", manifest, rows[3], route)
    samples, evidence = tracks(record, folder, manifest, summary, route)
    shots = evidence[2]
    for sample in samples:
        sample["pose"] = [0, 0, 0]
    points = receipts(folder, summary, manifest, route, reports, terminal, normal_requests, samples, evidence)
    assert all(p["read_from_pixels"] == {"gimbal_left": True, "gimbal_right": True} for p in points)
    assert [set(p["pts_ms"].values()) for p in points] == [{33}, {67}]
    assert [p["request_to_sample_ms"] for p in points] == [1e-6, 1e-6]
    partial = receipts(folder, dict(summary, terminal="0D"), manifest, route, reports[:1], terminal,
                       normal_requests, samples, evidence)
    assert partial[1]["request_to_09_ms"] is None
    with pytest.raises(ValueError, match="09"):
        receipts(folder, summary, manifest, route, reports[:1], terminal, normal_requests, samples, evidence)
    assert len(samples) == 5 and [e["images"]["down"]["frame"] for e in shots] == [2, 4]
    assert all(set(e["images"]) == {"down", "gimbal_left", "gimbal_right"} for e in shots)
    assert all(len({image["exposure_ns"] for image in e["images"].values()}) == 1 for e in shots)
    # The side exposure at sequence zero has no photo. Changing its source ID keeps the SHA and file size.
    log = record / "exposures.jsonl"
    if not stress:
        manifest["run_id"] = "current"
        log.write_text("".join(json.dumps(dict(r, status="ok", jpeg_bytes=(record / r["path"]).stat().st_size))
                               + "\n" for r in frames))
        tracks(record, folder, manifest, summary, route)
    rows = [json.loads(s) for s in log.read_text().splitlines()]
    lane = next(row for row in rows if row["camera_id"] == "gimbal_left" and row["seq"] == 0)
    lane["frame"] += 1
    original = log.read_bytes()
    log.write_text("".join(json.dumps(r) + "\n" for r in rows))
    assert log.stat().st_size == len(original)
    with pytest.raises(ValueError, match="源帧"):
        tracks(record, folder, manifest, summary, route)
    log.write_bytes(original)
    right = folder / shots[0]["images"]["gimbal_right"]["original_path"]
    left = folder / shots[0]["images"]["gimbal_left"]["original_path"]
    right.write_bytes(left.read_bytes())
    with pytest.raises(ValueError, match="摘要"):
        tracks(record, folder, manifest, summary, route)


@pytest.mark.integration
def test_multicamera_worker_in_private_network(tmp_path):
    command = [
        "unshare", "--map-root-user", "--net", "--ipc", "--mount", "--pid", "--fork",
        "--kill-child", "--mount-proc", "--", "bash", "-ec",
        'ip link set lo up; mount -t tmpfs -o mode=1777 tmpfs /dev/shm; exec "$@"',
        "test-rig-media", sys.executable, os.path.abspath(__file__), str(tmp_path),
    ]
    subprocess.run(command, check=True, env={**local_env(), "PYTHONPATH": str(ROOT)}, cwd=ROOT, timeout=60)


if __name__ == "__main__":
    _exercise(Path(sys.argv[1]))
    _exercise(Path(sys.argv[1]) / "stress", stress=True)
