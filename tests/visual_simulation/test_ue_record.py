"""Check causal export, file boundaries and identity against an asynchronous 04 recording."""

import json
import struct
import sys
import tarfile
from contextlib import nullcontext
from types import SimpleNamespace

import numpy as np
import pytest

from visual_simulation.camera_rig import CameraRig, ExposureClock
from visual_simulation.inspection_plan import build_plan
from visual_simulation.layout import default_layout, layout_digests
from visual_simulation.recording import (
    FLIGHT_FIELDS,
    capture_identity,
    sha256,
    write_json,
)
from visual_simulation.replay import check_recording, recording_inputs
from visual_simulation.ue import multicam, record, replay_delivery, sensor
from visual_simulation.ue.bridge import (
    ORGAN,
    replay_packets,
    replay_states,
    world_geometry,
)


class _Plant:
    """A single moving leaf in slot 2. Each tick produces a distinguishable sparse payload."""

    def __init__(self, *args):
        self.updates = 0

    def advance(self, row):
        self.source = row["source_s"]
        self.updates += 1

    def pack(self):
        table = np.zeros((3, 4), "f4")
        table[2, 0] = self.updates
        return table

    def diagnostics(self):
        return {"motor_source": "rpm", "rpm": [45.] * 4, "phase_rad": [self.source] * 4,
                "plant_source_s": self.source, "max_bend_m": self.updates}


def test_ue_submission_accounts_for_catchup_and_off_tick_without_extra_drives(tmp_path):
    """Measure the actual drive prefix once for a group, excluding diagnostics from the wire."""
    backend = multicam.Backend({}, "04-ue", "all", tmp_path, "session")
    backend.site, backend.layout, backend.motion = "fuyang", "layout", _Plant()
    backend.mux = SimpleNamespace(cameras={}, submit=lambda *args: args)
    samples = [{"source_s": i / 60} for i in range(4)]
    for frame, drive in enumerate((samples, [])):
        header, payload, timing = backend.submit(frame, [0.] * 6, 0.05, iter(drive), [], None)
        assert timing["drive_count"] == len(drive)
        assert all(timing[k] >= 0 and k not in header for k in ("physics_cpu_ms", "ue_pack_cpu_ms"))
        assert timing["plant_source_s"] == 0.05 and header["count"] == 1
        assert payload == struct.pack("<I4f", 2, 4, 0, 0, 0)


def _write(path, rows):
    path.write_text("".join(json.dumps(row) + "\n" for row in rows))


@pytest.fixture
def flight(tmp_path, monkeypatch):
    root = tmp_path / "flight"
    root.mkdir()
    hall = root / "hall.glb"
    hall.write_bytes(b"hall")
    monkeypatch.setattr(record, "checked_asset", lambda world, role: hall)
    monkeypatch.setattr(record, "Rig", lambda asset, origin: object())
    monkeypatch.setattr(record, "Motion", _Plant)
    layout = default_layout(aisles=2, bays=2)
    digests = layout_digests(layout)
    rig = CameraRig()
    write_json(root / "camera_rig.json", rig.snapshot)
    clock = ExposureClock(rig.cameras)
    capture = {name: {"expected": 2, "delivered": 2, "unsubscribed": 0} for name in rig.cameras}
    crossings = [{"start_index": 3, "end_index": 4, "from_aisle": "A01", "to_aisle": "A02"}]
    world = {"layout": layout, "origin": [0, 0, 0],
             "crop": {"site": "fuyang", "mesh_version": 2, "binding_hash": digests["binding_hash"]}}
    manifest = {"status": "complete", "mode": "sitl", "assets": {str(hall): sha256(hall)},
                "code": {}, "rig_hash": rig.rig_hash, "experiment": {"sensors": "all"},
                "scene": {"world": world, "layout_hash": digests["layout_hash"],
                          "inspection_plan": {"transitions": crossings}},
                "rig_pipeline": {"session_id": "s", "cameras": capture},
                "rig_capture": {"origin_source_ns": 1_000_000_000, "cameras": capture}}
    write_json(root / "manifest.json", manifest)
    write_json(root / "metrics.json", {"waypoints": [{"waypoint": 2, "t": 2.0}, {"waypoint": 3, "t": 2.034}]})
    timeline, joints, events = [], [], []
    plant = _Plant()
    for frame, millis in enumerate([0, 16, 32, 34, 50], 173):
        t, source = 2 + millis / 1000, 1 + millis / 1000
        pose = [0., 0., 1., millis / 500, .03, 0.]
        truth = {"stream": "truth", "seq": frame, "t": t, "source_s": source, "pose": pose}
        timeline.append(truth)
        if millis != 34:
            tick = dict(truth, stream="drive")
            plant.advance(tick)
            timeline.append(tick)
            rig.poses(pose, source)
        due = clock.due(millis * 1_000_000)
        if not due:
            continue
        poses = rig.exposed_poses(pose, source, [])
        joints.append({"stream": "rig", "t": t, "frame": frame, "gimbals": rig.gimbals})
        for event in due:
            name = event["camera_id"]
            spec = rig.cameras[name]
            path = root / ("frames" if name == "down" else "rig_frames/" + name) / f"{event['seq']+1:07d}.jpeg"
            path.parent.mkdir(exist_ok=True, parents=True)
            path.write_bytes(name.encode())
            event.update(t=t, frame=frame, source_s=source, source_ns=millis * 1_000_000,
                         sample_delta_ns=millis * 1_000_000 - event["exposure_ns"], session_id="s",
                         rig_hash=rig.rig_hash, status="ok", width=spec["width"], height=spec["height"],
                         T_world_camera=poses[name].tolist(), rectified=True, sha256=sha256(path),
                         jpeg_bytes=path.stat().st_size, path=path.relative_to(root).as_posix(), **plant.diagnostics())
            events.append(event)
    # Rig rows arrive asynchronously. The three readers can finish out of order.
    _write(root / "timeline.jsonl", timeline + joints)
    _write(root / "exposures.jsonl", reversed(events))
    return root


def test_shared_review_reuses_timeline_without_changing_any_replay_bytes(tmp_path, flight):
    from visual_simulation.review_inputs import indexed, shared_record

    marker = flight / "manifest.json"
    manifest = json.loads(marker.read_text())
    write_json(marker, dict(manifest, schema=1, started_ns=1, finished_ns=2))
    baseline = record.export(flight, tmp_path / "standalone", max_bin_bytes=40)
    with shared_record(flight) as data:
        rows = indexed(flight / "exposures.jsonl")
        data.recording()
        actual = record.export(flight, flight / "combined", max_bin_bytes=40)
        assert actual == baseline
        assert rows is indexed(flight / "exposures.jsonl")


def test_edited_source_cannot_publish_a_completed_replay(tmp_path, flight, monkeypatch):
    from visual_simulation.review_inputs import shared_record

    manifest = flight / "manifest.json"
    write_json(manifest, dict(json.loads(manifest.read_text()), schema=1, started_ns=1, finished_ns=2))
    output = tmp_path / "replay"

    def change_input(path, value):
        write_json(path, value)
        with (flight / "exposures.jsonl").open("ab") as ledger:
            ledger.write(b" ")

    monkeypatch.setattr(record, "write_json", change_input)
    with pytest.raises(ValueError, match="已改变"), shared_record(flight):
        record.export(flight, output)
    assert not output.exists()


def test_sparse_replay_is_independent_of_delivery_order_and_volume(tmp_path, flight, monkeypatch):
    solved = []
    original = CameraRig._solve

    def trace(self, pose, t, *args, **kwargs):
        solved.append(t)
        return original(self, pose, t, *args, **kwargs)

    monkeypatch.setattr(CameraRig, "_solve", trace)
    out = tmp_path / "replay"
    summary = record.export(flight, out, max_bin_bytes=40)
    assert solved == [1., 1.016, 1.032, 1.034, 1.05]
    assert any("旧记录缺少独立航次号" in message for message in summary["warnings"])
    assert summary == json.loads((out / "summary.json").read_text())
    assert (summary["drive_count"], summary["joint_count"], summary["state_count"]) == (4, 2, 5)
    assert summary["transitions"][0]["end_t"] == 2.034
    assert all(sha256(out / k) == digest for k, digest in summary["sha256"].items())
    rows = []
    for volume in summary["volumes"]:
        assert volume["bin_bytes"] == 40
        for i, (row, raw) in enumerate(replay_states(out / (volume["stem"] + ".jsonl"), "fuyang")):
            assert row["frame"] == i and row["global_frame"] == len(rows)
            assert row["source_frame"] == len(rows) + 173
            assert not {"captures", "protocol_version", "sensor"} & row.keys()
            assert np.frombuffer(raw, ORGAN)["id"].tolist() == [2]
            assert np.frombuffer(raw, ORGAN)["delta"][0, 0] == row["drive_index"] + 1
            rows.append(row)
    assert [r["offset_bytes"] for r in rows] == [0, 20, 0, 0, 20]
    assert rows[2]["gimbals"] == rows[0]["gimbals"] != rows[3]["gimbals"] == rows[4]["gimbals"]
    assert rows[3]["source_s"] == 1.034 and rows[3]["plant_source_s"] == 1.032
    assert rows[3]["pose"] != rows[2]["pose"] and rows[3]["phase_rad"] == rows[2]["phase_rad"]
    index = [json.loads(line) for line in (out / "frames.jsonl").read_text().splitlines()]
    assert [(e["global_frame"], e["observer_frame"]) for e in index] == [(0, 0)] * 3 + [(3, 1)] * 3
    assert all(rows[e["global_frame"]]["source_frame"] == e["frame"] for e in index)
    with pytest.raises(ValueError, match="新目录"):
        record.export(flight, out)


def test_legacy_plan_may_be_summary_only_but_cannot_change_at_a_seam(tmp_path, flight):
    manifest = json.loads((flight / "manifest.json").read_text())
    scene = manifest["scene"]
    plan = build_plan(scene["world"]["layout"], json.loads((flight / "camera_rig.json").read_text()))
    scene.update(inspection_plan=plan, waypoints=plan["waypoints"])
    scene["world"]["targets"] = plan["targets"]
    write_json(flight / "manifest.json", manifest)
    root = tmp_path / "legacy"
    info = record.export(flight, root, max_bin_bytes=40)
    assert "run_id" not in info and info["plan_hash"] == plan["plan_hash"]
    assert all(row["plan_hash"] == info["plan_hash"] for row, _, _ in record.Replay(root, "fuyang").states())

    def set_rows(path, rows):
        _write(path, rows)
        info["sha256"][path.name] = sha256(path)
        write_json(root / "summary.json", info)

    for part in info["volumes"]:
        path = root / (part["stem"] + ".jsonl")
        rows = list(map(json.loads, path.read_text().splitlines()))
        for row in rows:
            del row["plan_hash"]
        set_rows(path, rows)
    assert len(info["volumes"]) > 1
    assert len(list(record.Replay(root, "fuyang").states())) == info["state_count"]
    rows[0]["plan_hash"] = "0" * 64
    set_rows(path, rows)
    with pytest.raises(ValueError, match="plan_hash"):
        list(record.Replay(root, "fuyang").states(count=1))


def test_wrong_clock_metrics_cannot_supply_transition_times_or_coverage(tmp_path, flight):
    from visual_simulation.coverage import review_record

    metrics = json.loads((flight / "metrics.json").read_text())
    metrics["rig_capture"] = {"session_id": "s", "origin_source_ns": 1_000_000_001}
    write_json(flight / "metrics.json", metrics)
    with pytest.raises(ValueError, match="origin_source_ns"):
        review_record(flight)
    summary = record.export(flight, tmp_path / "replay")
    crossing, = summary["transitions"]
    assert crossing["start_t"] is crossing["end_t"] is None
    assert any("origin_source_ns" in message for message in summary["warnings"])


def test_recorded_rig_plan_and_mesh_are_bound_to_one_acquisition(tmp_path, flight):
    """Keep presentation edits independent while preventing a cross-flight or cross-version join."""
    manifest = json.loads((flight / "manifest.json").read_text())
    scene = manifest["scene"]
    world = scene["world"]
    layout = world["layout"]
    rig = json.loads((flight / "camera_rig.json").read_text())
    plan = build_plan(layout, rig)
    scene.update(inspection_plan=plan, waypoints=plan["waypoints"])
    world.update(asset=str(flight / "hall.glb"), targets=plan["targets"])
    write_json(flight / "inspection_plan.json", plan)
    write_json(flight / "scene.yaml", dict(layout, presentation={"show_fog": False}))
    manifest["experiment"].update(camera_rig=rig, video={"backend": "ue"})
    manifest["run_id"] = "test-flight"
    session = manifest["rig_pipeline"]["session_id"]
    manifest["rig_capture"]["session_id"] = session
    native = dict(world_geometry(world), revision=layout["revision"], binding_hash=world["crop"]["binding_hash"],
                  layout_hash=scene["layout_hash"], session_id=session, rig_hash=rig["rig_hash"],
                  geometry_sha256="a" * 64, organ_hash="b" * 64)
    write_json(flight / "native.json", native)
    pipeline = manifest["rig_pipeline"]
    pipeline["native_sha256"] = sha256(flight / "native.json")
    binding = dict(capture_identity(manifest, pipeline), stream="capture", t=0)
    timeline = flight / "timeline.jsonl"
    rows = list(map(json.loads, timeline.read_text().splitlines()))
    _write(timeline, [binding, *rows])
    write_json(flight / "manifest.json", manifest)
    output = tmp_path / "bound"
    summary = record.export(flight, output, max_bin_bytes=40)
    assert not summary["warnings"] and summary["organ_hash"] == native["organ_hash"]
    for state, _, captures in record.Replay(output, "fuyang").states():
        assert all(state[k] == summary[k] == binding[k] for k in FLIGHT_FIELDS)
        assert all(frame["session_id"] == session for frame in captures.values())
    write_json(output / "summary.json", dict(summary, source="demo"))
    with pytest.raises(ValueError, match="分卷回放"):
        record.Replay(output, "fuyang")
    write_json(output / "summary.json", summary)
    for key in ("run_id", "rig_hash", "session_id", "plan_hash", "hall_sha256", "binding_hash"):
        _write(timeline, [dict(binding, **{key: "foreign"}), *rows])
        with pytest.raises(ValueError, match="采集会话"):
            check_recording(flight, manifest)
    _write(timeline, [binding, *rows])
    with pytest.raises(ValueError, match="航次号"):
        check_recording(flight, {k: v for k, v in manifest.items() if k != "run_id"})
    with pytest.raises(ValueError, match="采集会话"):
        check_recording(flight, dict(manifest, rig_pipeline={k: v for k, v in pipeline.items() if k != "native_sha256"}))
    write_json(flight / "native.json", dict(native, organ_hash="other"))
    with pytest.raises(ValueError, match="native.json"):
        check_recording(flight, manifest)
    write_json(flight / "native.json", native)
    plan["waypoints"][0]["x"] += 1
    write_json(flight / "inspection_plan.json", plan)
    with pytest.raises(ValueError, match="巡检计划"):
        check_recording(flight, manifest)


@pytest.mark.parametrize("field", ["rig_hash", "t", "source_ns", "frame", "sha256", "phase_rad",
                                   "max_bend_m", "T_world_camera", "duplicate", "missing"])
def test_mismatches_do_not_publish_partial_replays(tmp_path, flight, field):
    path = flight / "exposures.jsonl"
    events = [json.loads(line) for line in path.read_text().splitlines()]
    if field == "duplicate":
        events.append(events[0])
    elif field == "missing":
        events.pop()
    else:
        events[0][field] = 0
    _write(path, events)
    with pytest.raises(ValueError):
        record.export(flight, tmp_path / "out")
    assert not (tmp_path / "out").exists()


def test_distinguish_unretained_originals_from_drops(tmp_path, flight):
    path = flight / "exposures.jsonl"
    events = [json.loads(line) for line in path.read_text().splitlines()]
    events[0]["retention"] = "events"
    events[1].update(status="drop", reason="overload", error="private diagnostic")
    for event in events[:2]:
        (flight / event["path"]).unlink()
    _write(path, events)
    manifest = json.loads((flight / "manifest.json").read_text())
    manifest["rig_capture"]["cameras"][events[1]["camera_id"]]["delivered"] = 1
    write_json(flight / "manifest.json", manifest)
    out = tmp_path / "out"
    stats = record.export(flight, out)["cameras"]
    assert stats[events[0]["camera_id"]]["events_only"] == 1
    assert stats[events[1]["camera_id"]]["dropped"] == 1
    assert sum(row["verified_originals"] for row in stats.values()) == 4
    rows = (out / "frames.jsonl").read_text()
    assert "private diagnostic" not in rows
    assert sum("path" in json.loads(line) for line in rows.splitlines()) == 4


@pytest.mark.parametrize("fault", [None, "not_enabled", "digest", "bytes"])
def test_checkpoint_down_is_distinct_from_a_verified_original(tmp_path, flight, fault):
    manifest = json.loads((flight / "manifest.json").read_text())
    manifest["experiment"].update(inspection=True, rig_retention="full" if fault == "not_enabled" else "checkpoints")
    write_json(flight / "manifest.json", manifest)
    path = flight / "exposures.jsonl"
    rows = [json.loads(r) for r in path.read_text().splitlines()]
    event = next(row for row in rows if row["camera_id"] == "down")
    event["retention"] = "checkpoints"
    (flight / event["path"]).unlink()
    if fault == "digest":
        event["sha256"] = "opaque"
    if fault == "bytes":
        event.pop("jpeg_bytes")
    _write(path, rows)
    out = tmp_path / "out"
    if fault:
        with pytest.raises(ValueError, match="原片保留策略"):
            record.export(flight, out)
        assert not out.exists()
        return
    summary = record.export(flight, out)
    stats = summary["cameras"]["down"]
    assert summary["rig_retention"] == "checkpoints"
    assert stats["ok"] == 2 and stats["events_only"] == stats["verified_originals"] == 1
    index = [json.loads(line) for line in (out / "frames.jsonl").read_text().splitlines()]
    item, = (row for row in index if row.get("retention") == "checkpoints")
    assert "path" not in item and item["sha256"] == event["sha256"] and item["jpeg_bytes"] == event["jpeg_bytes"]


@pytest.fixture
def verified_image(tmp_path, flight):
    """Verify one real USTAR image. Five other exposures have only local originals."""
    import cv2

    from visual_simulation.inspection_media.originals import verify_volumes

    log = flight / "exposures.jsonl"
    events = list(map(json.loads, log.read_text().splitlines()))
    image = events[0]
    path = flight / image["path"]
    ok, jpeg = cv2.imencode(".jpg", np.zeros((image["height"], image["width"]), "u1"))
    assert ok
    path.write_bytes(jpeg.tobytes())
    image.update(sha256=sha256(path), jpeg_bytes=path.stat().st_size)
    _write(log, events)
    volume = tmp_path / "b-images-test.tar"
    index, note = flight / "b-images-test.json", tmp_path / "handoff.json"
    write_json(index, {"version": 1, "files": [{k: image[k] for k in ("path", "sha256", "camera_id", "seq")}]})
    binding = {"rig_hash": image["rig_hash"], "exposures_sha256": sha256(log)}
    scene = json.loads((flight / "manifest.json").read_text())["scene"]
    write_json(note, dict(binding, index_sha256=sha256(index), layout_hash=scene["layout_hash"]))
    with tarfile.open(volume, "w:", format=tarfile.USTAR_FORMAT) as tar:
        tar.add(note, note.name)
        tar.add(index, index.name)
        tar.add(path, image["path"])
    slot = {image["camera_id"]: image["seq"]}
    part = dict(name=volume.name, index=index.name, index_sha256=sha256(index), count=1,
                first=slot, last=slot, bytes=volume.stat().st_size, sha256=sha256(volume))
    write_json(flight / "original-archive.json", dict(binding, version=1, scope="synthetic-jpeg", archives=[part]))
    return verify_volumes(flight, [volume]), path


def test_archived_original_requires_verified_bytes_and_only_when_missing(tmp_path, flight, verified_image):
    proof, image = verified_image
    local = record.export(flight, tmp_path / "local", originals=proof)
    assert all("verified_from_archive" not in camera for camera in local["cameras"].values())
    image.unlink()
    out = tmp_path / "out"
    with pytest.raises(FileNotFoundError):
        record.export(flight, out)
    with pytest.raises(ValueError, match="VerifiedOriginals"):
        record.export(flight, out, originals=proof.catalog)
    report = record.export(flight, out, originals=proof)
    assert report["sha256"] == local["sha256"]
    assert report["cameras"][image.parent.name]["verified_from_archive"] == 1
    assert sum(c["verified_originals"] for c in report["cameras"].values()) == 6
    assert not image.exists()


@pytest.mark.parametrize("fault", ["damaged", "directory", "link", "parent_link", "root_alias",
                                   "unarchived", "jpeg_bytes", "sha256"])
def test_verified_archive_cannot_mask_bad_files_or_identity(tmp_path, flight, verified_image, fault):
    proof, image = verified_image
    data = image.read_bytes()
    image.unlink()
    if fault == "damaged":
        image.write_bytes(bytes(len(data)))
    elif fault == "directory":
        image.mkdir()
    elif fault in ("link", "parent_link"):
        try:
            if fault == "link":
                image.symlink_to(tmp_path / "missing")
            else:
                real = image.parent.rename(tmp_path / "elsewhere")
                image.parent.symlink_to(real, target_is_directory=True)
        except OSError as exc:
            if getattr(exc, "winerror", None) == 1314:
                pytest.skip("当前 Windows 账户无权创建测试符号链接")
            raise
    elif fault == "root_alias":
        flight = flight / "frames" / ".."
    elif fault == "unarchived":
        (flight / "frames/0000001.jpeg").unlink()
    else:
        log = flight / "exposures.jsonl"
        events = list(map(json.loads, log.read_text().splitlines()))
        events[0][fault] = len(data) + 1 if fault == "jpeg_bytes" else "0" * 64
        _write(log, events)
    out = tmp_path / "out"
    with pytest.raises((OSError, ValueError)):
        record.export(flight, out, originals=proof)
    assert not out.exists()


def test_joint_source_clock_must_match_corresponding_truth(tmp_path, flight, monkeypatch):
    path = flight / "timeline.jsonl"
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    rows[-1]["source_s"] = 1.032  # Previous drive, 2 ms before the actual exposure.
    _write(path, rows)
    # Keep the readers alive. On Windows a suspended file reader can mask the
    # original clock error with a sharing violation during cleanup.
    readers = []
    for reader in (record.review_streams, record._sort_exposures):
        def track(*args, reader=reader):
            readers.append(reader(*args))
            return readers[-1]

        monkeypatch.setattr(record, reader.__name__, track)
    with pytest.raises(ValueError, match="云台源帧"):
        record.export(flight, tmp_path / "out")
    assert readers and all(reader.gi_frame is None for reader in readers)
    assert list(tmp_path.iterdir()) == [flight]


def test_frame_budget_split_starts_with_a_self_contained_snapshot(tmp_path, flight, monkeypatch):
    monkeypatch.setattr(record, "MAX_FRAMES", 3)
    out = tmp_path / "out"
    summary = record.export(flight, out)
    assert [v["frames"] for v in summary["volumes"]] == [3, 2]
    first, raw = next(replay_states(out / "replay-002.jsonl", "fuyang"))
    assert first["frame"] == 0 and first["t"] == 2.034 and first["offset_bytes"] == 0
    assert first["plant_source_s"] == 1.032 and np.frombuffer(raw, ORGAN)["delta"][0, 0] == 3


def test_native_snapshot_binds_a_replay_to_the_recorded_mesh(tmp_path, flight, monkeypatch):
    """Two sets of roof fixtures share a layout but may not share a lighting bake."""
    summary = record.export(flight, tmp_path / "replay")
    assert summary["mesh_version"] == 2
    folder = tmp_path / "fuyang"
    folder.mkdir()
    monkeypatch.setenv("VISUAL_SIM_UE_DATA", str(tmp_path))
    for file in ("geometry.bin", "organs.bin", "static.bin"):
        (folder / file).write_bytes(file.encode())
    layout = summary["layout_hash"]
    geo = sha256(folder / "geometry.bin")
    write_json(folder / "scene.json", {"farm": "fuyang", "layout_hash": layout, "mesh_version": 2,
                                      "hall_hash": summary["hall_hash"], "geometry_sha256": geo,
                                      "layout_id": summary["layout_id"], "revision": summary["layout_revision"],
                                      "binding_hash": summary["binding_hash"], "organ_hash": sha256(folder / "organs.bin")})
    scene = sha256(folder / "scene.json")
    write_json(folder / "bake.json", {"scene_sha256": scene, "geometry_sha256": geo,
                                     "sha256": sha256(folder / "static.bin")})
    assert multicam.check_data("fuyang", layout, recorded=summary)["scene_sha256"] == scene
    for key in ("layout_id", "layout_revision", "binding_hash", "geometry_sha256", "organ_hash"):
        with pytest.raises(ValueError, match="原生层"):
            multicam.check_data("fuyang", layout, recorded=summary | {key: "other"})
    for mismatch in ({"mesh_version": 3}, {"hall_hash": "other"}):
        with pytest.raises(ValueError, match="原生几何版本"):
            multicam.check_data("fuyang", layout, recorded=summary | mismatch)
        with pytest.raises(ValueError, match="原生几何版本"):
            multicam.check_data("fuyang", layout, recorded=mismatch)
    for key in ("mesh_version", "hall_hash"):
        with pytest.warns(RuntimeWarning, match="旧回放"):
            multicam.check_data("fuyang", layout, recorded={key: summary[key]})
    with pytest.warns(RuntimeWarning, match="旧回放"):
        multicam.check_data("fuyang", layout, recorded={"layout_hash": layout})
    # A standalone pair has no replay summary. Reject its declaration before creating a viewer.
    source = tmp_path / "bad.jsonl"
    state = {"frame": 0, "t": 0, "pose": [0]*6, "count": 0, "offset_bytes": 0, "layout_hash": layout}
    _write(source, [{**state, "mesh_version": 3}])
    source.with_suffix(".bin").write_bytes(b"")
    monkeypatch.setattr(sensor, "viewer", lambda *a, **kw: pytest.fail("viewer started with stale geometry"))
    args = SimpleNamespace(farm="fuyang", replay=source, camera_rig="04", sensors="all", start=0,
                           count=None, stride=1, port=None, observer=False, mega=None)
    with pytest.raises(ValueError, match="mesh_version"):
        multicam.replay_rig(args, tmp_path)
    args.replay = tmp_path / "fixed.jsonl"
    _write(args.replay, [state])
    args.replay.with_suffix(".bin").write_bytes(b"")
    write_json(tmp_path / "plan.json", {"mesh_version": 3, "source_sha256": sha256(args.replay)})
    with pytest.raises(ValueError, match="mesh_version"):
        multicam.replay_rig(args, tmp_path)


def test_missing_geometry_keeps_legacy_provenance(tmp_path, flight):
    root = tmp_path / "out"
    summary = record.export(flight, root)
    del summary["mesh_version"], summary["hall_hash"], summary["warnings"]
    write_json(root / "summary.json", summary)
    with pytest.warns(RuntimeWarning, match="旧分卷回放"):
        replay = record.Replay(root, "fuyang")
    known = {"mesh_version": 2, "hall_hash": "scene"}
    states = list(multicam.samples(replay, "fuyang", "04", geometry=known))
    assert len(states) == summary["state_count"]
    assert not known.keys() & replay.provenance().keys()
    assert all(not known.keys() & row.keys() for row, _ in states)


def test_replay_export_rejects_conflicting_native_geometry(tmp_path, flight):
    scene = json.loads((flight / "manifest.json").read_text())["scene"]
    write_json(flight / "native.json", {"layout_hash": scene["layout_hash"], "mesh_version": 3})
    with pytest.raises(ValueError, match="mesh_version"):
        record.export(flight, tmp_path / "wrong")
    assert not (tmp_path / "wrong").exists()


def test_preflightless_archive_preserves_known_mesh_and_sidecar_only_rig(flight):
    manifest = json.loads((flight / "manifest.json").read_text())
    crop = manifest["scene"]["world"]["crop"]
    del crop["mesh_version"]
    identity, rig = recording_inputs(flight, manifest)
    assert identity["mesh_version"] == 1 and rig["rig_hash"] == manifest["rig_hash"]
    assert any("网格版本" in message for message in identity["warnings"])
    assert "camera_rig" not in manifest["experiment"]
    crop["mesh_version"] = 999
    with pytest.raises(ValueError, match="mesh_version"):
        check_recording(flight, manifest)


@pytest.mark.parametrize(("file", "field", "value"), [
    ("replay-002.jsonl", "mesh_version", 3), ("frames.jsonl", "hall_hash", "other"),
])
def test_optional_geometry_must_agree_across_volumes(tmp_path, flight, file, field, value):
    root = tmp_path / "out"
    info = record.export(flight, root, max_bin_bytes=40)
    rows = list(map(json.loads, (root / file).read_text().splitlines()))
    rows[-1][field] = value
    _write(root / file, rows)
    info["sha256"][file] = sha256(root / file)
    write_json(root / "summary.json", info)
    with pytest.raises(ValueError, match=field):
        list(record.Replay(root, "fuyang").states(count=1))


def test_paired_file_replay_binds_late_geometry_without_changing_packets(tmp_path):
    source = tmp_path / "poses.jsonl"
    source.with_suffix(".bin").write_bytes(b"")
    rows = [{"frame": i, "t": i/30, "pose": [0]*6, "count": 0, "offset_bytes": 0} for i in range(2)]
    rows[1]["mesh_version"] = 2
    _write(source, rows)
    states = multicam.samples(source, "fuyang", "04", geometry={"mesh_version": 3})
    assert "mesh_version" not in next(states)[0]
    with pytest.raises(ValueError, match="mesh_version"):
        next(states)


def test_replay_one_session_through_split_with_off_tick_exposure(tmp_path, flight, monkeypatch):
    """A new volume can begin with a camera exposure between two physical ticks."""
    from visual_simulation.egl.rig_bench import _states

    monkeypatch.setattr(record, "MAX_FRAMES", 3)
    root = tmp_path / "out"
    info = record.export(flight, root)
    observer = []
    for t, packet in replay_packets(root, "fuyang"):
        size, = struct.unpack_from("<I", packet)
        row = json.loads(packet[4:4+size])
        assert not {"sensor", "captures", "protocol_version"} & row.keys()
        assert row["frame"] == row["global_frame"] == len(observer)
        assert row["offset_bytes"] == 0 and row["session_id"] == info["session_id"]
        assert t == row["t"] and len(packet[4+size:]) == ORGAN.itemsize
        observer.append(row)
    assert [row["observer_frame"] for row in observer] == [0, 1, 2, 0, 1]
    assert [row["source_ns"] for row in observer] == [0, 16_000_000, 32_000_000, 34_000_000, 50_000_000]
    # No new pose integration, even when seeking directly into a later volume.
    monkeypatch.setattr(CameraRig, "poses", lambda *a, **kw: pytest.fail("unexpected re-integration"))
    states = list(multicam.samples(root, "fuyang", "04", session_id="new"))
    assert [len(r["captures"]) for r, _ in states] == [3, 0, 0, 3, 0]
    assert {r["session_id"] for r, _ in states} == {"new"}
    assert states[2][1] == states[3][1]
    saved = next(r for r in map(json.loads, (root / "frames.jsonl").read_text().splitlines())
                 if r["camera_id"] == "gimbal_right" and r["seq"] == 1)
    args = SimpleNamespace(replay=root, start=3, count=1, sensors="gimbal_right")
    scene = json.loads((flight / "manifest.json").read_text())["scene"]
    (sought, payload), = _states(scene, CameraRig(), args)
    assert sought["session_id"] not in ("s", "new") and sought["frame"] == 3
    assert sought["source_ns"] == 34_000_000 and payload == states[3][1]
    capture, = sought["captures"]
    assert capture["seq"] == 1 and capture["exposure_ns"] == 33_333_333
    assert capture["source_frame"] == 176 and capture["T_world_camera"] == saved["T_world_camera"]
    assert not {"path", "sha256", "status"} & capture.keys()
    assert [r["frame"] for r, _ in multicam.samples(root, "fuyang", "04", stride=3)] == [0, 3]
    with pytest.raises(ValueError, match="超出"):
        list(multicam.samples(root, "fuyang", "04", start=4, count=2))


def test_directory_preserves_drops_and_unsubscribed_gaps(tmp_path, flight):
    path = flight / "exposures.jsonl"
    events = [json.loads(line) for line in path.read_text().splitlines()]
    missed = events.pop()
    drop = events[0]
    drop.update(status="drop", reason="overload")
    drop.pop("T_world_camera")
    _write(path, events)
    manifest = json.loads((flight / "manifest.json").read_text())
    counters = manifest["rig_capture"]["cameras"]
    counters[missed["camera_id"]].update(expected=1, delivered=1, unsubscribed=1)
    counters[drop["camera_id"]]["delivered"] -= 1
    write_json(flight / "manifest.json", manifest)
    root = tmp_path / "out"
    record.export(flight, root, max_bin_bytes=20)
    with pytest.warns(RuntimeWarning, match="丢帧"):
        rows = list(multicam.samples(root, "fuyang", "04"))
    assert [(q["camera_id"], q["seq"]) for row, _ in rows for q in row["captures"]] == [
        (e["camera_id"], e["seq"]) for e in reversed(events) if e["status"] == "ok"]


def test_rehashed_boundary_must_preserve_last_drive_payload(tmp_path, flight, monkeypatch):
    monkeypatch.setattr(record, "MAX_FRAMES", 3)
    root = tmp_path / "out"
    info = record.export(flight, root)
    binary = root / "replay-002.bin"
    damaged = bytearray(binary.read_bytes())
    damaged[5] ^= 1
    binary.write_bytes(damaged)
    info["sha256"][binary.name] = sha256(binary)
    write_json(root / "summary.json", info)
    with pytest.raises(ValueError, match="重复物理快照"):
        list(multicam.samples(root, "fuyang", "04", start=3, count=1))


def test_directory_rejects_wrong_scene_rig_and_v1(tmp_path, flight):
    root = tmp_path / "out"
    record.export(flight, root, max_bin_bytes=40)
    with pytest.raises(ValueError, match="场地"):
        next(replay_states(root, "jiande"))
    with pytest.raises(ValueError, match="布局"):
        next(multicam.samples(root, "fuyang", "04", layout_hash="other"))
    with pytest.raises(ValueError, match="装配"):
        next(multicam.samples(root, "fuyang", "03"))
    for path in (root, root / "replay.jsonl"):
        with pytest.raises(ValueError, match="camera-rig"):
            next(replay_packets(path, "fuyang", sensor="down"))
    with pytest.raises(ValueError, match="导出目录"):
        next(multicam.samples(root / "replay.jsonl", "fuyang", "04"))


@pytest.mark.parametrize(("file", "field"), [
    ("summary.json", "global_start"), ("summary.json", "state_count"), ("summary.json", "wrong_stem"),
    ("replay-002.bin", None), ("replay-002.jsonl", None), ("frames.jsonl", None),
    ("replay-002.jsonl", "session_id"), ("replay-002.jsonl", "layout_hash"), ("replay-002.jsonl", "rig_hash"),
    ("replay-002.jsonl", "source"), ("replay-002.jsonl", "camera_ids"),
    ("replay-002.jsonl", "frame"), ("replay-002.jsonl", "global_frame"), ("replay-002.jsonl", "source_ns"),
    ("replay-002.jsonl", "offset_bytes"), ("replay-002.jsonl", "t"), ("replay-002.jsonl", "drive_index"),
    ("replay-002.jsonl", "source_frame"), ("replay-002.jsonl", "gimbal_source_s"),
    ("frames.jsonl", "observer_frame"), ("frames.jsonl", "volume"), ("frames.jsonl", "frame"),
    ("frames.jsonl", "exposure_ns"), ("frames.jsonl", "seq"), ("frames.jsonl", "T_world_camera"),
    ("frames.jsonl", "session_id"), ("frames.jsonl", "rig_hash"),
    ("frames.jsonl", "missing"),
])
def test_replay_rejects_broken_digest_or_rehashed_bad_index(tmp_path, flight, file, field):
    root = tmp_path / "out"
    info = record.export(flight, root, max_bin_bytes=40)
    path = root / file
    if field is None:
        data = path.read_bytes()
        path.write_bytes(bytes([data[0] ^ 1]) + data[1:])
    elif file == "summary.json":
        if field == "wrong_stem":
            info["volumes"][1]["stem"] = "../foreign"
        elif field == "global_start":
            info["volumes"][1][field] = 0
        else:
            info[field] += 1
    else:
        rows = list(map(json.loads, path.read_text().splitlines()))
        if field == "missing":
            rows.pop()
        else:
            row = rows[-1] if file == "frames.jsonl" else rows[0]
            row[field] = {"frame": -1, "T_world_camera": [], "offset_bytes": 20}.get(field, 0)
        _write(path, rows)
        info["sha256"][file] = sha256(path)
    write_json(root / "summary.json", info)
    with pytest.raises(ValueError):
        list(multicam.samples(root, "fuyang", "04"))


@pytest.mark.parametrize("extra_reply", [False, True])
def test_sensor_directory_checks_each_digest_once_before_connecting(tmp_path, flight, monkeypatch, extra_reply):
    root, output = tmp_path / "out", tmp_path / "session"
    info = record.export(flight, root, max_bin_bytes=40)
    checked = []
    errors = {"wrong_route": 1} if extra_reply else {}

    def digest(file):
        checked.append(file.name)
        return sha256(file)

    def session(site, layout_hash, rig, sensors, folder, session_id, **opts):
        assert sorted(checked) == sorted(info["sha256"])
        assert site == "fuyang" and layout_hash == info["layout_hash"] and folder == output
        return nullcontext(SimpleNamespace(session_id=session_id, statistics=lambda: {
            "session_errors": errors, "required_errors": {}, "optional_errors": {}}))

    def deliver(mux, states, folder):
        session_id = mux.session_id
        assert [(r["frame"], r["session_id"]) for r, _ in states] == [(i, session_id) for i in range(1, 5)]
        return {"session_id": session_id, "transport": {"session_errors": {}}}

    monkeypatch.setattr(record, "sha256", digest)
    monkeypatch.setattr(multicam, "session", session)
    monkeypatch.setattr(replay_delivery, "deliver", deliver)
    cmd = ["sensor", "--replay", str(root), "--port", "18786", "--output", str(output), "--start", "1"]
    monkeypatch.setattr(sys, "argv", cmd)
    with pytest.raises(SystemExit):
        sensor.main()
    assert not output.exists()
    monkeypatch.setattr(sys, "argv", [*cmd, "--camera-rig", "04"])
    if extra_reply:
        with pytest.raises(SystemExit) as error:
            sensor.main()
        assert error.value.code != 0
    else:
        sensor.main()
    summary = json.loads((output / "delivery.json").read_text())
    assert summary["transport"]["session_errors"] == errors
    assert summary["recorded_source"]["volumes"] == 2
    assert summary["recorded_source"]["session_id"] == "s" != summary["session_id"]
    assert len(checked) == len(info["sha256"])
