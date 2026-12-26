"""Check causal export, file boundaries and identity against an asynchronous 04 recording."""

import json

import numpy as np
import pytest

from visual_simulation.camera_rig import CameraRig, ExposureClock
from visual_simulation.layout import default_layout, layout_digests
from visual_simulation.recording import sha256, write_json
from visual_simulation.ue import record
from visual_simulation.ue.bridge import ORGAN, replay_states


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
             "crop": {"site": "fuyang", "binding_hash": digests["binding_hash"]}}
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


def test_sparse_replay_is_independent_of_delivery_order_and_volume(tmp_path, flight):
    out = tmp_path / "replay"
    summary = record.export(flight, out, max_bin_bytes=40)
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


def test_joint_source_clock_must_match_corresponding_truth(tmp_path, flight):
    path = flight / "timeline.jsonl"
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    rows[-1]["source_s"] = 1.032  # Previous drive, 2 ms before the actual exposure.
    _write(path, rows)
    with pytest.raises(ValueError, match="云台源帧"):
        record.export(flight, tmp_path / "out")


def test_frame_budget_split_starts_with_a_self_contained_snapshot(tmp_path, flight, monkeypatch):
    monkeypatch.setattr(record, "MAX_FRAMES", 3)
    out = tmp_path / "out"
    summary = record.export(flight, out)
    assert [v["frames"] for v in summary["volumes"]] == [3, 2]
    first, raw = next(replay_states(out / "replay-002.jsonl", "fuyang"))
    assert first["frame"] == 0 and first["t"] == 2.034 and first["offset_bytes"] == 0
    assert first["plant_source_s"] == 1.032 and np.frombuffer(raw, ORGAN)["delta"][0, 0] == 3
