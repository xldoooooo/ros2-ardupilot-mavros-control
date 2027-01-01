"""Read-only twin observation across status, station snapshots, DataFlash and recordings."""

import json
import math
from contextlib import ExitStack
from dataclasses import replace
from types import SimpleNamespace

import pytest

from ground_station_core.models import FlightMode, VehicleSnapshot, VideoServiceSnapshot
from ground_station_core.qt_ui.twin_telemetry import aircraft_hint, interpolate, project
from ground_station_core.vehicle_telemetry import VehicleTelemetry
from visual_simulation.twin.replay import Replay

# Force exact round trips across an IPC boundary that might otherwise coerce nanoseconds to doubles.
STAMP = 1_800_000_000_000_000_123


@pytest.fixture
def status():
    return VehicleSnapshot(
        onboard_available=True, connected=True, local_position_valid=True, active_mode=FlightMode.WAYPOINT,
        autopilot_mode="GUIDED", controller_active=True, waypoint_index=2, waypoint_count=5,
        x=1., y=2., z=3., vx=5., roll=.1, pitch=-.2, yaw=math.radians(179), target_x=4.,
        lease_owner="private-client", active_command_source_id="private-origin", navigation_detail="private-map",
    )


def test_existing_status_cache_is_read_only_and_conflict_revokes_display():
    """Exercise the generated message in memory. No ROS context, service, publisher or lease."""
    msg = pytest.importorskip("guided_interfaces.msg").ControlStatus()
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(STAMP, 10**9)
    msg.fcu_connected = msg.local_position_valid = msg.navigation_ready = True
    msg.navigation_frame = "odom"
    msg.control_mode = msg.MODE_HOVER
    msg.task_position.x = 1.25
    store = VehicleTelemetry("viewer")
    store.update(msg)
    samples = store.preview_samples(0)
    now = samples[-1][0]
    state = interpolate(project(store.snapshot(), samples, now), now)
    assert state["mode"] == "HOVER" and state["pose"][0] == 1.25
    assert state["stamp_ns"] == str(STAMP) and state["received_mono_ns"] == str(round(now * 1e9))
    assert store.preview_samples(0) == samples
    store.set_endpoint_conflict(True)
    assert not store.preview_samples(0)
    assert interpolate(project(store.snapshot(), samples, now), now)["pose"] is None


def test_pose_wrap_velocity_progress_and_unmodified_clocks(status):
    end = replace(status, x=2., vx=7., yaw=math.radians(-179), waypoint_index=3)
    data = project(end, ((10., STAMP, status), (10.1, STAMP + 100_000_000, end)), 10.1)
    wire = json.dumps(data, allow_nan=False)
    assert "private" not in wire
    state = interpolate(json.loads(wire), 10.185)
    assert state["pose"][:5] == pytest.approx([1.5, 2., 3., .1, -.2], abs=1e-6)
    assert abs(state["pose"][5]) == pytest.approx(math.pi)
    assert state["velocity"] == pytest.approx([6., 0., 0.])
    assert state["reference"] == [4., 0., 0.] and state["progress"] == [3, 5]
    assert state["kind"] == "estimate" and state["mode"] == "WAYPOINT"
    assert state["pose_stamps_ns"] == [str(STAMP), str(STAMP + 100_000_000)]
    assert state["age_s"] == pytest.approx(.085)
    assert interpolate(data, 10.7)["pose"][0] == 2.  # No extrapolation using the reported velocity.
    for now in (10., 10.91):
        late = interpolate(data, now)
        assert late["pose"] is None and not late["reference"] and late["reason"]
        assert late["stamp_ns"] == state["stamp_ns"] and late["received_mono_ns"] == state["received_mono_ns"]
    missing = interpolate(project(status, (), 12.), 12.)
    assert missing["pose"] is None and not missing["received_mono_ns"] and missing["age_s"] == -1


def test_tilted_map_uses_task_position_and_velocity_and_inverse_local_reference(status):
    # Task +Y rotates into FCU local +Z. FCU centre positions are already in task coordinates.
    q = math.sqrt(.5)
    mapped = replace(status, navigation_frame="map", navigation_map="/private/path",
                     task_to_local=(1., 2., 3., q, 0., 0., q), task_yaw=0., yaw=0., roll=0., pitch=0.,
                     task_position=(6., 7., 8.), task_velocity=(.1, .2, .3),
                     target_x=1., target_y=2., target_z=5.)
    data = project(mapped, ((10., STAMP, mapped),), 10.)
    assert "private" not in json.dumps(data, allow_nan=False) and len(data["map_id"]) == 16
    state = interpolate(data, 10.)
    assert state["pose"] == pytest.approx([6., 7., 8., -math.pi / 2, 0., 0.], abs=1e-6)
    assert state["velocity"] == [.1, .2, .3]
    assert state["reference"] == pytest.approx([0., 2., 0.], abs=1e-6)
    for bad in (replace(mapped, task_to_local=(0.,) * 7), replace(mapped, task_position=None),
                replace(mapped, navigation_ready=False), replace(mapped, pitch=math.nan)):
        invalid = project(bad, ((10., STAMP, mapped),), 10.)
        assert interpolate(invalid, 10.)["pose"] is None
        json.dumps(invalid, allow_nan=False)


def test_clock_discontinuity_relocation_or_invalid_sample_cuts_history(status):
    end = (10.1, STAMP, status)
    for before in (
        (10., STAMP + 1, status), (10.2, STAMP - 1, status), (10., STAMP - 500_000_000, status),
        (9., STAMP - 1, status), (10., STAMP - 1, replace(status, x=5.)),
        (10., STAMP - 1, replace(status, local_position_valid=False)),
        (10., STAMP - 1, replace(status, navigation_map="other")),
    ):
        data = project(status, (before, end), 10.1)
        assert len(data["samples"]) == 1 and data["break_mono_ns"] == "10100000000"
        assert interpolate(data, 10.1)["pose"][0] == 1.
    duplicate = project(status, ((10., STAMP, status), end), 10.1)
    assert interpolate(duplicate, 10.1)["pose"] is None
    unknown = project(status, ((10., 0, status), (10.1, 0, status)), 10.1)
    assert len(unknown["samples"]) == 2 and not interpolate(unknown, 10.1)["stamp_ns"]


def test_authoritative_invalidation_preserves_time_but_clears_pose_and_reference(status):
    samples = ((10., STAMP, status),)
    for invalid in (replace(status, connected=False), replace(status, reboot_in_progress=True),
                    replace(status, status_age_seconds=1.), replace(status, endpoint_conflict=True)):
        state = interpolate(project(invalid, samples, 10.1), 10.1)
        assert state["stamp_ns"] == str(STAMP) and state["age_s"] == pytest.approx(.1)
        assert state["pose"] is None and not state["reference"] and state["reason"]
    partial = replace(status, vx=math.nan, target_z=math.nan)
    state = interpolate(project(partial, ((10., STAMP, partial),), 10.1), 10.1)
    assert state["pose"] and not state["velocity"] and not state["reference"]
    json.dumps(state, allow_nan=False)


def test_later_arrival_keeps_its_mode_reference_and_pose_age(status):
    """One status arrived while Qt was updating receipts from the preceding snapshot."""
    old = replace(status, active_mode=FlightMode.HOVER, target_x=3., pose_age_seconds=.01)
    latest = replace(status, x=2., armed=True, target_x=5., pose_age_seconds=.4)
    data = project(old, ((10., STAMP, latest),), 10.01)
    state = interpolate(data, 10.1)
    assert state["stamp_ns"] == str(STAMP) and state["pose"][0] == 2.
    assert state["mode"] == "WAYPOINT" and state["armed"] and state["reference"][0] == 5.
    assert interpolate(data, 10.5)["pose"] is None
    assert project(old, ((10., STAMP, replace(latest, connected=False)),), 10.)["reason"]


def test_model_hint_only_uses_unambiguous_live_video_path():
    video = VideoServiceSnapshot(service_available=True, age_seconds=.1, state="ready")
    for number in ("01", "02", "03", "04"):
        live = replace(video, rtsp_url=f"rtsp://user:secret@host/uav0{number}/rectified")
        assert aircraft_hint(live) == number
        assert not aircraft_hint(replace(live, state="stale"))
    for url in ("rtsp://uav001/private", "rtsp://host/uav005/raw", "rtsp://[", "/uav001/raw"):
        assert not aircraft_hint(replace(video, rtsp_url=url))
    assert not aircraft_hint(None)


def test_stale_pose_and_velocity_are_not_refreshed_by_new_status(status, tmp_path):
    old = replace(status, velocity_age_seconds=1., pose_age_seconds=.65)
    data = project(old, ((10., STAMP, old),), 10.)
    current = interpolate(data, 10.01)
    assert current["pose"] and not current["velocity"]
    assert interpolate(data, 10.3)["pose"] is None
    path = tmp_path / "stale.jsonl"
    path.write_text(json.dumps({"t": 0., "now": 10.3, "session_id": "s", "telemetry": data}))
    with pytest.raises(ValueError, match="有效源戳"):
        Replay(path).station_samples()
    frozen = replace(status, pose_age_seconds=2.)
    assert project(frozen, ((11., STAMP + 1, frozen),), 11.)["reason"]


def test_recording_limit_preserves_only_complete_snapshots(tmp_path, status, monkeypatch):
    from visual_simulation.twin import __main__ as worker

    with ExitStack() as stack:
        request = {"source": "hardware", "record": False, "session_id": "s", "now": 10.,
                   "telemetry": project(status, ((10., STAMP, status),), 10.)}
        viewer = SimpleNamespace(request=request, record=None, record_warning="", root=tmp_path,
                                 stack=stack, source=SimpleNamespace(binding={}))
        path = tmp_path / "telemetry.jsonl"
        worker.Viewer.snapshot(viewer)
        assert not path.exists()
        request["record"] = True
        worker.Viewer.snapshot(viewer)
        before = path.read_bytes()
        monkeypatch.setattr(worker, "SNAPSHOT_LIMIT", len(before) + 1)
        request["now"] += .1
        worker.Viewer.snapshot(viewer)
        assert "停录" in viewer.record_warning and path.read_bytes() == before
    assert Replay(path).at(0)["stamp_ns"] == str(STAMP)


def test_station_replay_ages_original_samples_and_separates_sessions(tmp_path, status):
    trace = tmp_path / "station.jsonl"
    rows = [
        {"t": 0., "now": 10., "session_id": "first", "route": [[1, 2, 3]],
         "tags": [[1, 2, 0, 7]], "cloud": [[2, 1, 0]],
         "telemetry": project(status, ((10., STAMP, status),), 10.)},
        {"t": 1., "now": 11., "session_id": "first", "telemetry": project(status, (), 11.)},
        {"t": 1.5, "now": 11.5, "session_id": "first", "telemetry": project(status, ((11.5, 12, status),), 11.5)},
        {"t": 2., "now": 22., "session_id": "/private/new", "telemetry": project(status, ((22., 42, status),), 22.)},
    ]
    trace.write_text("".join(json.dumps(row) + "\n" for row in rows))
    replay = Replay(trace)
    assert replay.duration == 2. and replay.scene is None and replay.rig is None
    assert replay.at(0.)["route"] == [[1, 2, 3]] and replay.at(.5)["age_s"] == .5
    assert replay.at(.1)["tags"] == [[1, 2, 0, 7]] and replay.at(.1)["cloud"] == [[2, 1, 0]]
    assert not replay.at(1.5)["tags"] and not replay.at(1.5)["cloud"]
    assert replay.at(.9)["pose"] is None and replay.at(1.)["pose"] is None
    assert len({replay.at(t)["segment"] for t in (0., 1.5, 2.)}) == 3
    assert replay.at(2.)["stamp_ns"] == "42" and "private" not in json.dumps(replay.at(2.))
    rows[0]["telemetry"]["samples"][0]["pose"][0] = math.nan
    trace.write_text(json.dumps(rows[0]))
    with pytest.raises(ValueError, match="第 1 行"):
        Replay(trace)


def test_bin_replay_preserves_arm_numbers_source_clock_and_ekf_lanes(tmp_path, monkeypatch):
    from visual_simulation import flight

    path = tmp_path / "private.BIN"
    path.write_bytes(b"fixture")
    records = [
        {"source_us": us, "lane": lane, "pose": [x, 1., 2., 0., 0., 0.], "velocity": [1., 0., 0.]}
        for us, lane, x in [(1_100_000, 0, 0.), (1_200_000, 0, 1.), (1_300_000, 1, 2.)]
    ]
    events = [(1_000_000, "mode", 4), (1_175_000, "mode", 9)]
    flights = [flight.Flight(0), flight.Flight(1_000_000, ekf=records, events=events)]
    monkeypatch.setattr(flight, "read_flights", lambda _: flights)
    with pytest.raises(ValueError, match="ARM 1"):
        Replay(path)
    replay = Replay(path, 1)
    assert replay.flight_count == 2 and replay.duration == pytest.approx(.2)
    state = replay.at(.05)
    assert state["kind"] == "estimate" and state["source_us"] == 1_100_000
    assert state["pose"][0] == pytest.approx(.5) and state["record_s"] == pytest.approx(.15)
    assert state["mode"] == "MODE 4" and state["stamp_ns"] == "1100000000"
    assert replay.at(.08)["mode"] == "MODE 9"
    assert not state["received_mono_ns"] and state["age_s"] == -1
    assert replay.at(.15)["pose"][0] == 1. and replay.at(.2)["segment"] != state["segment"]
    assert "private" not in json.dumps(state) and path.read_bytes() == b"fixture"


def test_recording_truth_is_distinct_from_estimate_control_and_reference(tmp_path):
    scene = {"waypoints": [{"x": 2., "y": 3., "z": 4.}]}
    manifest = {"schema": 1, "mode": "sitl", "scene": scene, "started_ns": STAMP,
                "experiment": {"video": {"backend": "none"}}}
    (tmp_path / "manifest.json").write_text(json.dumps(manifest))
    pose = [0.] * 6
    rows = [
        {"stream": "truth", "t": 0., "pose": pose, "source_s": 1., "seq": 12,
         "stamp_ns": STAMP, "clock": "SITL", "monotonic_ns": 100},
        {"stream": "ekf", "t": 0., "pose": [4.] * 6},
        {"stream": "reference", "t": 0., "pose": [5.] * 6},
        {"stream": "status", "t": 0., "control_mode": 4, "waypoint_index": 1, "waypoint_count": 1},
        {"stream": "truth", "t": .1, "valid": False},
        {"stream": "truth", "t": 1., "pose": pose, "source_s": .5, "stamp_ns": 1, "clock": "SITL"},
    ]
    timeline = tmp_path / "timeline.jsonl"
    timeline.write_text("".join(json.dumps(row) + "\n" for row in rows))
    replay = Replay(timeline)
    state = replay.at(0.)
    assert replay.scene == scene and replay.rig is None and state["kind"] == "truth"
    assert state["pose"] == pose and state["reference"] == [5.] * 3 and state["route"] == [[2., 3., 4.]]
    assert state["mode"] == "WAYPOINT" and state["progress"] == [1, 1]
    assert state["received_mono_ns"] == "100" and state["source_frame"] == 12
    assert replay.at(.1)["pose"] is None and replay.at(.5)["pose"] is None
    assert replay.at(1.)["segment"] != state["segment"] and not replay.at(1.)["reference"]
