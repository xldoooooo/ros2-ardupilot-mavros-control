"""Offline station observer tests. No real vehicle, viewer installation, ROS or GPU required."""

import json
import struct
import time
from dataclasses import replace
from unittest.mock import Mock

import pytest

from ground_station_core.config import HARDWARE_DOMAIN_ID
from ground_station_core.models import FlightMode, VehicleSnapshot, VideoServiceSnapshot
from ground_station_core.qt_ui import digital_twin
from ground_station_core.qt_ui.preview_scene import SceneFrame
from ground_station_core.qt_ui.twin_telemetry import project
from tests.support.qt import _close_window, _wait_for, _window, _window_factory
from visual_simulation.recording import TimelineTail, sha256
from visual_simulation.scene import load_scene
from visual_simulation.sitl import isolation
from visual_simulation.twin import assets
from visual_simulation.twin.source import Source
from visual_simulation.ue.bridge import MAX_HEADER


@pytest.fixture
def station(tmp_path):
    window, ros = _window(VehicleSnapshot(), factory=_window_factory(tmp_path))
    window._auto_connect_timer.stop()
    try:
        yield window, ros
    finally:
        window.twin.shutdown()
        _close_window(window)


def test_no_ue_no_client_and_useful_error(station, tmp_path, monkeypatch):
    """The optional subprocess must report a missing package before touching any client."""
    window, ros = station
    monkeypatch.setenv("VISUAL_SIM_TWIN_UE", str(tmp_path / "missing"))
    assert window.twin.link is None and not window.twin.button.isChecked()
    window.twin.button.click()
    _wait_for(lambda: not window.twin.button.isChecked())
    assert "未安装" in window.twin.status and window.preview.isEnabled()
    assert not window._environment_active and not window._simulation.active and not ros.start_calls and not ros.calls


def test_missing_glb_never_starts_layout_generation(tmp_path, monkeypatch):
    """Opening a read-only preview must not turn into an unbudgeted model export."""
    scene = load_scene("strawberry_fuyang")
    scene["world"].update(layout={"layout_id": "missing"}, asset=str(tmp_path / "hall.glb"))
    prepare = Mock(side_effect=AssertionError("unexpected layout export"))
    monkeypatch.setattr("visual_simulation.factory.multihall.prepare", prepare)
    with pytest.raises(ValueError, match="GLB"):
        assets.Assets(scene, model="04")
    prepare.assert_not_called()
    assert not any(tmp_path.iterdir())


def test_changed_assembly_cannot_leave_an_unavailable_view_selected(station):
    window, _ = station
    twin = window.twin
    twin.link = Mock()
    twin.select_view("gimbal")
    twin.link.receive.return_value = {
        "metrics": {"camera_ids": ["down", "gimbal_left", "gimbal_right"]},
        "label": "在线", "status": "04",
    }
    twin._receive()
    twin._update_menu()
    assert not twin.views["gimbal"].isEnabled()
    assert twin.view == "follow" and twin.views["follow"].isChecked()
    twin.views["gimbal_right"].trigger()
    twin._receive()
    assert twin.view == "gimbal_right"


def test_station_only_exports_confirmed_values_and_detaches_on_switch(station, monkeypatch):
    window, ros = station
    window._timer.stop()
    link = Mock()
    link.process.poll.return_value = 0
    monkeypatch.setattr(digital_twin, "TwinLink", lambda: link)
    window.twin.button.click()
    window._refresh()
    assert link.send.call_args.args[0]["source"] == "edit"
    ros.current_snapshot = VehicleSnapshot(
        onboard_available=True, connected=True, local_position_valid=True, x=5, lease_owner="private",
    )
    window._connection_mode = "hardware"
    window._environment_active = True
    window._refresh()
    assert window.twin.link is None and link.close.called  # wrong domain
    ros.domain_id = HARDWARE_DOMAIN_ID
    # The only pose provider is the local substitute, never start ROS preview clients.
    window.preview._scene = Mock(odin=None)
    window.preview._scene.refresh.return_value = SceneFrame(cloud=((1., 2., 3.),))
    window.preview.tags.refresh = Mock()
    window.preview.pose_source = lambda after: ((time.monotonic() - .01, 123, ros.current_snapshot),)
    window.twin.layers["cloud"].setChecked(True)
    window._refresh()
    first = link.send.call_args.args[0]
    assert first["source"] == "hardware" and first["telemetry"]["samples"][-1]["stamp_ns"] == "123"
    assert first["cloud"] == ((1., 2., 3.),) and "private" not in json.dumps(first)
    window.waypoints.replace_waypoints(((1., 2., 3., 0.),), "test")
    window.workspace.submitted(window.waypoints.waypoints, False)
    window.waypoints.queue_progress(17, 1, source_id="station", lease_generation=5)
    active = replace(ros.current_snapshot, control_authority=True, active_mode=FlightMode.WAYPOINT,
                     waypoint_index=1, waypoint_count=1, active_command_source_id="station",
                     active_command_lease_generation=5, active_command_sequence=17)
    ros.current_snapshot = active
    window.twin.refresh(active)
    assert link.send.call_args.args[0]["route"] == [[1., 2., 3.]]
    ros.current_snapshot = replace(active, active_command_source_id="other")
    window.twin.refresh(active)
    assert not link.send.call_args.args[0]["route"]
    assert link.send.call_args.args[0]["telemetry"]["progress"] == [1, 1]
    ros.connection_generation += 1
    window._refresh()
    assert first["session_id"] != link.send.call_args.args[0]["session_id"]
    window.twin._select_model("01")
    window.twin.video_hint(VideoServiceSnapshot(service_available=True, state="ready", rtsp_url="rtsp://host/uav001/raw"))
    window.twin.refresh(active)
    selected = link.send.call_args.args[0]
    assert selected["model"] == selected["video_hint"] == selected["model_choice"] == "01"
    window.twin.video_hint(VideoServiceSnapshot(service_available=True, state="ready", rtsp_url="rtsp://host/uav003/raw"))
    window.twin.refresh(active)
    changed = link.send.call_args.args[0]
    assert changed["model"] == "" and changed["session_id"] != selected["session_id"]
    assert "host" not in json.dumps(changed)
    window.preview._session = ("none", None, "odom", "")
    window.twin.refresh(active)
    window.preview._session = ("hardware", HARDWARE_DOMAIN_ID, "odom", "")
    window.twin.refresh(active)
    assert link.send.call_args.args[0]["session_id"] != changed["session_id"]
    window.twin.replay("unknown.bin")
    assert not window.twin._replay and not ros.start_calls and not ros.calls


def test_offline_choice_is_retired_when_a_live_source_connects_with_viewer_closed(station):
    window, _ = station
    window.twin.replay("offline.BIN")
    window.twin.button.click()
    window._environment_active = True
    window.twin.refresh(VehicleSnapshot())
    assert not window.twin._replay and not window.twin.button.isChecked()
    window._environment_active = False


def test_anchor_file_is_display_only_and_requires_the_same_localization(station, tmp_path, monkeypatch):
    """Loading a saved fit never applies it or silently rebinds it to a new map."""
    window, ros = station
    twin = window.twin
    binding = {"map_id": "A", "frame_id": "map", "layout_hash": "layout", "aircraft_id": "04", "rig_hash": "rig"}
    twin.metrics = {"registration": {"epoch": "first", "binding": binding}}
    path = tmp_path / "profile.json"
    for method in ("getSaveFileName", "getOpenFileName"):
        monkeypatch.setattr(digital_twin.QFileDialog, method, lambda *_: (str(path), ""))
    twin._open_registration()
    dialog = twin._registration_dialog
    dialog.method.setCurrentIndex(dialog.method.findData("anchor"))
    dialog.numbers[-1].setValue(90)
    dialog._append([5, 1, 0, 0, 2, 3, 1])
    dialog._save()
    saved = json.loads(path.read_text())
    assert saved["binding"] == binding and saved["created_utc"]
    dialog._fill({})
    dialog._load()
    assert dialog._profile()["anchors"] == saved["anchors"] and not twin.registration
    twin.metrics["registration"] = {"epoch": "next", "binding": dict(binding, map_id="B")}
    dialog._apply()
    assert "定位段已变化" in dialog.result.text() and not twin.registration
    dialog.close()
    twin._open_registration()
    dialog = twin._registration_dialog
    dialog._load()
    assert "未载入" in dialog.result.text() and dialog.method.currentData() == "manual"
    assert not twin.registration and not ros.calls and not ros.start_calls


def test_wrong_package_or_body_is_rejected(tmp_path, monkeypatch):
    program = tmp_path / assets.PROGRAM.name
    program.write_bytes(b"test")
    program.chmod(0o700)
    monkeypatch.setenv("VISUAL_SIM_TWIN_UE", str(program))
    marker = tmp_path / "digital-twin.json"
    for version, digest in ((0, sha256(program)), (assets.PROTOCOL, "wrong")):
        marker.write_text(json.dumps({"protocol": version, "sha256": digest}))
        with pytest.raises(ValueError, match="摘要不匹配"):
            assets.package()
    folder = tmp_path / "fuyang"
    folder.mkdir()
    for name in ("aircraft-fine.png", "aircraft-relief.png", "geometry.bin"):
        (folder / name).touch()
    (folder / "scene.json").write_text('{"farm":"jiande","geometry_sha256":"wrong"}')
    with pytest.raises(ValueError, match="机体资源"):
        assets._body([tmp_path], "01")


def test_partial_line_late_join_keeps_all_drive_samples(tmp_path):
    path = tmp_path / "timeline.jsonl"
    path.write_bytes(b'{"stream":"drive","t":0}\n{"stream":"other"}\n{"stream":"drive",')
    tail = TimelineTail(tmp_path, ("drive", "rig"))
    assert [row["t"] for row in tail.read()] == [0]
    assert not list(tail.read())
    with path.open("ab") as stream:
        stream.write(b'"t":1}\n{"stream":"rig","t":1}\n')
    assert [r["stream"] for r in tail.read()] == ["drive", "rig"]
    assert not list(tail.read())


def test_station_sensor_defaults_never_override_research_or_read_observer_paths(monkeypatch):
    """Only an interactive flight without either scientific override uses the desktop install."""
    for key in ("VISUAL_SIM_UE", "VISUAL_SIM_UE_DATA"):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv("VISUAL_SIM_TWIN_UE", "other")
    monkeypatch.setattr(isolation, "runtime_paths", lambda backend: (backend, {}, []))
    install = Mock(return_value={"VISUAL_SIM_UE": "installed", "VISUAL_SIM_UE_DATA": "data"})
    monkeypatch.setattr(assets, "installed_sensor", install)
    spec = {"experiment": {"video": {"backend": "ue"}}, "scene": {}}
    assert isolation.flight_paths(spec, True)[1] == install.return_value
    assert isolation.flight_paths(spec, False) == ("ue", {}, [])
    monkeypatch.setenv("VISUAL_SIM_UE_DATA", "explicit")
    assert isolation.flight_paths(spec, True) == ("ue", {}, [])
    install.assert_called_once_with(spec["scene"])


@pytest.fixture
def live_request(tmp_path, monkeypatch):
    monkeypatch.setattr(assets, "_body", lambda *_: None)
    path = tmp_path / "test"
    path.mkdir()
    manifest = {"mode": "sitl", "station_id": "test", "status": "running", "scene": load_scene("standard"),
                "experiment": {"video": {"backend": "ue"}}}
    (path / "manifest.json").write_text(json.dumps(manifest))
    return path, {"source": "sitl", "directory": str(path), "session_id": "test", "model": "01", "ready": True,
                  "view": "follow", "layers": ["hud", "trace"], "telemetry": {"reason": "no reference"}}


def test_late_observer_rebuilds_only_the_current_continuous_fdm_trace(live_request):
    """A closed window or a delayed renderer must not make a shortcut across the mission."""
    path, request = live_request
    source = Source(request)

    def receive(rows):
        with (path / "timeline.jsonl").open("a") as f:
            for stamp, x in rows:
                print(json.dumps({"stream": "truth", "t": stamp, "source_s": stamp, "seq": int(stamp * 10),
                                  "monotonic_ns": int(stamp * 1e9), "stamp_ns": int(stamp * 1e9),
                                  "pose": [x, 0, 1, 0, 0, 0], "velocity": [0.] * 3}), file=f)
        assert source.catch_up()
        now = rows[-1][0]
        data = json.loads(source.packet(dict(request, now=now), now)[4:])["twin"]
        return [point[0] for point in data["trace"]]

    assert receive([(1., 0.), (1.1, 1.), (1.2, .5)]) == [0., 1., .5]
    assert receive([(1.3, 0.), (1.4, -.5), (1.5, 0.), (1.6, .2)]) == [0., 1., .5, 0., -.5, 0., .2]
    assert receive([(2.5, 0.), (2.6, .5)]) == [0., .5]
    assert receive([(2.7, 4.)]) == [4.]


def test_only_local_shared_view_relaxes_for_real_queue_backlog(live_request):
    """A late join, configured delay/loss and remote viewing should not trigger the lower cap."""
    path, request = live_request
    local, remote = Source(request), Source(dict(request, remote=True))

    def read(t, *events):
        request["now"] = t
        with (path / "timeline.jsonl").open("a") as f:
            for row in events:
                print(json.dumps(row), file=f)
            print(json.dumps({"stream": "truth", "seq": int(t * 10), "pose": [0.] * 6, "velocity": [0.] * 3,
                                  "monotonic_ns": int(t * 1e9), "stamp_ns": int(t * 1e9), "source_s": t, "t": t}), file=f)
        for source in (local, remote):
            assert source.catch_up()
        assert not json.loads(remote.packet(request, t)[4:])["twin"]["capture_busy"]
        return json.loads(local.packet(request, t)[4:])["twin"]

    frame = {"stream": "frames", "fps": 10., "latency_s": .43, "delay_s": .4}
    waiting = read(5., dict(frame, t=1., queued=3), dict(frame, t=4.5), {"stream": "drops", "t": 5., "reason": "model"})
    assert not waiting["capture_busy"] and waiting["valid"]
    assert waiting["mode"] == "UNKNOWN" and "armed" not in waiting and "控制状态停更" in waiting["status"]
    assert "降帧" in read(5.2, dict(frame, t=5., delay_s=0., latency_s=.2, queued=2))["status"]
    assert read(6.)["capture_busy"] and not read(6.3)["capture_busy"]
    assert read(7., {"stream": "drops", "t": 7., "reason": "render"})["capture_busy"]


def test_imported_flight_virtual_lens_cannot_identify_the_logged_aircraft(tmp_path, monkeypatch):
    """The from-log renderer defaults to a refresh camera even for other aircraft."""
    monkeypatch.setattr(assets, "_body", lambda *_: None)
    manifest = {"schema": 1, "mode": "flight", "started_ns": 1, "scene": load_scene("standard"),
                    "experiment": {"video": {"backend": "opencv"}}, "camera": {"name": "refresh"}}
    (tmp_path / "manifest.json").write_text(json.dumps(manifest))
    row = {"stream": "ekf", "t": 0., "pose": [0.] * 6, "source_us": 5, "stamp_ns": 5000}
    (tmp_path / "timeline.jsonl").write_text(json.dumps(row) + "\n")
    request = {"source": "replay", "session_id": "offline", "file": str(tmp_path), "flight": 0, "view": "top", "layers": ["hud"],
                   "paused": False, "rewind": 0}
    for selected in ("", "03"):
        source = Source(dict(request, model=selected))
        data = json.loads(source.packet(request, 2.)[4:])["twin"]
        assert data["aircraft_id"] == selected and bool(source.registration.binding) == bool(selected)
        assert ("手选机型" in data["status"]) == bool(selected)


def test_whole_hardware_frames_are_bounded_and_revoke_stale_layers(monkeypatch):
    monkeypatch.setattr(assets, "_body", lambda *_: None)
    request = {"source": "hardware", "session_id": "test", "scene": "fuyang", "model": "04", "view": "gimbal_left",
               "layers": ["route", "trace", "cloud", "obstacles", "tags", "reference", "hud"],
               "route": [[x, x / 2, 3] for x in range(256)], "cloud": [[x, 2, 3] for x in range(4096)]}
    source = Source(request)
    snapshot = VehicleSnapshot(onboard_available=True, connected=True, local_position_valid=True, x=2., y=1., z=1.)

    def read(t):
        packet = source.packet(request, t)
        n, = struct.unpack("<I", packet[:4])
        assert n <= MAX_HEADER and len(packet) == n + 4
        header = json.loads(packet[4:])
        assert not {"sensor", "captures", "protocol_version"} & header.keys()
        assert header["session_id"] == "test" and header["rpm"] == [0] * 4
        return header["twin"]

    request["telemetry"] = project(snapshot, [(1., 1, snapshot)], 1.01)
    first = read(1.01)
    assert first["valid"] and first["view"] == "gimbal_left" and len(first["cameras"]) == 3
    assert first["route"] == request["route"] and len(first["cloud"]) <= 384 and "未配准" in first["status"]
    stale = read(2.)
    assert not stale["valid"] and not ({"trace", "route", "reference", "cloud", "tags"} & stale.keys())
    fresh = replace(snapshot, navigation_map="changed", x=3.)
    request["telemetry"] = project(fresh, [(2.1, 2, fresh)], 2.11)
    assert read(2.11)["trace"] == [[3., 1., 1.]]


def test_station_mismatched_timeline_does_not_read_other_flight(tmp_path):
    path = tmp_path / "test"
    path.mkdir()
    (path / "manifest.json").write_text('{"mode":"sitl","status":"running","station_id":"other"}')
    with pytest.raises(ValueError, match="会话不一致"):
        Source({"source": "sitl", "directory": str(path), "session_id": "test", "model": ""})


def test_snapshot_selects_original_assembly_and_rejects_changed_digest(tmp_path, monkeypatch):
    """Neither workstation paths nor a later menu selection can replace the recorded binding."""
    monkeypatch.setattr(assets, "_body", lambda *_: None)
    live = Source({"source": "hardware", "session_id": "test", "scene": "standard", "model": "04"})
    sample = VehicleSnapshot(onboard_available=True, connected=True, local_position_valid=True)
    row = dict(live.binding, session_id="test", now=10., t=0.,
               telemetry=project(sample, [(10., 123, sample)], 10.))
    path = tmp_path / "telemetry.jsonl"
    replay = {"source": "replay", "file": str(path), "session_id": "offline", "flight": 0,
              "scene": "fuyang", "model": "01"}
    path.write_text(json.dumps(row))
    restored = Source(replay)
    assert restored.assets.name == "standard" and restored.assets.model == "04"
    assert restored.assets.identity == live.assets.identity
    for key, wrong in (("rig_hash", "wrong"), ("layout_hash", "wrong"), ("scene_key", "../../local")):
        path.write_text(json.dumps(dict(row, **{key: wrong})))
        with pytest.raises(ValueError):
            Source(replay)
    path.write_text(json.dumps(row) + "\n" + json.dumps(dict(row, model="03")))
    with pytest.raises(ValueError, match="不能混用"):
        Source(replay)


def test_software_vulkan_only_and_unavailable_diagnostics(monkeypatch):
    from visual_simulation.twin import __main__ as viewer

    monkeypatch.setenv("DISPLAY", ":test")
    run = Mock(side_effect=[OSError(), Mock(stdout="deviceType = PHYSICAL_DEVICE_TYPE_CPU", returncode=0)])
    monkeypatch.setattr(viewer.subprocess, "run", run)
    viewer.check_display()
    with pytest.raises(ValueError, match="软件渲染"):
        viewer.check_display()
