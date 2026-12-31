"""No-image SITL keeps physical time and FCU telemetry without starting a camera or a ROS graph."""

import json
import subprocess
import sys
import time
from itertools import pairwise
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from visual_simulation.experiment import load_experiment
from visual_simulation.preflight import prepare
from visual_simulation.recording import ROOT
from visual_simulation.sitl import STATION_DRIVER, parameters
from visual_simulation.sitl.mission import Mission
from visual_simulation.sitl.stack import Stack
from visual_simulation.sitl.tap import HEADER


def _spec(timed=False):
    return prepare("sitl", "fuyang", "absent-camera.yaml",
                   {"video": {"backend": "none"}, "timed_calibration": timed}, 42, manual=True)


@pytest.mark.parametrize(("experiment", "expected"), [
    ({"video": {"backend": "none"}}, []), ("timed", [0, 2]), ("single", [0]), ("multi", [0, 2]),
])
def test_automatic_submission_preserves_calibration_policy_and_inspection(experiment, expected):
    owner = Mission.__new__(Mission)
    owner.options = load_experiment(experiment)
    owner.node = SimpleNamespace(points=[
        {"x": 0, "y": 0, "z": 1, "tag_id": 0},
        {"x": 1, "y": 0, "z": 1, "tag_id": 2, "inspection": True, "continue_window": True},
    ])
    owner.start, owner._fly, owner.media = Mock(), Mock(), None
    owner.execute()
    points = owner._fly.call_args.args[0]
    assert [p.calibration_tag_id for p in points if p.is_calibration] == expected
    assert points[1].is_inspection and points[1].continue_window == (2 in expected)


@pytest.mark.parametrize("timed", [True, False])
def test_wrong_onboard_timer_readback_blocks_gate(timed):
    from rcl_interfaces.msg import ParameterType

    owner = Mission.__new__(Mission)
    owner.options = _spec(timed)["experiment"]
    owner.node, owner.stack, owner.wait, owner.poll_control = Mock(), Mock(), Mock(), Mock()
    client = owner.node.create_client.return_value
    value = SimpleNamespace(type=ParameterType.PARAMETER_BOOL, bool_value=not timed)
    client.call_async.return_value.result.return_value.values = [value] * 5
    with pytest.raises(RuntimeError, match="simulation_calibration"):
        owner._gate()
    owner.node.destroy_client.assert_called_once_with(client)


@pytest.mark.parametrize("declared", [False, True])
def test_old_or_disabled_bridge_timer_blocks_gate(declared):
    from rcl_interfaces.msg import ParameterType

    owner = Mission.__new__(Mission)
    owner.options = _spec(True)["experiment"]
    owner.stack, owner.poll_control = Mock(), Mock()
    onboard = SimpleNamespace(type=ParameterType.PARAMETER_BOOL, bool_value=True)
    bridge_type = ParameterType.PARAMETER_BOOL if declared else ParameterType.PARAMETER_NOT_SET
    timer = SimpleNamespace(type=bridge_type, bool_value=False)
    owner._read_parameters = Mock(side_effect=[[onboard] * 5, [timer]])
    with pytest.raises(RuntimeError, match="build_sitl"):
        owner._gate()
    owner._read_parameters.assert_called_with("extnav_to_vision_pose", ["steady_output_timers"])


def test_no_image_resolves_without_a_lens_and_preserves_legacy_options():
    spec = _spec(True)
    assert spec["camera"] is spec["calibration"] is None
    assert prepare("sitl", spec["scene"], None, spec["experiment"], spec["seed"], manual=True) == spec
    assert spec["scene"]["waypoints"][0]["tag_id"] == 0
    assert spec["experiment"]["correction"] == "off" and not spec["experiment"]["tag_search"]
    assert load_experiment(backend="none")["timed_calibration"] is False
    legacy = load_experiment("fuyang")
    assert legacy["video"]["backend"] == "opencv" and legacy["correction"] == "multi"
    assert "timed_calibration" not in legacy
    with pytest.raises(TypeError, match="timed_calibration"):
        load_experiment({"timed_calibration": "false"})
    with pytest.raises(ValueError, match="定时校准"):
        load_experiment({"timed_calibration": True, "correction": "single"})
    with pytest.raises(ValueError, match="视觉校准服务"):
        load_experiment({"timed_calibration": True, "fault": "restart"})
    with pytest.raises(ValueError, match="SITL"):
        prepare("sample", "fuyang", None, {"video": {"backend": "none"}}, 42)


@pytest.mark.parametrize("conflict", [
    {"camera_rig": "missing-04.json"}, {"shared_camera": True}, {"tag_search": True},
    {"correction": "multi"}, {"strategy": "line"}, {"inspection": True},
    {"disturbances": [{"action": "hide_tags", "duration_s": 1., "at_s": 10.}]},
])
def test_no_image_rejects_explicit_camera_work(conflict):
    with pytest.raises(ValueError, match="无图"):
        load_experiment(conflict, backend="none")


@pytest.mark.integration
def test_no_image_optional_modules_are_not_imported():
    """Use a fresh interpreter so an earlier visual test cannot mask an accidental dependency."""
    probe = """
import sys
for name in ('cv2', 'visual_simulation.camera', 'visual_simulation.frames',
             'visual_simulation.egl', 'visual_simulation.ue.sensor', 'line_follow'):
    sys.modules[name] = None
from visual_simulation.preflight import prepare, describe
from visual_simulation.sitl.observer import Observer
cfg = {'video': {'backend': 'none'}, 'timed_calibration': True}
spec = prepare('sitl', 'fuyang', None, cfg, 42, manual=True)
summary = describe(spec, manual=True, missing=[])
assert '无图' in summary and '5 秒' in summary
"""
    subprocess.run([sys.executable, "-B", "-c", probe], cwd=ROOT, check=True)


@pytest.mark.parametrize("timed", [False, True])
def test_no_image_flight_stack_uses_odin_and_the_requested_timer(monkeypatch, tmp_path, timed):
    rec = SimpleNamespace(path=tmp_path, manifest=dict(_spec(timed), driver=STATION_DRIVER))
    monkeypatch.setattr(parameters, "workspace", lambda: ROOT)
    config = parameters.write_configs(rec)
    assert {path.name for path in config.iterdir()} == {
        "apm_config.yaml", "control.yaml", "odin_extrinsics.yaml", "sitl.parm",
    }
    calls = {}
    stack = Stack(rec, tmp_path)
    stack.spawn = lambda name, args, **kwargs: calls.update({name: args})
    stack.start_ros()
    assert set(calls) == {"onboard", "mavros", "extnav"}
    assert "steady_output_timers:=true" in calls["extnav"]
    assert "line_follow_worker:=''" in calls["onboard"]
    assert "line_follow_preload:=false" in calls["onboard"]
    assert "require_odin:=true" in calls["onboard"]
    assert f"simulation_calibration:={str(timed).lower()}" in calls["onboard"]


def test_visual_calibration_always_disables_timer(tmp_path):
    rec = SimpleNamespace(path=tmp_path, manifest={"experiment": load_experiment("fuyang")})
    stack = Stack(rec, tmp_path)
    calls = {}
    stack.spawn = lambda name, args, **kwargs: calls.update({name: args})
    stack.start_ros()
    assert "tag" in calls
    assert "simulation_calibration:=false" in calls["onboard"]


def test_timer_and_late_onboard_identity_are_not_relabelled():
    """A timed hold is not a fusion and an old command retains its original lease."""
    from guided_interfaces.msg import CommandResult, ControlStatus
    from visual_simulation.sitl.observer import Observer

    status, events = {}, []
    node = Observer.__new__(Observer)
    node.rec = SimpleNamespace(seconds=lambda _: 0, append=lambda _, t, **row: status.update(row),
                               event=lambda stage, detail, **row: events.append((stage, row)))
    node.leg_offset, node.waypoint, node.search_phase = 0, 0, "idle"
    node.last_detail = node.extnav = node.tag = None
    node.fused = set()
    node._status(ControlStatus(
        tag_search_phase="idle", lease_active=True, lease_owner="new", lease_generation=8,
        active_command_source_id="old", active_command_lease_generation=7, active_command_sequence=9,
        calibration_detail="仿真校准：5 秒等待完成",
    ))
    node._command(CommandResult(source_id="old", command="waypoints", lease_generation=7, sequence=9,
                                final=True, status=CommandResult.STATUS_SUCCEEDED))
    assert status["lease_generation"] == 8 and status["active_command_lease_generation"] == 7
    assert not node.fused and [stage for stage, _ in events] == ["calibration", "command"]
    assert events[0][1]["arrival_mono_ns"] == status["arrival_mono_ns"] > 0
    assert [events[-1][1][key] for key in ("source_id", "lease_generation", "sequence")] == ["old", 7, 9]


@pytest.mark.parametrize("step_ns", [0, -617_860_000, 617_860_000])
def test_no_image_feed_keeps_native_ticks_and_odin_without_an_imaging_thread(monkeypatch, step_ns):
    """Replay the WSL wall-clock step with an Odin delay already in flight."""
    from rclpy.node import Node

    from visual_simulation.sitl.observer import Observer

    topics = []
    monkeypatch.setattr(Node, "__init__", lambda *args: None)
    monkeypatch.setattr(Node, "create_subscription", lambda _, cls, topic, *args: topics.append(topic))
    monkeypatch.setattr(Node, "create_publisher", lambda *args: pytest.fail("Unexpected camera publisher"))
    start = time.time_ns() - 1_000_000_000
    recorded = []
    manifest = dict(_spec(True), driver=STATION_DRIVER)
    rec = SimpleNamespace(manifest=manifest, seconds=lambda stamp: (stamp - start) * 1e-9,
                          append=lambda stream, t, **row: recorded.append((stream, row)),
                          event=Mock(), update=manifest.update)
    feed = Observer(rec).feed
    assert {"/extnav/correction_status", "/mavros/local_position/pose", "/onboard_control/status"} <= set(topics)
    assert not any(topic.startswith("/correction_service/") for topic in topics)
    assert feed.renderer is feed.images is feed.rig is feed.exposures is feed.blind is None

    # Four 400 Hz samples stay queued even while the host is adjusting its clock.
    feed.cfg["odin"]["delay_s"] = .01
    mono_start = time.monotonic_ns()
    now = SimpleNamespace(wall=start, mono=mono_start)
    monkeypatch.setattr("visual_simulation.sitl.feed.time", SimpleNamespace(
        time_ns=lambda: now.wall, monotonic_ns=lambda: now.mono, monotonic=lambda: now.mono * 1e-9,
    ))
    sequence = iter(range(1213))
    pending = []

    def receive(_):
        seq = next(sequence, None)
        if seq is None:
            feed.stop.set()
            raise TimeoutError
        source = seq / 1200
        now.wall = start + round(source * 1e9) + (step_ns if seq >= 360 else 0)
        now.mono = mono_start + round(source * 1e9)
        if seq > 1200:
            raise TimeoutError  # Drain the final 10 ms in native steps.
        sample = {"timestamp": source, "position": [0, 0, -1], "velocity": [0, 0, 0],
                  "quaternion": [1, 0, 0, 0], "imu": {"gyro": [0, 0, 0]}}
        return HEADER.pack(now.wall, now.mono, seq) + json.dumps(sample).encode()

    def receipts(**kwargs):
        while pending:
            stamp, observed, pose = pending.pop(0)
            yield stamp, observed, pose, now.wall, now.wall, now.mono

    feed.odom = SimpleNamespace(submit=lambda *item: pending.append(item), receipts=receipts)
    feed.start(SimpleNamespace(settimeout=lambda _: None, recv=receive, close=lambda: None))
    try:
        assert feed.finished.wait(5)
    finally:
        feed.close()
    assert not feed.error and len(feed.threads) == 1
    assert feed.archive is None and manifest["frames_sent"] == 0 and not feed.frames
    truth = [row for stream, row in recorded if stream == "truth"]
    raw = [row for stream, row in recorded if stream == "raw"]
    assert manifest["odin_sent"] == len(raw) == len(truth) > 1
    for sample, output in zip(truth, raw, strict=True):
        assert sample["stamp_ns"] == output["stamp_ns"]
        assert output["arrival_mono_ns"] - sample["sample_mono_ns"] == 10_000_000
    for a, b in pairwise(raw):
        assert b["arrival_mono_ns"] - a["arrival_mono_ns"] == 2_500_000
        assert b["stamp_ns"] > a["stamp_ns"]
    if not step_ns:
        assert raw[-1]["stamp_ns"] - raw[0]["stamp_ns"] == (len(raw) - 1) * 2_500_000
    changes = [call.kwargs["change_ns"] for call in rec.event.call_args_list if call.args[0] == "clock_step"]
    assert changes == ([step_ns] if step_ns < 0 else [])
