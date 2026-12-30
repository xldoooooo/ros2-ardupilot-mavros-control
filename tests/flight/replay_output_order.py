"""Explicit native output-order baseline. Run in docs/legacy-replays.md's private namespace."""
import os
from pathlib import Path
import socket
import subprocess

import pytest

from tests.support.avoidance_node import avoidance_node
from tests.support.calibration_node import calibration_node, point

pytestmark = pytest.mark.integration

ROOT = Path(__file__).resolve().parents[2]
VIDEO = "/avoidance_executor_double_video"


@pytest.fixture(scope="module")
def order_library(tmp_path_factory):
    """Compile only the observer, against the same generated C++ types as the native fixture."""
    output = tmp_path_factory.mktemp("output-order") / "trace.so"
    includes = set()
    for prefix in os.environ["AMENT_PREFIX_PATH"].split(os.pathsep):
        base = Path(prefix) / "include"
        if base.is_dir():
            includes.add(base)
            includes.update(p for p in base.iterdir() if p.is_dir())
    subprocess.run(["g++", "-std=c++17", "-O2", "-shared", "-fPIC",
                    *["-I" + str(p) for p in sorted(includes)],
                    str(ROOT / "tests/support/output_order.cpp"), "-o", str(output), "-ldl"], check=True)
    return output


@pytest.fixture(autouse=True)
def output_trace(order_library, tmp_path, monkeypatch):
    """Install the observer before avoidance_node starts, solely on its synthetic child."""
    assert {name for _, name in socket.if_nameindex()} == {"lo"}, (
        "Use legacy_isolated in docs/legacy-replays.md")
    executable = ROOT / "install/onboard_control/lib/onboard_control/onboard_control_node"
    trace = tmp_path / "calls"
    original = subprocess.Popen

    def launch(args, **kwargs):
        if args[0] == str(executable):
            assert {"mavros_prefix:=/avoidance_executor_double_mavros",
                    "interface_prefix:=/avoidance_executor_double_onboard",
                    f"video_prefix:={VIDEO}"}.issubset(args)
            env = kwargs["env"]
            assert env["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
            assert 150 <= int(env["ROS_DOMAIN_ID"]) <= 159
            env.update(LD_PRELOAD=str(order_library), ONBOARD_TEST_OUTPUT_FD=str(stream.fileno()))
            kwargs["pass_fds"] = (stream.fileno(),)
        return original(args, **kwargs)

    with trace.open("ab") as stream:
        monkeypatch.setattr(subprocess, "Popen", launch)
        yield trace


@pytest.fixture
def observed(calibration_node):
    """Use DDS delivery as a completion signal only. Order comes from the sender's trace."""
    from guided_interfaces.msg import VideoCapture

    h = calibration_node
    subscription = h.node.create_subscription(VideoCapture, VIDEO + "/capture", h.captures.append, 10)
    try:
        h.until(lambda: subscription.get_publisher_count() == 1)
        yield h
    finally:
        h.node.destroy_subscription(subscription)


def _submit(h, points):
    """Retain the sent ticket independently of any result, status or capture sample."""
    from guided_interfaces.srv import ExecuteWaypoints

    req = h.request(ExecuteWaypoints)
    req.ttl_ms, req.coordinate_frame, req.tracking_controller = 3000, "odom", 1
    req.waypoints = points
    response = h.call(h.waypoints, req)
    assert response.accepted, response.message
    return req


def _events(trace):
    """All selected sends are serialized today. An overlapping call or failed send is a change."""
    lines = trace.read_text().splitlines()
    assert lines and lines[1::2] == ["return 0"] * (len(lines) // 2), [
        lines[max(0, i-5):i+6] for i in range(1, len(lines), 2) if lines[i] != "return 0"]
    if len(lines) % 2:
        # The node is still live. A periodic send may have just begun while reading the file.
        assert lines[-1] in {"attitude", "path 0"}
    return lines[::2]


def _consecutive(events, *expected):
    """Only constrain the transition itself, never the count of idle ticks around it."""
    start = events.index(expected[0])
    assert events[start:start + len(expected)] == list(expected)
    print(" -> ".join(expected))


@pytest.mark.parametrize("avoidance_node", [{"video_prefix": VIDEO}], indirect=True)
def test_inspection_precedes_progress_and_next_attitude(observed, output_trace):
    """Both advancing to another point and finishing the route clear the old path once."""
    from guided_interfaces.msg import CommandResult as Result

    h = observed
    req = _submit(h, [point(calibration=False, inspection=True) for _ in range(2)])
    h.until(lambda: len(h.captures) == 2 and any(r.final for r in h.results))
    before = len(h.attitudes)
    h.until(lambda: len(h.attitudes) > before)
    events = _events(output_trace)
    ticket = f"{req.source_id}#{req.sequence}"
    progress = f"result {ticket} waypoints status={Result.STATUS_RUNNING} final=0"
    final = f"result {ticket} waypoints status={Result.STATUS_SUCCEEDED} final=1 wp=2/2"
    captures = [f"capture {ticket} wp={i} seq={m.sequence}" for i, m in enumerate(h.captures, 1)]
    assert h.captures[0].sequence < h.captures[1].sequence
    assert [e for e in events if e not in {"attitude", "path 0"}] == [
        f"{progress} wp=0/2", f"{progress} wp=1/2", captures[0], f"{progress} wp=2/2", captures[1], final]
    _consecutive(events, captures[0], "path 0", f"{progress} wp=2/2", "attitude")
    _consecutive(events, captures[1], "path 0", final, "attitude")
    assert not h.land_calls


@pytest.mark.parametrize("avoidance_node", [{"video_prefix": VIDEO, "waypoint_hold_seconds": 0.}], indirect=True)
def test_dense_inspection_order_across_worker_handoffs(observed, output_trace):
    """Exercise consecutive arrival boundaries without the normal dwell between points."""
    from guided_interfaces.msg import CommandResult as Result

    h = observed
    count = 64
    req = _submit(h, [point(calibration=False, inspection=True) for _ in range(count)])
    h.until(lambda: len(h.captures) == count and any(r.final for r in h.results))
    before = len(h.attitudes)
    h.until(lambda: len(h.attitudes) > before)
    events = _events(output_trace)
    ticket = f"{req.source_id}#{req.sequence}"
    for i, capture in enumerate(h.captures, 1):
        at = events.index(f"capture {ticket} wp={i} seq={capture.sequence}")
        status = Result.STATUS_RUNNING if i < count else Result.STATUS_SUCCEEDED
        outcome = f"result {ticket} waypoints status={status} final={int(i == count)} wp={min(i+1, count)}/{count}"
        assert events[at+1:at+4] == ["path 0", outcome, "attitude"], (i, events[at:at+6])
    assert not h.land_calls


@pytest.mark.parametrize("avoidance_node", [{"video_prefix": VIDEO}], indirect=True)
def test_combined_point_then_land_during_sampling(observed, output_trace):
    """Freeze the arrival identity, calibration ownership and LAND handover at the RCL boundary."""
    from guided_interfaces.msg import CommandResult as Result, ControlStatus
    from guided_interfaces.srv import FlightCommand

    h = observed
    req = _submit(h, [point(inspection=True)])
    h.until(lambda: h.captures and h.starts and h.status[-1].calibration_job_id == h.calibration.job_id)
    land = h.request(FlightCommand)
    land.ttl_ms, land.command = 3000, FlightCommand.Request.COMMAND_LAND
    response = h.call(h.flight, land)
    assert response.accepted, response.message
    h.until(lambda: h.stops and any(not r.acquire for r in h.owner_requests)
            and sum(r.command == "land" for r in h.results) == 2
            and h.status[-1].control_mode == ControlStatus.MODE_LAND)
    # Observe another maintenance cycle after the ACK, without assuming a DDS delivery latency.
    checkpoint = len(h.status)
    h.until(lambda: len(h.status) > checkpoint)
    assert h.land_calls == ["LAND"]
    capture, = h.captures
    start, = h.starts
    clear, = h.clears
    stop, = h.stops
    assert clear.source_id == start.source_id == stop.source_id and start.source_id
    assert stop.job_id == h.calibration.job_id
    events = _events(output_trace)
    ticket = f"{req.source_id}#{req.sequence}"
    claim = f"claim {start.source_id}"
    cancelled = f"result {ticket} waypoints status={Result.STATUS_CANCELLED} final=1 wp=1/1"
    running = f"result {land.source_id}#{land.sequence} land status={Result.STATUS_RUNNING} final=0 wp=0/0"
    _consecutive(events, f"capture {ticket} wp=1 seq={capture.sequence}", claim, "attitude")
    assert events.index(claim) < events.index("clear") < events.index("start") < events.index("stop")
    assert [e for e in events if " final=1 " in e] == [cancelled]
    # Cancellation retires the old reference, then LAND resets the new one. Each clears the path.
    _consecutive(events, "stop", f"release {start.source_id}", cancelled,
                 "path 0", "path 0", running, "mode LAND")
    # The second running result acknowledges SetMode delivery, not physical landing.
    assert [e for e in events[events.index(cancelled):] if e != "path 0"] == [
        cancelled, running, "mode LAND", running]
