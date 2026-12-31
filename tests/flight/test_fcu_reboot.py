"""Exercise the real onboard node against isolated MAVROS doubles; never use domain 0."""
import os
import subprocess
import time
from pathlib import Path

import pytest

pytestmark = pytest.mark.integration


def test_reboot_requires_ground_and_boot_evidence_then_recovers(tmp_path):
    """Reject unsafe/stale states; ACK alone is insufficient; external reboot also recovers."""
    rclpy = pytest.importorskip("rclpy")
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from rclpy.time import Time
    from mavros_msgs.msg import State, ExtendedState, TimesyncStatus, ParamEvent
    from mavros_msgs.srv import CommandLong, MessageInterval, ParamPull
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from geographic_msgs.msg import GeoPointStamped
    from guided_interfaces.msg import ControlStatus, CommandResult, ControlHeartbeat
    from guided_interfaces.srv import AcquireControl, FlightCommand, SetGpsOrigin

    root = Path(__file__).resolve().parents[2]
    executable = root / "install/onboard_control/lib/onboard_control/onboard_control_node"
    if not executable.exists():
        pytest.skip("build onboard_control first")
    domain = 200 + os.getpid() % 20
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node("reboot_test", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
    env.pop("ROS_STATIC_PEERS", None)
    state = State(connected=True, armed=False, mode="STABILIZE")
    ground = ExtendedState(landed_state=1)
    boot = 100_000_000_000
    publish_state = False
    publish_ground = True
    publish_params = True
    publish_velocity = True
    echo_origin = True
    publish_odin = False
    local_z = 0.0
    latest = []
    results = []
    commands = []
    intervals = []
    origin_writes = []
    lease_active = False
    sequence = 0
    pubs = {}
    for typ, topic in [(State, "state"), (ExtendedState, "extended_state"),
                       (TimesyncStatus, "timesync_status"), (PoseStamped, "local_position/pose"),
                       (TwistStamped, "local_position/velocity_local"), (ParamEvent, "param/event"),
                       (GeoPointStamped, "global_position/gp_origin")]:
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL) if topic.endswith("gp_origin") else 10
        pubs[topic] = node.create_publisher(typ, "/reboot_test_mavros/" + topic, qos)
    heartbeats = node.create_publisher(ControlHeartbeat, "/reboot_test_onboard/heartbeat", 10)
    node.create_subscription(ControlStatus, "/reboot_test_onboard/status", latest.append, qos_profile_sensor_data)
    node.create_subscription(CommandResult, "/reboot_test_onboard/command_result", results.append, 50)
    def command(request, response):
        if request.command == 246:
            commands.append(request)
        response.success = True
        return response
    def interval(request, response):
        intervals.append(request.message_id)
        response.success = True
        return response
    def pull(request, response):
        response.success = True
        return response
    def origin(request):
        origin_writes.append(request)
        if echo_origin:
            pubs["global_position/gp_origin"].publish(request)
    node.create_service(CommandLong, "/reboot_test_mavros/cmd/command", command)
    node.create_service(MessageInterval, "/reboot_test_mavros/set_message_interval", interval)
    node.create_service(ParamPull, "/reboot_test_mavros/param/pull", pull)
    node.create_subscription(GeoPointStamped, "/reboot_test_mavros/global_position/set_gp_origin", origin, 10)
    lease = node.create_client(AcquireControl, "/reboot_test_onboard/acquire_control")
    flight = node.create_client(FlightCommand, "/reboot_test_onboard/flight_command")
    set_origin = node.create_client(SetGpsOrigin, "/reboot_test_onboard/set_gps_origin")
    odin = node.create_publisher(PoseStamped, "/extnav/pose_fcu", 10)
    def tick():
        nonlocal boot, sequence
        boot += 50_000_000
        if publish_state:
            pubs["state"].publish(state)
        if publish_ground:
            pubs["extended_state"].publish(ground)
        pubs["timesync_status"].publish(TimesyncStatus(remote_timestamp_ns=boot))
        pose = PoseStamped()
        pose.pose.orientation.w = 1.0
        if publish_odin:
            odin.publish(pose)
        pose.pose.position.z = local_z
        pubs["local_position/pose"].publish(pose)
        if publish_velocity:
            pubs["local_position/velocity_local"].publish(TwistStamped())
        if publish_params:
            guid = ParamEvent(param_id="GUID_OPTIONS")
            guid.value.type = 2
            guid.value.integer_value = 8
            hover = ParamEvent(param_id="MOT_THST_HOVER")
            hover.value.type = 3
            hover.value.double_value = 0.22
            pubs["param/event"].publish(guid)
            pubs["param/event"].publish(hover)
        if lease_active:
            sequence += 1
            hb = ControlHeartbeat(source_id="reboot-test", sequence=sequence, lease_duration_ms=3000,
                                  lease_generation=lease_generation)
            hb.header.stamp = node.get_clock().now().to_msg()
            heartbeats.publish(hb)
    node.create_timer(0.05, tick)
    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
    def until(predicate, seconds=8):
        deadline = time.monotonic() + seconds
        while not predicate() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
        assert predicate(), [r.message for r in results]
    def request(typ):
        nonlocal sequence
        sequence += 1
        req = typ.Request(source_id="reboot-test", sequence=sequence)
        req.stamp = node.get_clock().now().to_msg()
        if typ is AcquireControl:
            req.client_instance = 27
        else:
            req.lease_generation = lease_generation
        return req
    def reboot():
        req = request(FlightCommand)
        req.ttl_ms = 3000
        req.command = FlightCommand.Request.COMMAND_REBOOT_FCU
        future = flight.call_async(req)
        until(future.done)
        return future.result()
    with (tmp_path / "onboard.log").open("w") as output:
        process = subprocess.Popen([str(executable), "--ros-args", "-p", "mavros_prefix:=/reboot_test_mavros",
            "-p", "interface_prefix:=/reboot_test_onboard", "-p", "origin_height_tolerance_m:=0.05"],
            env=env, stdout=output, stderr=output)
        try:
            until(lambda: latest and lease.service_is_ready() and flight.service_is_ready(), 20)
            req = request(AcquireControl)
            req.lease_duration_ms = 3000
            future = lease.call_async(req)
            until(future.done)
            assert future.result().granted
            lease_generation = future.result().lease_generation
            assert lease_generation
            lease_active = True
            saved = GeoPointStamped()
            saved.position.latitude = 30.0
            saved.position.longitude = 120.0
            saved.position.altitude = 40.0
            # A cold connection may precede Odin and the FCU's switch from barometric height.
            until(set_origin.service_is_ready)
            req = request(SetGpsOrigin)
            req.ttl_ms = 3000
            req.origin = saved.position
            future = set_origin.call_async(req)
            until(future.done)
            assert future.result().accepted
            spin(0.7)
            assert not origin_writes
            assert not latest[-1].fcu_connected and latest[-1].origin_pending
            publish_state = True
            local_z = -0.16
            publish_odin = True
            spin(0.8)
            assert not origin_writes
            assert latest[-1].origin_pending and not latest[-1].height_ready
            assert latest[-1].external_z == 0.0 and latest[-1].position.z == -0.16
            assert latest[-1].origin_height_tolerance_m == 0.05
            local_z = 0.0
            until(lambda: origin_writes)
            # A matching echo alone must not confirm a bad post-write datum.
            local_z = -0.16
            spin(0.8)
            assert not any(r.final and r.command == "set_gp_origin" for r in results)
            local_z = 0.0
            until(lambda: any(r.final and r.status == 1 and r.command == "set_gp_origin" for r in results))
            until(lambda: latest[-1].height_ready and latest[-1].origin_confirmed)
            local_z = -0.16
            spin(0.3)
            assert not latest[-1].height_ready and latest[-1].origin_confirmed
            req = request(FlightCommand)
            req.ttl_ms = 3000
            req.command = FlightCommand.Request.COMMAND_TAKEOFF
            req.value = 1.0
            future = flight.call_async(req)
            until(future.done)
            assert not future.result().accepted and "高度基准不一致" in future.result().message
            local_z = 0.0
            origin_writes.clear()
            for connected, armed, landed in [(False, False, 1), (True, True, 1), (True, False, 2)]:
                state.connected, state.armed, ground.landed_state = connected, armed, landed
                spin(0.3)
                assert not reboot().accepted
            state.connected, state.armed, ground.landed_state = True, False, 1
            spin(0.3)
            publish_ground = False
            spin(3.2)
            assert not reboot().accepted
            assert not commands
            publish_ground = True
            until(lambda: latest[-1].on_ground)
            assert reboot().accepted
            until(lambda: len(commands) == 1)
            assert commands[0].command == 246 and commands[0].param1 == 1
            assert commands[0].param2 == 0 and commands[0].param3 == 0
            spin(0.4)
            assert not any(r.final and r.command == "reboot_fcu" for r in results)
            assert not reboot().accepted  # No duplicate reboot during an active transaction.
            req = request(FlightCommand)
            req.ttl_ms = 3000
            req.command = FlightCommand.Request.COMMAND_TAKEOFF
            req.value = 1.0
            future = flight.call_async(req)
            until(future.done)
            assert not future.result().accepted
            echo_origin = False
            publish_params = False
            publish_odin = False
            boot = 1_000_000_000
            spin(1.0)
            assert not origin_writes
            publish_odin = True
            until(lambda: origin_writes)
            spin(2.3)
            assert latest[-1].reboot_in_progress
            assert not any(r.final and r.command == "reboot_fcu" for r in results)
            echo_origin = True
            pubs["global_position/gp_origin"].publish(origin_writes[-1])
            spin(3.)  # Allow height agreement plus the whole two-second recovery window.
            assert latest[-1].reboot_in_progress and not latest[-1].thrust_mode_verified
            publish_velocity = False
            publish_params = True
            until(lambda: latest[-1].thrust_mode_verified and latest[-1].message_rates_configured)
            spin(2.3)  # Pose still advances, but a stale velocity cannot finish recovery.
            assert latest[-1].reboot_in_progress
            assert not any(r.final and r.command == "reboot_fcu" for r in results)
            resumed = node.get_clock().now()
            publish_velocity = True
            until(lambda: any(r.final and r.status == 1 and r.command == "reboot_fcu" for r in results), 10)
            final, = [r for r in results if r.final and r.command == "reboot_fcu"]
            assert (Time.from_msg(final.header.stamp) - resumed).nanoseconds >= 2_000_000_000
            until(lambda: not latest[-1].reboot_in_progress)
            assert not latest[-1].armed and latest[-1].on_ground
            assert origin_writes[-1].position == saved.position
            assert intervals.count(245) >= 2
            # External reboot has no requested command; the same passive recovery applies.
            spin(1.2)
            boot = 500_000_000
            until(lambda: latest[-1].reboot_in_progress)
            until(lambda: not latest[-1].reboot_in_progress, 10)
            assert len(commands) == 1
        finally:
            process.terminate()
            process.wait(timeout=10)
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)


@pytest.mark.parametrize("version, grant, expected", [("3.11", 41, 1), ("3.12", 0, 1), ("3.12", 41, 0)])
def test_reboot_client_binds_lease_and_result_to_one_command(monkeypatch, version, grant, expected):
    """Drive the CLI through in-memory calls only. A late result must not close this reboot."""
    import runpy
    from concurrent.futures import Future
    from unittest.mock import Mock

    import rclpy
    from builtin_interfaces.msg import Time
    from guided_interfaces.msg import ControlStatus, CommandResult
    from guided_interfaces.srv import AcquireControl, FlightCommand

    callbacks, requests, beats = {}, [], []
    node = Mock()
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=5)
    node.count_publishers.return_value = 1
    node.create_subscription.side_effect = lambda kind, topic, cb, qos: callbacks.update({kind: cb})
    node.create_timer.side_effect = lambda period, cb: callbacks.update(heartbeat=cb)
    node.create_publisher.return_value.publish.side_effect = beats.append

    def send(request):
        """All successful requests return immediately. The command still needs its real terminal."""
        requests.append(request)
        response = Future()
        if isinstance(request, AcquireControl.Request):
            response.set_result(AcquireControl.Response(granted=True, lease_generation=0 if request.release else grant))
        else:
            assert request.command == FlightCommand.Request.COMMAND_REBOOT_FCU
            response.set_result(FlightCommand.Response(accepted=True))
        return response

    def spin(_node, timeout_sec):
        """Report a wrong generation, then a wrong ticket, then the actual terminal."""
        if not requests:
            callbacks[ControlStatus](ControlStatus(interface_version=version, control_mode=ControlStatus.MODE_IDLE,
                                                  fcu_connected=True, on_ground=True))
            return
        callbacks["heartbeat"]()
        assert len(beats) <= 3
        command = requests[1]
        callbacks[CommandResult](CommandResult(
            source_id=command.source_id, command="reboot_fcu", final=True,
            sequence=command.sequence + int(len(beats) == 2), lease_generation=grant - int(len(beats) == 1),
            status=CommandResult.STATUS_SUCCEEDED if len(beats) == 3 else CommandResult.STATUS_FAILED,
        ))

    node.create_client.return_value.call_async.side_effect = send
    for name in ("init", "shutdown", "spin_until_future_complete"):
        monkeypatch.setattr(rclpy, name, Mock())
    monkeypatch.setattr(rclpy, "create_node", lambda name: node)
    monkeypatch.setattr(rclpy, "spin_once", spin)
    path = Path(__file__).resolve().parents[2] / "src/onboard_control/scripts/reboot_fcu_client.py"
    assert runpy.run_path(str(path))["main"]() == expected
    if expected:
        assert len(requests) == (1 if version == "3.12" else 0) and not beats
    else:
        assert [r.lease_generation for r in requests] == [0, grant, grant] and requests[-1].release
        assert requests[0].client_instance == requests[-1].client_instance != 0
        assert [r.lease_generation for r in beats] == [grant] * 3


@pytest.mark.parametrize("field", ["lease_grant_sequence", "motion_guard_state", "motion_guard"])
def test_reboot_cli_refuses_partial_overlay_before_ros_init(monkeypatch, field):
    """A partially rebuilt 3.12 status or request cannot be used for the standalone CLI."""
    import runpy

    import rclpy
    from guided_interfaces.msg import ControlStatus
    from guided_interfaces.srv import FlightCommand

    kind = FlightCommand.Request if field == "motion_guard" else ControlStatus
    fields = kind.get_fields_and_field_types().copy()
    del fields[field]
    monkeypatch.setattr(kind, "get_fields_and_field_types", staticmethod(lambda: fields))
    monkeypatch.setattr(rclpy, "init", lambda: pytest.fail("旧生成物不得建立连接"))
    path = Path(__file__).resolve().parents[2] / "src/onboard_control/scripts/reboot_fcu_client.py"
    assert runpy.run_path(str(path))["main"]() == 1
