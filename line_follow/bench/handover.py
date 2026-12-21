"""Physical refresh-camera bench, separate from automated tests.

Run from the checkout with a disconnected consumer, no flight stack or real
odometry. Only synthetic status and odometry go to private local topics.
"""
import argparse
import csv
import json
import os
import shutil
import signal
import subprocess
import time
from contextlib import ExitStack, contextmanager
from pathlib import Path

import psutil
import yaml

from project_configuration import config_dir

# Do not use the production Odin, correction or vehicle endpoints, even on localhost.
PREFIX = "/line_bench_tag"
OWNER = "/correction_service/set_calibration_owner"


def owners(device):
    """Read current holders; never send a signal to a PID obtained from fuser."""
    check = subprocess.run(["fuser", str(device)], capture_output=True, text=True, timeout=3, check=False)
    if check.returncode not in (0, 1):
        raise RuntimeError(check.stderr)
    return [int(pid) for pid in check.stdout.split()]


def private_profile(output):
    """Keep actual camera, tag and mounting files intact. Isolate topics and journals."""
    source = config_dir() / "correction"
    profile = output / "profile"
    profile.mkdir()
    for name in ("intrinsics.yaml", "extrinsics.yaml", "lens.conf", "tag_pose.csv"):
        shutil.copyfile(source / name, profile / name)
    settings = yaml.safe_load((source / "general_settings.yaml").read_text())
    path = settings["fcu_reference"]["extrinsics_file"]
    settings["fcu_reference"]["extrinsics_file"] = str((source / path).resolve())
    settings["logging"]["directory"] = str(output / "tag")
    image = settings["topics"]["camera_image"]
    for key in settings["topics"]:
        settings["topics"][key] = PREFIX + settings["topics"][key]
    (profile / "general_settings.yaml").write_text(yaml.safe_dump(settings))
    (profile / "camera.conf").write_text((source / "camera.conf").read_text().replace(image, PREFIX + image))
    return profile


def run(consumer, output):
    """Exercise the real service and its camera, using dry runs stopped before any application."""
    import rclpy
    from correction_service.node import CorrectionServiceNode
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile

    from correction_interfaces.msg import CorrectionStatus, ExtnavCorrectionStatus
    from correction_interfaces.srv import (
        SetCalibrationOwner,
        StartCorrection,
        StopCorrection,
    )

    if config_dir().name != "uav002" or not consumer.is_file():
        raise RuntimeError("Expected the refresh profile and an offline bench consumer")
    output.mkdir(parents=True)
    os.environ["ROS_LOG_DIR"] = str(output)
    events = []
    with ExitStack() as stack:
        rclpy.init()
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("line_bench_camera")
        stack.callback(node.destroy_node)
        service = CorrectionServiceNode(
            parameter_overrides=[Parameter("config_dir", value=str(private_profile(output)))],
            cli_args=["--ros-args", "-r", OWNER + ":=" + PREFIX + OWNER,
                      "-r", "/correction_service/configure_tags:=" + PREFIX + "/configure_tags"])
        stack.callback(service.destroy_node)
        stack.callback(service.close)
        device = service.config.camera.device
        if owners(device):
            raise RuntimeError("Camera in use before the test")
        executor = SingleThreadedExecutor()
        stack.callback(executor.shutdown)
        executor.add_node(service)
        executor.add_node(node)
        topics = service.config.topics
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        current = []
        node.create_subscription(CorrectionStatus, topics["correction_status"], current.append, qos)
        pose_pub = node.create_publisher(Odometry, topics["raw_odometry"], 1)
        ext_pub = node.create_publisher(ExtnavCorrectionStatus, topics["extnav_status"], qos)
        start = node.create_client(StartCorrection, topics["start_service"])
        stop = node.create_client(StopCorrection, topics["stop_service"])
        owner = node.create_client(SetCalibrationOwner, PREFIX + OWNER)
        ext = ExtnavCorrectionStatus(
            interface_version="2.0", service_available=True, odin_available=True,
            odin_session_id="bench-only", horizontal_reference_mode="local_identity_origin",
            final_sample_available=True, final_sample_odin_session_id="bench-only",
            final_sample_reference_mode="local_identity_origin", lever_arm_x_m=.085,
            lever_arm_y_m=-.0315, lever_arm_z_m=.06)
        raw = Odometry(child_frame_id="fcu")
        raw.header.frame_id = "odom"
        raw.pose.pose.position.z = .9
        raw.pose.pose.orientation.w = 1.

        def feed():
            raw.header.stamp = node.get_clock().now().to_msg()
            pose_pub.publish(raw)

        def status():
            ext.header.stamp = node.get_clock().now().to_msg()
            ext_pub.publish(ext)

        node.create_timer(.01, feed)
        node.create_timer(.1, status)

        def snapshot():
            # A device query can straddle activation. Timestamp the end of the query.
            holders = owners(device)
            return {"time_ns": time.time_ns(), "owners": holders}

        def log(action, sample=None, **details):
            row = dict(event=action, **(sample or snapshot()), **details)
            print(json.dumps(row, ensure_ascii=False), flush=True)
            events.append(row)
            (output / "handover.json").write_text(json.dumps(events, ensure_ascii=False, indent=2))

        def wait(test, seconds=12.):
            until = time.monotonic() + seconds
            while not test():
                if time.monotonic() > until:
                    raise TimeoutError(current[-1].message if current else "no state")
                executor.spin_once(timeout_sec=.02)

        def call(client, request):
            future = client.call_async(request)
            wait(future.done, 4.)
            response = future.result()
            if not response.accepted:
                raise RuntimeError(response.message)
            return response

        wait(lambda: current and current[-1].service_odin_session_id == "bench-only"
             and all(c.service_is_ready() for c in [owner, start, stop]))
        instance = current[-1].service_instance_id

        @contextmanager
        def line(name, *, busy=False, fault=None, prime_ms=0):
            """Only signal the direct child of the consumer this test just created."""
            folder = output / name
            folder.mkdir()
            began = time.time_ns()
            env = os.environ.copy()
            if prime_ms:
                env["LINE_BENCH_PRIME_MS"] = str(prime_ms)
            with (folder / "line.log").open("w") as stream:
                proc = subprocess.Popen([str(consumer), str(Path("line_follow/run.sh").resolve()), str(folder)],
                                        stdout=stream, stderr=stream, start_new_session=True, env=env)
                parent = psutil.Process(proc.pid)
                try:
                    if prime_ms:
                        samples = []
                        while time.time_ns() < began + prime_ms * 1_000_000:
                            samples.append(snapshot())
                            executor.spin_once(timeout_sec=.015)
                        wait(lambda: "activation_ns=" in (folder / "line.log").read_text())
                        began = next(int(row.split("=")[1]) for row in (folder / "line.log").read_text().splitlines()
                                     if row.startswith("activation_ns="))
                        prior = [s for s in samples if s["time_ns"] < began]
                        if not prior or any(s["owners"] for s in prior):
                            raise RuntimeError("No confirmed exclusive pre-activation interval")
                        log(name + "_primed", sample=prior[-1], checks=len(prior),
                            prime_ms=prime_ms, activation_ns=began)
                    if busy:
                        wait(lambda: "已被占用" in (folder / "line.log").read_text(), 6.)
                        wait(lambda: not parent.children())
                        log(name, rejected=True)
                    else:
                        wait(lambda: "相机已就绪" in (folder / "line.log").read_text(), 7.)
                        children = parent.children()
                        if len(children) != 1 or owners(device) != [children[0].pid]:
                            raise RuntimeError("Unexpected camera ownership")
                        child = children[0]
                        log(name, pid=child.pid, threads=child.num_threads())
                    yield
                    if fault:
                        if not child.is_running() or child.ppid() != proc.pid:
                            raise RuntimeError("Lost the process identity")
                        child.send_signal(fault)
                        if fault == signal.SIGKILL:
                            wait(lambda: not parent.children(), 3.)
                        log(name + "_fault", signal=int(fault))
                finally:
                    if proc.poll() is None:
                        proc.send_signal(signal.SIGINT)
                        proc.wait(timeout=5.)
                if proc.returncode:
                    raise RuntimeError(f"Consumer exit {proc.returncode}")
            if not busy and (child.is_running() or owners(device)):
                raise RuntimeError("Line process or camera was not released")
            with (folder / "consume.csv").open() as data:
                stamps = [int(row["stamp"]) for row in csv.DictReader(data) if int(row["stamp"])]
            if busy and stamps or not busy and (not stamps or min(stamps) < began or stamps != sorted(set(stamps))):
                raise RuntimeError("Missing, stale or duplicate frame")
            log(name + "_released", frames=len(stamps), first_after_open_ms=(stamps[0]-began)*1e-6 if stamps else None)

        def tag(name, *, occupied=False, cancel_early=False, check_busy=False):
            """Acquire actual owner, start FIRST with apply=false and observe full teardown."""
            source = "line-camera-test-" + name
            common = {"source_id": source, "expected_service_instance_id": instance}
            call(owner, SetCalibrationOwner.Request(**common, acquire=True))
            wait(lambda: current[-1].automatic_owner == source)
            started = call(start, StartCorrection.Request(
                **common, stamp=node.get_clock().now().to_msg(), sequence=1,
                operation=StartCorrection.Request.OPERATION_FIRST, expected_tag_id=0,
                window_size=current[-1].window_size, expected_window_revision=current[-1].window_revision,
                expected_extnav_revision=0, apply=False))
            wait(lambda: current[-1].job_id == started.job_id)
            if occupied:
                wait(lambda: not current[-1].active)
                if current[-1].state != CorrectionStatus.STATE_FAILED or "占用" not in current[-1].message:
                    raise RuntimeError(current[-1].message)
                log(name, rejected=True, message=current[-1].message)
            else:
                wait(lambda: current[-1].frames_received > 0 if cancel_early else
                     current[-1].state == CorrectionStatus.STATE_SAMPLING and current[-1].frames_processed > 1)
                holders = owners(device)
                if len(holders) != 1:
                    raise RuntimeError("Tag does not own the camera exclusively")
                tag_process = psutil.Process(holders[0])
                log(name, frames=current[-1].frames_received, processed=current[-1].frames_processed,
                    job=started.job_id, executable=tag_process.name())
                if check_busy:
                    with line("line_busy", busy=True):
                        if owners(device) != holders:
                            raise RuntimeError("Line acquisition replaced a live Tag owner")
                if not cancel_early:
                    call(stop, StopCorrection.Request(**common, stamp=node.get_clock().now().to_msg(),
                                                      sequence=2, job_id=started.job_id))
            call(owner, SetCalibrationOwner.Request(**common, acquire=False))
            wait(lambda: not current[-1].active and current[-1].resources_released and
                 not current[-1].automatic_owner_releasing and not current[-1].automatic_owner)
            if current[-1].extnav_applied or current[-1].window_count or current[-1].apply_requested:
                raise RuntimeError("Dry camera test unexpectedly changed state")
            if not occupied and (tag_process.is_running() or owners(device)):
                raise RuntimeError("Tag process or camera was not released")
            log(name + "_released", state=current[-1].state, message=current[-1].message)

        log("idle")
        with line("first"):
            tag("tag_busy", occupied=True)
        tag("tag", check_busy=True)
        with line("after_tag", fault=signal.SIGKILL, prime_ms=300):
            pass
        tag("cancel_start", cancel_early=True)
        with line("stalled", fault=signal.SIGSTOP):
            pass
        tag("repeat")
        with line("last", prime_ms=1000):
            pass
        log("done")
    if owners(device):
        raise RuntimeError("Camera not released after service shutdown")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("consumer", type=Path)
    parser.add_argument("output", type=Path)
    options = parser.parse_args()
    for key in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_LOCALHOST_ONLY"):
        os.environ.pop(key, None)
    os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_DOMAIN_ID="219",
                      OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1")
    run(options.consumer.resolve(), options.output.resolve())
