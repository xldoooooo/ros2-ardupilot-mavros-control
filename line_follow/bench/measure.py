"""Measure the stock or upgraded *idle*, disconnected control node and a local load.

No command publishers, vehicle link, mission services or real telemetry. LTTng
isolates the period of the control timer from other callbacks and the 10 Hz status.
Run with the project interpreter and the native overlays sourced.
"""

import argparse
import collections
import contextlib
import json
import os
import re
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import psutil

# A bench domain distinct from both hardware and local SITL. Only subscribe.
DOMAIN = "219"
CAMERA = "/dev/v4l/by-id/usb-YLX-WYZ-260812_UQ212_UQ212-video-index0"
PROFILE = Path("config/aircraft/uav002")
PROBE = "/line2_bench"
DUMMY = "/line2_isolated_dummy"


def stats(data):
    """Summarize finite durations, retaining the peak and the number of samples."""
    if not len(data):
        return {}
    return dict(n=len(data), **dict(zip(("median", "p95", "p99", "max"),
                                          np.round(np.percentile(data, [50, 95, 99, 100]), 5).tolist())))


def trace_summary(output, pid, start, end):
    """Resolve the original 100 Hz rcl timer handle, then follow its callback."""
    rows = subprocess.check_output(["babeltrace", "--clock-seconds", "--no-delta",
                                    str(output / "ctf")], text=True).splitlines()
    handle = callback = None
    starts, periods, work = [], [], []
    for row in rows:
        if f"vpid = {pid}," not in row:
            continue
        if "ros2:rcl_timer_init:" in row and "period = 10000000 " in row:
            handle = re.search(r"timer_handle = (\w+)", row)[1]
        if handle and "ros2:rclcpp_timer_callback_added:" in row and f"timer_handle = {handle}," in row:
            callback = re.search(r"callback = (\w+)", row)[1]
        if not callback or f"callback = {callback}" not in row:
            continue
        stamp = int(row[1:row.index("]")].replace(".", ""))
        if not start <= stamp < end:
            continue
        if "ros2:callback_start:" in row:
            if starts:
                periods.append((stamp - starts[-1]) * 1e-6)
            starts.append(stamp)
        elif "ros2:callback_end:" in row and starts:
            work.append((stamp - starts[-1]) * 1e-6)
    if not periods:
        raise RuntimeError("No 100 Hz control trace")
    np.savetxt(output / "ticks_ns.txt", starts, fmt="%d")
    return {"period_ms": stats(periods), "abs_jitter_ms": stats(np.abs(np.array(periods) - 10.)),
            "over15ms": sum(p > 15 for p in periods), "work_ms": stats(work)}


@contextlib.contextmanager
def trace(output):
    """Scope a userspace-only tracing session to this run."""
    session = f"line2-bench-{os.getpid()}"
    def command(*args):
        subprocess.run(["lttng", *args], stdout=subprocess.DEVNULL, check=True)
    command("create", session, "--output", str(output / "ctf"))
    try:
        command("enable-event", "-s", session, "--userspace", "ros2:rcl_timer_init,"
                "ros2:rclcpp_timer_callback_added,ros2:callback_start,ros2:callback_end")
        command("add-context", "-s", session, "-u", "-t", "vpid", "-t", "vtid")
        command("start", session)
        yield
        command("stop", session)
    finally:
        command("destroy", session)


def sample(processes):
    """Use cumulative thread times, including workers migrating across cores."""
    row = {"wall_ns": time.time_ns(), "mono_ns": time.monotonic_ns(),
           "cores": psutil.cpu_percent(percpu=True), "processes": {}}
    for name, proc in processes.items():
        if proc.poll() is not None:
            raise RuntimeError(f"{name} exited unexpectedly ({proc.returncode})")
        parent = psutil.Process(proc.pid)
        for obj in [parent] + parent.children(recursive=True):
            with contextlib.suppress(psutil.NoSuchProcess):
                cpu = obj.cpu_times()
                row["processes"][str(obj.pid)] = {
                    "group": name, "name": obj.name(), "rss": obj.memory_info().rss,
                    "cpu": cpu.user + cpu.system,
                    "threads": {str(t.id): t.user_time + t.system_time for t in obj.threads()}}
    row["temp"] = {p.joinpath("type").read_text().strip(): int(p.joinpath("temp").read_text()) / 1000
                   for p in Path("/sys/class/thermal").glob("thermal_zone*") if p.joinpath("temp").exists()}
    row["mhz"] = [f.current for f in psutil.cpu_freq(percpu=True) or []]
    row["throttle"] = {}
    for device in Path("/sys/class/thermal").glob("cooling_device*"):
        kind = (device / "type").read_text().strip()
        if "throttle" in kind or kind.startswith("cpufreq"):
            row["throttle"][kind] = int((device / "cur_state").read_text())
    return row


def summarize(rows):
    """Report single-core percentages, memory ranges and per-thread totals."""
    samples = collections.defaultdict(list)
    for row in rows:
        for pid, data in row["processes"].items():
            samples[pid].append((row["mono_ns"], data))
    result = {}
    for pid, values in samples.items():
        times, data = zip(*values)
        elapsed = (times[-1] - times[0]) / 1e9
        if elapsed < .5:
            continue
        initial, final = data[0], data[-1]
        threads = {tid: round((t - initial["threads"].get(tid, 0)) / elapsed * 100, 3)
                   for tid, t in final["threads"].items()}
        result[pid] = {"name": initial["name"], "group": initial["group"], "seconds": round(elapsed, 3),
                           "cpu": round(100 * (final["cpu"] - initial["cpu"]) / elapsed, 3),
                           "threads": threads, "hottest": max(threads.values(), default=0),
                           "rss_mib": stats([r["rss"] / 2**20 for r in data]),
                           "rss_growth_mib": round((final["rss"] - initial["rss"]) / 2**20, 3)}
    return {"processes": result, "core_mean": np.mean([r["cores"] for r in rows[1:]], axis=0).round(2).tolist(),
                "core_peak": np.max([r["cores"] for r in rows[1:]], axis=0).tolist(),
                "temp": {name: stats([r["temp"][name] for r in rows]) for name in rows[0]["temp"]},
                "mhz": stats([v for r in rows for v in r["mhz"]]),
                "throttle_max": {key: max(r["throttle"][key] for r in rows)
                              for key in rows[0].get("throttle", {})}}


@contextlib.contextmanager
def launch(output, name, command):
    """Stop only the child group started here, including on a failed check."""
    with (output / (name + ".log")).open("wb") as log:
        proc = subprocess.Popen(command, stdout=log, stderr=log, start_new_session=True)
        try:
            yield proc
        finally:
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                if proc.poll() is not None:
                    break
                if sig == signal.SIGINT:
                    proc.send_signal(sig)  # Allow the parent to exercise its ordinary release path.
                else:
                    os.killpg(proc.pid, sig)
                with contextlib.suppress(subprocess.TimeoutExpired):
                    proc.wait(4)


def camera_rate(output, start, end):
    """Report kernel SOE times and sequence losses, independent of requested fps."""
    frames = re.findall(r"seq:\s*(\d+).*?ts: (\d+\.\d+)", (output / "load.log").read_text())
    seq, times = zip(*[(int(i), float(t)) for i, t in frames if start <= float(t) * 1e9 < end])
    return {"delivered": len(times), "seq_lost": seq[-1] - seq[0] + 1 - len(seq),
                "hz": (len(times) - 1) / (times[-1] - times[0]), "period_ms": stats(np.diff(times) * 1e3)}


def run(args):
    """Use the same sampling tools, overlays and unarmed control path for each load."""
    import rclpy
    from mavros_msgs.msg import AttitudeTarget
    from rclpy.qos import qos_profile_sensor_data

    from guided_interfaces.msg import ControlStatus

    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    os.environ["ROS_LOG_DIR"] = str(output)
    statuses, outputs = [], []
    with trace(output), contextlib.ExitStack() as stack:
        rclpy.init()
        stack.callback(rclpy.shutdown)
        observer = rclpy.create_node("line2_observe")
        stack.callback(observer.destroy_node)
        observer.create_subscription(ControlStatus, PROBE + "/status", statuses.append, qos_profile_sensor_data)
        observer.create_subscription(AttitudeTarget, DUMMY + "/setpoint_raw/attitude", outputs.append,
                                     qos_profile_sensor_data)
        binary = Path("install/onboard_control/lib/onboard_control/onboard_control_node")
        worker = Path("line_follow/run.sh").resolve()
        if args.installed and not os.access(worker, os.X_OK):
            raise RuntimeError(f"Missing {worker}")
        node = stack.enter_context(launch(output, "control", [
            str(binary), "--ros-args", "--params-file", str(PROFILE / "control.yaml"),
            "-p", f"mavros_prefix:={DUMMY}", "-p", f"interface_prefix:={PROBE}",
            "-p", "video_prefix:=/line2_video", "-p", "priority_parameter_reads:=false",
            *(["-p", f"line_follow_worker:={worker}"] if args.installed else [])]))
        processes = {"control": node}
        if args.camera:
            if subprocess.run(["fuser", CAMERA], capture_output=True, check=False).returncode == 0:
                raise RuntimeError("Camera already occupied")
            processes["capture"] = stack.enter_context(launch(output, "load", [
                "v4l2-ctl", "-d", CAMERA, "--set-fmt-video=width=1920,height=1200,pixelformat=MJPG",
                "--set-parm=60", "--stream-mmap=4", "--stream-to=/dev/null", "--verbose"]))
        elif args.load:
            processes["load"] = stack.enter_context(launch(output, "load", args.load))
        rows = []
        def collect_until(until):
            while time.monotonic() < until:
                rclpy.spin_once(observer, timeout_sec=.10)
                if outputs or (statuses and (statuses[-1].armed or statuses[-1].fcu_connected)):
                    raise RuntimeError("Unexpected real connection, armed state or output")
        collect_until(time.monotonic() + args.warmup)
        if not statuses:
            raise RuntimeError("No idle control status")
        if args.installed and (statuses[-1].interface_version != "3.12" or
                               statuses[-1].line_follow_protocol != 1):
            raise RuntimeError("Unexpected runtime interface")
        (output / "maps").write_text(Path(f"/proc/{node.pid}/maps").read_text())
        (output / "exe").write_text(os.readlink(f"/proc/{node.pid}/exe"))
        begin = time.monotonic()
        for i in range(args.seconds + 1):
            collect_until(begin + i)
            rows.append(sample(processes))
        (output / "resources.json").write_text(json.dumps(rows))
    result = summarize(rows)
    result.update(trace_summary(output, node.pid, rows[0]["wall_ns"], rows[-1]["wall_ns"]))
    result.update(version=statuses[-1].interface_version, fcu_connected=statuses[-1].fcu_connected,
                  armed=statuses[-1].armed, setpoints=len(outputs), statuses=len(statuses),
                  deadline_misses=statuses[-1].deadline_miss_count, warmup=args.warmup)
    if args.camera:
        result["camera"] = camera_rate(output, rows[0]["mono_ns"], rows[-1]["mono_ns"])
    (output / "summary.json").write_text(json.dumps(result, indent=2))
    print(json.dumps({k: v for k, v in result.items() if k not in ("temp", "processes")}),
          [(v["name"], v["cpu"], v["hottest"]) for v in result["processes"].values()], flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--warmup", type=float, default=6.)
    parser.add_argument("--seconds", type=int, default=45)
    parser.add_argument("--installed", action="store_true", help="Configure the optional worker, leave unselected")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--camera", action="store_true")
    mode.add_argument("--load", nargs=argparse.REMAINDER, help="Isolated offline replay executable and arguments")
    for name in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_LOCALHOST_ONLY"):
        os.environ.pop(name, None)
    os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_DOMAIN_ID=DOMAIN)
    run(parser.parse_args())
