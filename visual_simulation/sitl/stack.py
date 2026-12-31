"""Owned processes and a second local telemetry link for SITL-only evidence."""

from __future__ import annotations

import gzip
import json
import math
import os
import queue
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
from collections import deque
from contextlib import nullcontext
from dataclasses import asdict
from pathlib import Path

from ..recording import ROOT, sha256
from . import STATION_DRIVERS
from .isolation import FCU_URL, check_namespace, workspace
from .parameters import HOME, REQUIRED, fcu_parameters

# Odin normally starts before the FDM tap and the simulator. Other helpers do not own FCU ports.
_FCU_START = {"odin", "tap", "sitl"}


class Stack:
    """Only terminate processes created by this experiment; never stop existing services."""

    def __init__(self, rec, ardupilot):
        self.rec = rec
        self.ap = Path(ardupilot)
        self.ws = workspace()
        self.config = rec.path / "config"
        self.processes = {}
        self.commands = {}
        self.runtime = rec.path
        if rec.manifest["experiment"].get("camera_rig"):
            # isolation._BOOT mounts a fresh tmpfs here. Keep FCU and diagnostic
            # writes off the filesystem receiving the three full-rate cameras.
            check_namespace()
            self.runtime = Path(tempfile.mkdtemp(prefix="visual-sitl-", dir="/dev/shm"))
            rec.update(runtime_files={"storage": "private_tmpfs", "archived": False})
        self.logs = self.runtime / "logs"
        self.logs.mkdir()
        self.fdm = self.runtime / "sitl"
        self.fdm.mkdir()

    def archive(self):
        """Restore the normal recording layout after all log writers have stopped."""
        if self.runtime == self.rec.path:
            return
        if self.processes:
            raise RuntimeError("仿真子进程尚未停止，不能归档运行日志")
        files = size = 0
        errors = []
        for source in sorted(self.runtime.rglob("*")):
            relative = source.relative_to(self.runtime)
            target = self.rec.path / relative
            try:
                if source.is_symlink() or target.is_symlink() or not target.resolve().is_relative_to(self.rec.path):
                    raise OSError("不支持链接或超出本轮目录的路径")
                if source.is_dir():
                    # Startup diagnostics and exception.log may already be here.
                    target.mkdir(exist_ok=True)
                    continue
                if not source.is_file():
                    raise OSError("不支持的运行文件类型")
                compress = relative == Path("logs/line-input.jsonl")
                if compress:
                    if target.exists():
                        raise FileExistsError(f"已存在明文巡线输入 {target}")
                    target = target.with_suffix(".jsonl.gz")
                with source.open("rb") as src:
                    dst = target.open("xb")
                    try:
                        with dst:
                            # Stream directly from tmpfs. Count the gzip trailer after closing the encoder.
                            with (gzip.GzipFile(filename="", mode="wb", fileobj=dst, compresslevel=1, mtime=0)
                                  if compress else nullcontext(dst)) as output:
                                shutil.copyfileobj(src, output, length=1024 * 1024)
                            length = dst.tell()
                    except OSError:
                        # Do not let append_line or replay ingest a truncated file.
                        target.unlink(missing_ok=True)
                        raise
                size += length
                files += 1
            except OSError as exc:
                errors.append(f"{relative}: {exc}")
        self.rec.update(runtime_files={"storage": "private_tmpfs", "archived": not errors,
                                       "files": files, "bytes": size, "errors": errors})
        if errors:
            raise RuntimeError(f"隔离仿真日志归档失败 {len(errors)} 项，首项 {errors[0]}")

    def spawn(self, name, args, **kwargs):
        """Capture exact command line, process identity and a separate log per component."""
        # Only the first flight process needs empty ports. The running FCU will listen on both.
        if name in _FCU_START and _FCU_START.isdisjoint(self.commands):
            check_namespace()
            if subprocess.check_output(["ss", "-Hntl", "sport = :5760 or sport = :5762"]).strip():
                raise RuntimeError("隔离区中已有飞控端口监听（5760 或 5762），拒绝启动仿真")
        command = list(map(str, args))
        # Never hold up the FDM consumer hashing an already running SITL binary.
        digest = sha256(command[0])
        with (self.logs / f"{name}.log").open("ab") as log:
            p = subprocess.Popen(
                command,
                stdout=log,
                stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL,
                start_new_session=True,
                **kwargs,
            )
        self.processes[name] = p
        self.commands[name] = {"command": command, "pid": p.pid, "sha256": digest}
        return p

    def start_simulator(self):
        """Request ArduPilot's built-in ride-along state on an unused slave channel."""
        check_namespace()
        channel, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        with peer:
            # Buffer the short burst while discovery loads the first ROS type support.
            peer.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 2 * 1024 * 1024)
            self.spawn(
                "tap",
                [sys.executable, "-m", "visual_simulation.sitl.tap", peer.fileno()],
                pass_fds=(peer.fileno(),),
                cwd=ROOT,
            )
        defaults = self.ap / "Tools/autotest/default_params/copter.parm"
        revision = self.ws / "revision"
        node = self.ws / "correction_service/correction_service/node.py"
        watch = self.ws / "correction_service/correction_service/tag_watch.py"
        self.rec.update(
            stack={
                "home": HOME,
                "revision": revision.read_text().strip() if revision.is_file() else None,
                "node_sha256": sha256(node) if node.is_file() else None,
                "tag_watch_sha256": sha256(watch) if watch.is_file() else None,
                "controller_sha256": sha256(self.ws / "install/onboard_control/lib/onboard_control/onboard_control_node"),
                "defaults_sha256": sha256(defaults),
            }
        )
        self.spawn(
            "sitl",
            [
                self.ap / "build/sitl/bin/arducopter",
                "--model",
                "+",
                "--slave",
                "1",
                "--home=" + ",".join(map(str, HOME)),
                "--speedup",
                "1",
                "--serial0=tcp:0:nowait",
                "--defaults",
                f"{defaults},{self.config / 'sitl.parm'}",
            ],
            cwd=self.fdm,
        )
        return channel

    def start_ros(self):
        """Reuse the production bridge, MAVROS and onboard node with fresh snapshots."""
        suffix = ["--ros-args", "--params-file"]
        extnav = self.ws / "build/test-extnav/install/extnav_bridge/lib/extnav_bridge"
        self.spawn(
            "extnav", [extnav / "extnav_to_vision_pose_native", *suffix, self.config / "odin_extrinsics.yaml",
                       "-p", "steady_output_timers:=true"]
        )
        self.spawn(
            "mavros",
            [
                "/opt/ros/jazzy/lib/mavros/mavros_node",
                *suffix,
                self.config / "apm_config.yaml",
                "-p",
                f"fcu_url:={FCU_URL}",
                "-p",
                "gcs_url:=''",
            ],
        )
        experiment = self.rec.manifest["experiment"]
        # Ignore configured physical camera workers, even for non-line profiles.
        options = ["-p", "line_follow_worker:=''", "-p", "line_follow_preload:=false"]
        env = self.camera_env()
        # ground_station may choose straight or line at takeoff. Both need a safe virtual
        # worker configured before the onboard process starts.
        visual_station = self.rec.manifest.get("driver") in STATION_DRIVERS and not experiment["native_planner"]
        if experiment["video"]["backend"] != "none" and (experiment["strategy"] == "line" or visual_station):
            from line_follow.config import load_settings

            adapter = ROOT / "visual_simulation/line/ros_input.py"
            settings = asdict(load_settings(self.ws / "config/aircraft/simulation"))
            if not all((self.ws / "line_follow" / name).is_file() for name in ("worker.py", "config.py")):
                raise RuntimeError("该隔离构建缺少巡线视觉或配置模块，请重建对应版本")
            env.update(
                PATH=f"{self.ws}/.venv/bin:" + env["PATH"],
                LINE_SETTINGS=json.dumps(settings),
                LINE_ALGORITHM_CAMERA=str(self.rec.path / "calibration.yaml"),
                LINE_INPUT_TRACE=str(self.logs / "line-input.jsonl"),
                LINE_EXIT_AFTER_S=str(experiment["line_exit_after_s"]),
            )
            options = ["-p", f"line_follow_worker:={adapter}", "-p", "line_follow_preload:=true"]
            self.rec.update(line_settings=settings, line_sources={p.name: sha256(p) for p in [
                adapter, *(self.ws / "line_follow" / n for n in ("worker.py", "config.py", "geometry.py", "detector.py"))
            ]})
        if experiment["tag_search"]:
            clearance = float(experiment["search_forward_clearance_m"])
            options.extend(["-p", f"tag_search_forward_clearance_m:={clearance}"])
            if experiment["search_step_m"]:
                step, dwell = float(experiment["search_step_m"]), float(experiment["search_dwell_s"])
                options.extend(["-p", f"tag_search_step_m:={step}", "-p", f"tag_search_dwell_seconds:={dwell}"])
        self.spawn(
            "onboard",
            [
                self.ws / "install/onboard_control/lib/onboard_control/onboard_control_node",
                *suffix,
                self.config / "control.yaml",
                "-p",
                "simulation_calibration:=" + ("true" if experiment.get("timed_calibration") else "false"),
                "-p",
                "require_odin:=true",
                *options,
            ],
            env=env,
        )
        if experiment["native_planner"]:
            self.start_planner()
        if self.rec.manifest["experiment"]["correction"] != "off":
            self.start_tag()

    def start_planner(self):
        """An explicitly built bridge and the external native dual-tree planner only."""
        marker = self.ws / "planner-root"
        if not marker.is_file():
            raise RuntimeError("请使用 VISUAL_SIM_AVOIDANCE=1 bash visual_simulation/build_sitl.sh 构建")
        planner = Path(marker.read_text().strip())
        config = self.ws / "config/aircraft/simulation/avoidance/planner.yaml"
        binary = planner / "install/path_planning/lib/path_planning/path_planning_node"
        bridge = self.ws / "install/avoidance_bridge/lib/avoidance_bridge/avoidance_bridge_node"
        self.rec.update(
            planner={
                "executable": str(binary),
                "sha256": sha256(binary),
                "bridge_sha256": sha256(bridge),
                "config_sha256": sha256(config),
                "frame": "map",
                "mode": "identity",
                "cloud": "/simulation/scan",
            }
        )
        self.spawn(
            "planner",
            [
                "/usr/bin/bash",
                "-ec",
                """
source "$1/install/local_setup.bash"
source "$VISUAL_SIM_STACK/install/local_setup.bash"
exec ros2 launch avoidance_bridge avoidance.launch.py coordinate_mode:=identity \
    config:="$2" cloud:=/simulation/scan odom:=/mavros/local_position/odom
""",
                "planner",
                planner,
                config,
            ],
            cwd=self.ws,
        )

    def camera_env(self):
        """Use the session-local virtual capture address in both vision readers."""
        env = os.environ.copy()
        if self.rec.manifest["experiment"]["shared_camera"]:
            env["VISUAL_SIM_SHARED_CAMERA"] = str(self.config / "correction")
        return env

    def start_tag(self):
        self.spawn(
            "tag",
            [sys.executable, "-m", "visual_simulation.sitl.calibration", str(self.config / "correction")],
            cwd=ROOT, env=self.camera_env(),
        )

    def check(self):
        for name, process in self.processes.items():
            if process.poll() is not None:
                raise RuntimeError(f"{name} 已退出，详见 {self.rec.path / 'logs' / (name + '.log')}")

    def stop(self, name):
        p = self.processes[name]
        if p.poll() is not None:
            del self.processes[name]
            return
        p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=4)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()
            self.rec.event("cleanup", f"已结束未退出的仿真子进程 {name}")
        del self.processes[name]

    def close(self):
        # Stop SITL while the JSON pump still supplies its clock.
        for name in list(reversed(self.processes)):
            self.stop(name)


class Telemetry:
    """Observe SIM_STATE separately from truth and verify the local EKF parameters."""

    def __init__(self, rec):
        from pymavlink import mavutil

        self.rec = rec
        self.link = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)
        self.parameters = {}
        params = fcu_parameters(rec.manifest["experiment"])
        self.required = {**REQUIRED, **{k: params[k] for k in ("VISO_POS_M_NSE", "VISO_YAW_M_NSE")}}
        self.origin = None
        self.heartbeat = False
        self.prearm = False
        self.sim_messages = 0
        self.motors = bool(rec.manifest["scene"].get("world", {}).get("crop"))
        # FDM arrives in batches. A newer telemetry packet may already have
        # arrived when the consumer processes an earlier receipt.
        self.esc, self.pwm = deque(maxlen=64), deque(maxlen=64)
        self.mav = self.link.mav
        self.next_poll = 0.0
        self.mavlink = mavutil.mavlink
        self.error = None
        self.stop = threading.Event()
        self.requests = queue.SimpleQueue()
        self.reader = threading.Thread(target=self._monitor, daemon=True)
        self.reader.start()

    def _monitor(self):
        """Timestamp telemetry independently of the slower mission and GUI loops."""
        try:
            while not self.stop.is_set():
                self.link.select(0.005)
                self._service()
                while not self.requests.empty():
                    self._send_shove(*self.requests.get_nowait())
        except Exception as exc:  # noqa: BLE001 - re-raised by the main mission loop.
            self.error = exc

    def close(self):
        self.stop.set()
        self.reader.join()
        self.link.close()

    def motor_sample(self, receipt):
        """Prefer a recent four-channel ESC sample. Ignore unimplemented SITL zero RPM."""
        data = {}
        for name, history in (("outputs", self.pwm), ("rpm", self.esc)):
            for arrival, values in reversed(tuple(history)):
                if arrival <= receipt:
                    if receipt - arrival < 250_000_000:
                        data[name] = values
                        data[name + "_arrival_ns"] = arrival
                    break
        return data

    def _service(self):
        """Handle telemetry from the loopback-only link, including parameter readback."""
        while (message := self.link.recv_match(blocking=False)) is not None:
            kind = message.get_type()
            if kind == "HEARTBEAT" and not self.heartbeat:
                if (
                    message.autopilot != self.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
                    or message.type != self.mavlink.MAV_TYPE_QUADROTOR
                    or message.get_srcSystem() != 1
                ):
                    raise RuntimeError("SITL 心跳来源与本地 ArduCopter 不一致")
                self.heartbeat = True
                if self.motors:
                    for message_id in (self.mavlink.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW,
                                       self.mavlink.MAVLINK_MSG_ID_ESC_TELEMETRY_1_TO_4):
                        self.mav.command_long_send(1, 1, self.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                                                   0, message_id, 10000, 0, 0, 0, 0, 0)
                self.mav.command_long_send(
                    1,
                    1,
                    self.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                    0,
                    self.mavlink.MAVLINK_MSG_ID_SIM_STATE,
                    10000,
                    0,
                    0,
                    0,
                    0,
                    0,
                )
                self.mav.command_long_send(
                    1,
                    1,
                    self.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                    0,
                    self.mavlink.MAVLINK_MSG_ID_SYS_STATUS,
                    250000,
                    0,
                    0,
                    0,
                    0,
                    0,
                )
            elif self.motors and kind == "SERVO_OUTPUT_RAW" and message.port == 0:
                self.pwm.append((time.time_ns(), [getattr(message, f"servo{i}_raw") for i in range(1, 5)]))
            elif self.motors and kind == "ESC_TELEMETRY_1_TO_4":
                # This SITL build publishes an all-zero ESC placeholder even in flight.
                # Only accept stops once this stream has shown real nonzero speeds.
                if self.esc or any(message.rpm):
                    self.esc.append((time.time_ns(), list(message.rpm)))
            elif kind == "SYS_STATUS":
                self.prearm = bool(
                    message.onboard_control_sensors_health
                    & message.onboard_control_sensors_enabled
                    & self.mavlink.MAV_SYS_STATUS_PREARM_CHECK
                )
            elif kind == "SIM_STATE":
                # SIM_STATE has no source time. It may be assessed, never used to generate Odin.
                now = time.time_ns()
                self.sim_messages += 1
                self.rec.append(
                    "sim_state", self.rec.seconds(now), arrival_ns=now, sample_ns=None, **message.to_dict()
                )
            elif kind == "STATUSTEXT":
                self.rec.event("fcu", str(message.text))
            elif kind == "PARAM_VALUE":
                self.parameters[message.param_id] = message.param_value
                if message.param_id in ("SIM_SHOVE_Y", "SIM_SHOVE_TIME"):
                    self.rec.event(
                        "force_readback",
                        "模拟器确认受力参数",
                        parameter=message.param_id,
                        value=message.param_value,
                    )
            elif kind == "GPS_GLOBAL_ORIGIN":
                self.origin = [message.latitude, message.longitude, message.altitude]
        if self.heartbeat and time.monotonic() >= self.next_poll:
            self.next_poll = time.monotonic() + 1.0
            for name in self.required.keys() - self.parameters.keys():
                self.mav.param_request_read_send(1, 1, name.encode(), -1)
            if self.origin is None:
                # GPS is disabled. Set precisely the SITL home rather than the site origin.
                lat, lon, alt, _ = HOME
                self.mav.system_time_send(time.time_ns() // 1000, 0)
                self.mav.set_gps_global_origin_send(1, round(lat * 1e7), round(lon * 1e7), round(alt * 1000))
                self.mav.command_long_send(
                    1,
                    1,
                    self.mavlink.MAV_CMD_REQUEST_MESSAGE,
                    0,
                    self.mavlink.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                )

    def ready(self):
        if not self.origin or not self.sim_messages or not self.parameters.keys() >= self.required.keys():
            return False
        if self.origin != [round(HOME[0] * 1e7), round(HOME[1] * 1e7), round(HOME[2] * 1000)]:
            raise RuntimeError(f"EKF 原点与仿真 Home 不符 {self.origin}")
        for key, expected in self.required.items():
            if not math.isclose(self.parameters[key], expected, rel_tol=1e-6):
                raise RuntimeError(f"{key} 期望 {expected}，读回 {self.parameters[key]}")
        return True

    def shove(self, left, duration):
        """Apply a physical FRD-frame SITL acceleration, independent of Odin."""
        self.requests.put((left, duration))

    def _send_shove(self, left, duration):
        for key, value in ((b"SIM_SHOVE_Y", -left), (b"SIM_SHOVE_TIME", round(duration * 1000))):
            self.mav.param_set_send(1, 1, key, value, self.mavlink.MAV_PARAM_TYPE_REAL32)
        self.rec.event("shove", "SITL 机体左向加速度", acceleration_m_s2=left, duration_s=duration)
