"""Explicit original-window SITL flight, viewer fault injection and archive audit.

Run one case per fresh visual_simulation/local directory. --verify only reads
an existing case. The station and display own their usual storage reservations.
"""

import argparse
import csv
import json
import os
import signal
import sys
import threading
import time
from contextlib import contextmanager
from dataclasses import asdict
from itertools import pairwise
from pathlib import Path

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from visual_simulation.metrics import _camera, _control, stats
from visual_simulation.profile_run import sample
from visual_simulation.recording import Recording, file_digest, write_json
from visual_simulation.ue.StrawberrySim.Source.storage_guard import LOCAL, reserve

# Same short out-and-back route in the station's odom frame for all four backends.
ROUTE = ((0.55, 0., 1.2, 0.), (0., 0., 1.2, 0.))
COMMANDS = ("takeoff", "waypoints", "land")


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


@contextmanager
def profiling(output):
    """Keep host-wide NVIDIA sampling and process-tree enumeration off the Qt thread."""
    import psutil

    root, stop, errors = psutil.Process(), threading.Event(), []

    def collect():
        previous, last = {}, time.monotonic() - 1
        try:
            with (output / "profile.jsonl").open("x") as log:
                while not stop.is_set():
                    now = time.monotonic()
                    row = sample(root, previous, now - last)
                    print(json.dumps(dict(row, mono_ns=int(now * 1e9))), file=log, flush=True)
                    last = now
                    stop.wait(max(0, 1 - (time.monotonic() - now)))
        except Exception as exc:  # noqa: BLE001 - re-raised after joining the sampler.
            errors.append(exc)

    worker = threading.Thread(target=collect, name="twin-acceptance-profile")
    worker.start()
    try:
        yield
    finally:
        stop.set()
        worker.join()
    if errors:
        raise errors[0]


class Flight:
    """Pump the real Qt window. Never send commands through a replacement client."""

    def __init__(self, app, window, session, log):
        self.app, self.window, self.session, self.log = app, window, session, log
        self.twin = window.twin
        self.identity = None
        self.viewers = {}
        self.workers = {}
        self.cursor = 0
        self.present = None

    def mark(self, stage, **fields):
        row = dict(stage=stage, mono_ns=time.monotonic_ns(), viewer_pid=self.twin.viewer_pid,
                   connected=self.twin.connected, status=self.twin.status, **fields)
        self.log["stages"].append(row)
        print(json.dumps(row, ensure_ascii=False), flush=True)

    def guard(self):
        """Reject any endpoint switch, reconnect or grant change, even after a viewer fault."""
        w, session = self.window, self.session
        snap, *identity = session.command_context()
        checks = {
            "source": w._simulation.session is w._ros is w._environment is session,
            "isolated": w._simulation.restricted and w._connection_mode == "simulation",
            "upstream_off": not w._upstream.snapshot().desired_connected,
            "worker": session.worker and session.worker.poll() is None,
            "odom": snap.navigation_frame == "odom", "onboard": snap.onboard_available,
            "fcu": snap.connected, "one_endpoint": not snap.endpoint_conflict,
            "authority": snap.control_authority, "owner": snap.lease_owner == session.source_id,
            "identity": identity == self.identity and all(identity),
        }
        if failed := [key for key, ok in checks.items() if not ok]:
            self.mark("guard_failed", failed=failed, identity=identity, age_s=snap.status_age_seconds,
                      grant=snap.lease_generation, stamp=snap.lease_grant_sequence, message=snap.status_message)
            raise RuntimeError(f"仿真来源、连接、导航系或租约已改变 · {', '.join(failed)}")
        return snap

    def wait(self, predicate, label, timeout=90):
        """Keep the Qt event loop moving even while the display process is stopped."""
        deadline = time.monotonic() + timeout
        while True:
            self.app.processEvents()
            if self.present:
                self.present.poll()
            require(not self.session.error, self.session.error)
            if self.identity:
                self.guard()
                for received, stamp, snap in self.session.preview_samples(self.cursor):
                    self.cursor = received
                    self.log["preview"].append({"mono_ns": round(received * 1e9), "stamp_ns": stamp,
                                                "age_ms": snap.status_age_seconds * 1000,
                                                "local_position_valid": snap.local_position_valid})
                m = self.twin.metrics
                rows = self.log["viewer"]
                if m and (not rows or rows[-1]["metrics"].get("frame") != m.get("frame")
                          or rows[-1]["pid"] != self.twin.viewer_pid):
                    rows.append({"mono_ns": time.monotonic_ns(), "pid": self.twin.viewer_pid, "metrics": dict(m)})
                if self.log["case"] == "off":
                    require(not self.twin.viewer_pid and not self.twin.connected, "关闭组意外启动了观察")
            if result := predicate():
                return result
            if time.monotonic() > deadline:
                raise TimeoutError(f"{label} · {self.twin.status} · {self.session.snapshot().status_message}")
            time.sleep(.01)

    def hold(self, duration):
        until = time.monotonic() + duration
        self.wait(lambda: time.monotonic() >= until, "等待采样", duration + 5)

    def viewer(self):
        """Verify local ownership and separation from the control socket and research UE."""
        import psutil

        pid = self.twin.viewer_pid
        require(pid > 1, "缺少本机观察 PID")
        proc = psutil.Process(pid)
        tree = [p.pid for p in proc.parents()]
        worker = self.twin.link.process
        require(worker.pid in tree and worker.poll() is None and os.getpid() in tree
                and self.session.worker.pid not in [pid, *tree]
                and "-DigitalTwin" in proc.cmdline(), "拒绝操作其他会话或科研进程")
        control = os.readlink(f"/proc/self/fd/{self.session.channel.fileno()}")
        self.workers[worker.pid] = worker
        for child in (pid, worker.pid):
            for link in Path(f"/proc/{child}/fd").iterdir():
                try:
                    require(os.readlink(link) != control, "观察进程继承了原窗控制通道")
                except FileNotFoundError:
                    continue  # A temporary descriptor closed during enumeration.
        if self.log["present"] and pid not in self.viewers:
            from tests.visual_simulation.x11_present import Present

            if self.present:
                self.present.close()
            pixels = self.log.get("pixels", False)
            marker = {"-TwinCheck", "-TwinCounter"}.issubset(proc.cmdline())
            self.present = Present(pid, pixels=pixels and marker)
            if pixels:
                if marker:
                    self.present.data["viewer_output"] = self.twin.metrics.get("output", "")
                else:
                    self.present.data["pixel_error"] = "观察程序未启用计数条，已跳过像素采样"
            self.log["presentation"].append(self.present.data)
            if error := self.present.data.get("error"):
                print(f"X11 Present · {error}", file=sys.stderr, flush=True)
        self.viewers[pid] = proc
        return proc

    def fresh(self):
        require(self.twin.button.isChecked(), self.twin.status)
        m = self.twin.metrics
        return (self.twin.connected and self.twin.viewer_pid > 1 and m.get("session_id") == self.session.id
                and m.get("source") == "sitl" and m.get("valid") and not m.get("stale")
                and m.get("received_frames", 0) > 0 and m.get("width") and m.get("height"))

    def open(self, phase):
        require(not self.twin.button.isChecked() and self.twin.button.isEnabled(), "观察开关未复原")
        self.twin.button.click()
        self.wait(self.fresh, "等待观察收到本轮有效真值")
        self.viewer()
        self.mark(phase, trace=self.twin.metrics["layers"]["trace"])

    def cycle(self, phase):
        old = self.viewer()
        self.twin.button.click()
        self.wait(lambda: not self.twin.viewer_pid and not self.twin.connected and not old.is_running()
                  and self.twin.button.isEnabled(), "等待原观察退出")
        self.mark(phase + "_closed")
        self.open(phase + "_reopened")

    def preview(self):
        """Leave the preview enabled while the original station binds the isolated source."""
        w = self.window
        primary = w._primary.client
        self.twin.button.click()
        self.wait(lambda: self.twin.connected and self.twin.metrics.get("source") == "edit"
                  and self.twin.metrics.get("received_frames", 0) > 0, "等待未连接预览")
        require(not self.twin.metrics["valid"] and not w._environment_active and not w._simulation.active
                and not primary.start_calls and not primary.calls and self.session.worker is None,
                "预览触碰了飞行连接或冒充实时来源")
        worker = self.twin.link.process
        self.workers[worker.pid] = worker
        self.mark("preview", worker_pid=worker.pid)
        w._simulation.initial = self.session, False
        w._simulation.choose()
        self.wait(lambda: worker.poll() is not None, "切换仿真后预览进程没有退出")
        require(not primary.start_calls and not primary.calls, "预览切换启动了主连接")

    def click(self, command, button):
        """Require exactly one original-window ticket from the verified SITL session."""
        self.wait(button.isEnabled, f"等待 {command} 按钮")
        snap = self.guard()
        require((not snap.flight_active and snap.on_ground) if command == "takeoff" else snap.armed,
                "飞行阶段与请求不符")
        number = self.session.number + 1
        self.mark(command, ticket=number)
        button.click()
        require(self.session.number == number, f"{command} 未产生预期票号")
        return number

    def final(self, ticket):
        result = self.wait(lambda: self.session.wait_for_result(ticket, 0), f"等待 {ticket} 终态")
        self.mark(result.command + "_final", result=asdict(result))
        require(result.success and result.final, result.message)

    def fault(self):
        """Pin the verified viewer with a pidfd. Continue it even when submission fails."""
        pid = self.viewer().pid
        fd = os.pidfd_open(pid)
        try:
            require(self.viewer().pid == pid, "观察进程已改变")
            signal.pidfd_send_signal(fd, signal.SIGSTOP)
            try:
                self.wait(lambda: self.viewers[pid].status() == "stopped", "等待慢读故障")
                self.mark("reader_stopped")
                ticket = self.click("waypoints", self.window.waypoints.send_button)
                self.hold(3)  # Longer than the normal 1.5 s control lease.
                last = self.twin.metrics.get("received_frames", 0)
            finally:
                signal.pidfd_send_signal(fd, signal.SIGCONT)
            self.mark("reader_continued")
            self.wait(lambda: self.fresh() and self.twin.metrics["received_frames"] > last, "慢读未恢复")
            require(self.viewer().pid == pid, "慢读期间观察进程已改变")
            self.mark("viewer_kill")
            signal.pidfd_send_signal(fd, signal.SIGKILL)
        finally:
            os.close(fd)
        self.wait(lambda: not self.viewers[pid].is_running() and self.twin.viewer_pid != pid and self.fresh(),
                  "观察异常退出后未自动重连")
        self.viewer()
        self.mark("viewer_reconnected", trace=self.twin.metrics["layers"]["trace"])
        return ticket

    def run(self):
        """Freeze the worker's isolation proof before the first simulated button click."""
        session, w, case = self.session, self.window, self.log["case"]
        self.wait(lambda: session.ready and w._availability.takeoff, "等待隔离仿真", 150)
        manifest = json.loads((session.path / "manifest.json").read_text())
        gate = manifest["preflight"]
        require(manifest["mode"] == "sitl" and manifest["station_id"] == session.id
                and gate["domain"] == 231 and gate["discovery"] == "LOCALHOST" and gate["devices"] == ["lo"]
                and not gate["upstream"] and not gate["media"] and gate["prearm"], "本轮私有仿真预检不符")
        self.identity = list(session.command_context()[1:])
        self.guard()
        self.log.update(session_id=session.id, identity=self.identity, source_id=session.source_id)
        self.mark("ready", session_id=session.id, worker_pid=session.worker.pid)
        w.operations.takeoff_altitude_input.setValue(ROUTE[0][2])
        w.waypoints.replace_waypoints(ROUTE, "数字孪生隔离验收")
        if case == "cycle":
            self.wait(self.fresh, "预览自动跟随新会话")
            self.viewer()
            self.mark("viewer_ready")
            self.cycle("standby")
        elif case != "off":
            self.open("viewer_ready")
        # The first enabled button can still reflect the sample before the
        # handoff. Require an updated valid position before issuing a single ticket.
        ready_at = time.monotonic()
        self.wait(lambda: self.cursor > ready_at and self.guard().local_position_valid
                  and w._availability.takeoff, "等待本轮有效定位和原窗就绪")
        self.final(self.click("takeoff", w.operations.takeoff_button))
        if case == "fault":
            ticket = self.fault()
        else:
            ticket = self.click("waypoints", w.waypoints.send_button)
            if case == "cycle":
                self.cycle("airborne")
                self.twin.select_view("top")
                self.wait(lambda: self.fresh() and self.twin.metrics.get("view") == "top", "切换俯视")
                self.mark("top")
        self.final(ticket)
        self.mark("hold")
        self.hold(self.log["hold"])
        if case != "off":
            require(self.fresh(), "悬停阶段观察失效")
        self.final(self.click("land", w.operations.land_button))
        self.wait(lambda: self.guard().on_ground and not self.guard().flight_active, "等待接地停桨")
        self.mark("landed")
        if case == "cycle":
            self.cycle("landed")
        self.mark("exit_requested")

    def close(self):
        """Use the station shutdown path before reading the completed archive."""
        w = self.window
        try:
            w.request_external_shutdown("数字孪生验收")
            until = time.monotonic() + 150
            while not w._allow_close and time.monotonic() < until:
                self.app.processEvents()
                time.sleep(.01)
        finally:
            report = w.finalize_process_exit()
            if self.present:
                self.present.close()
            # Linking and UE teardown are asynchronous. Let the station's reaper own all signals and waitpid.
            until = time.monotonic() + 50
            while (remaining := [p.pid for p in self.workers.values() if p.poll() is None]
                   + [p.pid for p in self.viewers.values() if p.is_running()]):
                if time.monotonic() >= until:
                    break
                time.sleep(.05)
            self.log.update(cleanup_errors=list(report.errors), closed=w._allow_close,
                            viewer_pids=list(self.viewers), worker_pids=list(self.workers), remaining=remaining,
                            worker_closed=self.session.worker is None and not self.session.busy,
                            pending=list(self.session._pending), events=[e.message for e in w.event_log.snapshot()[-12:]],
                            finals=[asdict(r) for r in self.session.results_after(0) if r.final])
            w.hide()
            w.deleteLater()


def launch(output, log):
    """No primary connection, upstream transport, inherited preferences or host ROS node."""
    from ground_station_core.event_log import EventLog
    from ground_station_core.qt_ui.main_window import GroundStationWindow
    from tests.support.qt import _application
    from visual_simulation.session import Session
    from visual_simulation.station_settings import prepare_session

    app = _application()
    session = prepare_session(output, {
        "scene": log["scene"], "backend": log["backend"], "calibration": "off", "business": False,
        "camera_rig": log["rig"],
        "shared_camera": log["record"], "shared_recording": log["record"],
    })
    require(type(session) is Session and session.domain_id == 231 and session.discovery_range == "LOCALHOST",
            "必须使用隔离 SITL 会话")
    if log["case"] == "cycle":
        from functools import partial

        from ground_station_core.models import VehicleSnapshot
        from tests.support.qt import _window, _window_factory

        window, primary = _window(VehicleSnapshot(), factory=partial(_window_factory(output), simulation_root=output))
        window._auto_connect_timer.stop()
        primary.ready = False
    else:
        window = GroundStationWindow(initial_simulation=(session, False), event_log=EventLog(),
                                     startup_preferences_path=output / "startup.json", simulation_root=output)
    flight = Flight(app, window, session, log)
    try:
        window.show()
        if log["case"] == "cycle":
            flight.preview()
        flight.run()
    finally:
        flight.close()


def rate(stamps):
    stamps = list(stamps)
    span = stamps[-1] - stamps[0] if stamps else 0
    return {"hz": (len(stamps) - 1) * 1e9 / span if span > 0 else None,
            "interval_ms": stats((b - a) / 1e6 for a, b in pairwise(stamps))}


def audit_commands(log, events):
    """Match each UI ticket to one raw controller request and the original final ROS receipt."""
    require(not log["pending"] and len(log["finals"]) == len(COMMANDS), "原窗存在未结票或额外终态")
    require(not any(e["stage"] in ("unresolved", "stale_receipt", "rejected", "lease_lost") for e in events),
            "存在未结、错代、拒绝或失权事件")
    requests = [e for e in events if e["stage"] == "request"]
    require(len(requests) == len(COMMANDS), "原始请求数不符")
    source, grant = log["source_id"], log["identity"][2]
    raw = {}
    for command, request, result in zip(COMMANDS, requests, log["finals"], strict=True):
        require(result["success"] and command == result["command"] == request["detail"]
                and result["ticket"] == request["number"] and source == result["source_id"] == request["source_id"]
                and grant == result["lease_generation"] == request["lease_generation"], f"{command} 持权或票号不符")
        raw[command] = request["ticket"]
        final, = [e for e in events if e.get("command") == command and e.get("final")
                  and (e["source_id"], e["lease_generation"], e["sequence"]) == (source, grant, request["ticket"])]
        require(final["status"] == 1 and final["stage"] == "command", f"{command} 原票失败 · {final['detail']}")
    return raw


def audit_rig(record, model, report):
    """Check each manual rig lane by its original exposure identity and JPEG, including side cameras."""
    from visual_simulation.camera_rig import CameraRig, ExposureClock
    from visual_simulation.inspection_media.rig_video import frame_path, original
    from visual_simulation.replay import exposure_time_matches, recording_inputs

    identity, snapshot = recording_inputs(record.path, record.manifest)
    capture = record.manifest["rig_capture"]
    rig = CameraRig(snapshot)
    require(snapshot["aircraft_id"] == model and identity["session_id"] == capture["session_id"]
            and set(capture["cameras"]) == set(rig.cameras), "装配、相机或采集会话不符")
    clock = ExposureClock(rig.cameras)
    counts = dict.fromkeys(rig.cameras, 0)
    drops = {name: [] for name in rig.cameras}
    report["rig"] = {name: {k: stats[k] for k in ("expected", "delivered", "drops", "missing", "effective_hz")}
                     for name, stats in capture["cameras"].items()}
    with (record.path / "exposures.jsonl").open() as f:
        # Overload notices can precede the JPEG still in flight. Audit by exposure,
        # keeping failed lanes and the shared recording in the same report.
        for row in sorted(map(json.loads, f), key=lambda item: item["seq"]):
            name, seq = row["camera_id"], row["seq"]
            require(seq == counts[name] + len(drops[name]) and row["session_id"] == identity["session_id"]
                    and row["rig_hash"] == rig.rig_hash and row["exposure_ns"] == clock.time_ns(name, seq)
                    and exposure_time_matches(row, capture["origin_source_ns"]), f"{name} 曝光身份不符 · {seq}")
            if row["status"] == "drop":
                drops[name].append(seq)
                continue
            require(row["status"] == "ok" and row["path"] == frame_path(rig.cameras[name], seq),
                    f"{name} 原片丢失或路径不符 · {seq}")
            original(record.path, row)
            counts[name] += 1
    for name, count in counts.items():
        lane = report["rig"][name]
        lane.update(verified_jpegs=count, dropped_sequences=drops[name])
        require(count and count == lane["delivered"] and count + len(drops[name]) == lane["expected"]
                and len(drops[name]) == lane["missing"],
                f"{name} 采集数与索引不一致")


def audit_frames(log, record, report):
    """Account for each requested tick, hash every saved exposure and demux optional shared originals."""
    m, streams = record.manifest, record.streams
    frames, drops = streams["frames"], streams["drops"]
    require(m["experiment"]["video"]["backend"] == log["backend"] and len(frames) == m["frames_sent"]
            and bool(frames) == (log["backend"] != "none"), "科研成像后端或帧数不符")
    previous = 0
    for row in sorted([*frames, *drops], key=lambda r: r["frame"]):
        require(row["frame"] == previous + 1 + row["missed"], "曝光序号重复或缺少丢帧记录")
        previous = row["frame"]
    for row in frames:
        path = record.path / f"frames/{row['frame']:07}.jpeg"
        require(path == record.path / row["path"] and file_digest(path) == row["sha256"], f"原片摘要不符 · {path}")
    require(all(b["stamp_ns"] > a["stamp_ns"] for a, b in pairwise(frames)), "曝光时间戳重复或回退")
    report["verified_jpegs"] = len(frames)
    if log.get("rig"):
        audit_rig(record, log["rig"], report)
    if log["record"]:
        from visual_simulation.shared import verify

        report["shared"] = verify(record)
        report["shared"]["sequence_gaps"] = m["shared_downcam"]["sequence_gaps"]
        require(not report["shared"]["recording_errors"] and report["shared"]["recorded"], "共享录像缺失或原片不符")


def _presentations(log, begin, end, truth):
    """Keep presentation, window updates and frame-ID reads independent for each verified PID."""
    from tests.visual_simulation.x11_present import pair_pixels, summarize

    received = {row["seq"]: row["monotonic_ns"] for row in truth}
    for data in log["presentation"]:
        if not (any(k in data for k in ("error", "present_error", "damage_error", "pixel_error"))
                or any(begin <= r[0] <= end for k in ("events", "damage", "pixels") for r in data.get(k, ()))):
            continue
        summary = summarize(data, begin, end)
        if "pixels" in data:
            pixels = summary["window_pixels"]
            try:
                path = (Path(data["viewer_output"]) / "twin-frames.csv").resolve()
                if (LOCAL / "digital-twin/runs").resolve() not in path.parents:
                    raise ValueError("视口时间线不在本机观察目录")
                with path.open(encoding="utf-8-sig", newline="") as source:
                    pixels["trace"] = pair_pixels(data, begin, end, csv.DictReader(source), log["session_id"], received)
            except (OSError, ValueError, TypeError, KeyError, csv.Error) as exc:
                pixels["trace_error"] = str(exc)
        yield summary


def audit(output, log, report):
    """Measure takeoff-click through confirmed disarm on this host's monotonic clock."""
    session_id = log["session_id"]
    require(len(session_id) == 32 and session_id.isalnum(), "记录会话名不符")
    record = Recording(output / session_id)
    m, streams = record.manifest, record.streams
    writer = m.get("timeline_writer") or {}
    marks = {row["stage"]: row["mono_ns"] for row in log["stages"]}
    begin, end = marks["takeoff"], marks["landed"]

    def within(rows, clock="mono_ns"):
        return [row for row in rows if begin <= row[clock] <= end]

    status = within(streams["status"], "arrival_mono_ns")
    beats = within(streams["control_heartbeat"], "arrival_mono_ns")
    truth = within(streams["truth"], "sample_mono_ns")
    preview = within(log["preview"])
    viewer = [row["metrics"] for row in within(log["viewer"])]
    resources = within(json.loads(line) for line in (output / "profile.jsonl").read_text().splitlines())
    report.update(session_id=session_id, duration_s=(end - begin) / 1e9, scene=log["scene"], case=log["case"],
                  backend=log["backend"], code=m["code"], manifest_sha256=file_digest(record.path / "manifest.json"),
                  archived=m["archive_status"], landed=m["landed"], fdm_gaps=m["fdm_gaps"], odin_sent=m["odin_sent"],
                  control=_control(streams), camera=_camera(streams),
                  lease_remaining_ms=stats(row["lease_remaining_ms"] for row in status),
                  station=dict(rate(row["mono_ns"] for row in preview), age_ms=stats(row["age_ms"] for row in preview)),
                  truth=rate(row["monotonic_ns"] for row in truth),
                  resources={k: stats(row.get(k) for row in resources) for k in
                             ("cpu_pct", "rss_mib", "host_cpu_pct", "gpu_pct", "gpu_mib", "write_mib_s")},
                  viewer={k: stats(row.get(k) for row in viewer) for k in
                          ("viewport_fps", "viewport_cap", "send_hz", "age_s", "width", "height")})
    for key, rows in (("heartbeat", beats), ("status", status)):
        report[key] = dict(rate(r["arrival_mono_ns"] for r in rows),
                           arrival_ms=stats((r["arrival_ns"] - r["stamp_ns"]) / 1e6 for r in rows))
    report["control"]["rate"] = rate(round(r["monotonic_s"] * 1e9) for r in streams["control"])
    report["heartbeat"]["sequence_breaks"] = sum(b["sequence"] != a["sequence"] + 1 for a, b in pairwise(beats))
    for label, count in (("跟踪样本跳号", report["control"]["sequence_breaks"]),
                         ("控制超期计数", report["control"]["deadline_count_last"]),
                         ("心跳跳号", report["heartbeat"]["sequence_breaks"])):
        if count:
            report.setdefault("warnings", []).append(f"{label} · {count}")
            print(f"警告 · {label} · {count}", file=sys.stderr)
    active_frames = within(streams["frames"], "sample_mono_ns")
    # Drop records retain the actual FDM sample time t, even if no exposure ever reached the renderer.
    require(truth, "飞行期间缺少物理真值")
    drops = [r for r in streams["drops"] if truth[0]["t"] <= r["t"] <= truth[-1]["t"]]
    report["flight_camera"] = _camera({"frames": active_frames, "drops": drops})
    report["flight_camera"]["render_failures"] = sum(r["reason"] in ("render", "overload") for r in drops)
    if log.get("present"):
        report["presentation"] = list(_presentations(log, begin, end, streams["truth"]))
        if not any(row.get("fps") for row in report["presentation"]):
            report["present_unavailable"] = "飞行期间未获得有效 X11 Pixmap 呈现率，不以 UE 视口帧率替代"
            print(report["present_unavailable"], file=sys.stderr)
        if log.get("pixels") and not any("hz" in row.get("window_pixels", {}) for row in report["presentation"]):
            report["pixels_unavailable"] = "飞行期间未获得有效窗口计数条，请检查合成器、窗口尺寸和观察程序版本"
            print(report["pixels_unavailable"], file=sys.stderr)
    require(m["station_id"] == session_id and m["mode"] == "sitl" and m["status"] == m["archive_status"] == "complete"
            and m["landed"] and not m["disconnected"] and not writer.get("error") and not writer.get("rejected")
            and writer.get("accepted") == writer.get("written"), "隔离记录或时间线未完整归档")
    require(log["closed"] and log["worker_closed"] and not log["remaining"] and not log["cleanup_errors"],
            "退出清理不完整")
    report["raw_tickets"] = audit_commands(log, streams["events"])
    execution, = m["executions"]
    route = tuple((r["x"], r["y"], r["z"], r["yaw_deg"]) for r in execution["points"])
    require(execution["ticket"] == report["raw_tickets"]["waypoints"] and route == ROUTE,
            "实际执行副本与两点对照航线不符")
    audit_frames(log, record, report)
    require(log["backend"] == "none" or active_frames, "飞行期间缺少科研曝光")
    owner, (instance, _, grant) = log["source_id"], log["identity"]
    require(len(status) > 1 and any(r["armed"] for r in status) and all(
        r["lease_active"] and r["lease_remaining_ms"] > 0 and r["lease_owner"] == owner
        and r["lease_client_instance"] == instance and r["lease_generation"] == grant for r in status
    ), "飞行中持权状态不连续")
    require(len(beats) > 1 and all((r["source_id"], r["lease_generation"]) == (owner, grant) for r in beats),
            "控制心跳缺失或持权代次不符")
    require(resources and len(preview) > 1 and report["control"]["rate"]["hz"] and not m["fdm_gaps"]
            and m["odin_sent"] > 0, "资源、遥测、控制或物理证据缺失")
    if log["case"] == "off":
        require(not viewer and not log["viewer_pids"], "关闭组出现观察数据")
    else:
        require(log["viewer_pids"] and any(r.get("valid") and not r.get("stale") and r.get("source") == "sitl"
                and r.get("session_id") == session_id and r.get("viewport_fps", 0) > 0 for r in viewer),
                "飞行期间缺少本轮观察视口统计")
        if log.get("rig"):
            require(any(r.get("aircraft_id") == log["rig"] and r.get("rig_hash") == m["rig_hash"]
                        and r.get("layout_hash") == m["scene"].get("layout_hash", r.get("layout_hash"))
                        and set(r.get("camera_ids", ())) == set(report["rig"]) for r in viewer),
                    "视口机型、场地或镜头与本轮科研装配不符")
    if log["case"] == "cycle":
        require(all(f"{stage}_reopened" in marks for stage in ("standby", "airborne", "landed")), "缺少开关阶段")
    if log["case"] == "fault":
        require(marks["reader_stopped"] < marks["waypoints"] < marks["reader_continued"] < marks["viewer_kill"]
                < marks["viewer_reconnected"] < end and len(log["viewer_pids"]) > 1, "故障与重连顺序不符")
    # Audit optional overlays after landing, and apply the same check in --verify.
    for row in log["stages"]:
        if row["stage"] in ("airborne_reopened", "landed_reopened", "viewer_reconnected"):
            require(row.get("trace", 0) > 1, "重连首帧缺少本轮已经飞过的航迹")
    missing = {k: lane["missing"] for k, lane in report.get("rig", {}).items() if lane["missing"]}
    require(not missing, f"装配通道曝光未交付 · {missing}")
    require(not report["camera"]["dropped"], f"科研成像有 {report['camera']['dropped']} 个曝光周期未交付")
    if log["record"]:
        require(not report["shared"]["sequence_gaps"], "共享原片序号不连续")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="A fresh subdirectory of visual_simulation/local")
    parser.add_argument("--backend", choices=("none", "opencv", "egl", "ue"))
    parser.add_argument("--case", choices=("off", "on", "cycle", "fault"))
    parser.add_argument("--scene", default="strawberry_fuyang")
    parser.add_argument("--hold", type=float, default=8, help="Seconds to sample after the two-point flight")
    parser.add_argument("--record", action="store_true", help="Enable shared downcam and original MJPEG recording")
    parser.add_argument("--rig", choices=("01", "03", "04"), help="Verify a complete manual camera assembly (full JPEGs)")
    parser.add_argument("--present", action="store_true", help="Read X11 Present completions from verified viewer PIDs")
    parser.add_argument("--pixels", action="store_true", help="Sample only the verified viewer's XComposite counter row")
    parser.add_argument("--verify", action="store_true", help="Recheck saved evidence only, no Qt, ROS or writes")
    args = parser.parse_args()
    output = args.output.resolve()
    if LOCAL.resolve() not in output.parents:
        parser.error("输出必须位于 visual_simulation/local 下")
    evidence = output / "evidence.json"
    report = {"success": False}
    if args.verify:
        audit(output, json.loads(evidence.read_text()), report)
        print(json.dumps(dict(report, success=True), ensure_ascii=False, indent=2))
        return
    if output.exists() or not args.backend or not args.case or not 0 <= args.hold <= 300:
        parser.error("请指定全新目录、后端、验收用例和 0–300 秒悬停时长")
    if args.record and args.backend == "none":
        parser.error("无图模式不支持共享录像")
    if args.rig and args.backend not in ("egl", "ue"):
        parser.error("机型装配原片验收需要 EGL 或本机 UE5")
    if args.present and args.case == "off":
        parser.error("关闭组没有可订阅的观察窗口")
    if args.pixels and not args.present:
        parser.error("--pixels 需要 --present 先核验本轮观察进程和窗口")
    if args.pixels:
        os.environ["VISUAL_SIM_TWIN_COUNTER"] = "1"
    else:
        os.environ.pop("VISUAL_SIM_TWIN_COUNTER", None)
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    os.environ.update(ROS_DOMAIN_ID="231", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", VISUAL_SIM_TWIN_CHECK="1")
    for key in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_LOCALHOST_ONLY", "GROUND_STATION_INTERFACE_PREFIX"):
        os.environ.pop(key, None)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    log = {"case": args.case, "backend": args.backend, "scene": args.scene, "record": args.record, "rig": args.rig,
           "present": args.present, "pixels": args.pixels, "presentation": [],
           "hold": args.hold, "route": ROUTE, "stages": [], "viewer": [], "preview": []}
    # Only the short host-side sample log and report belong to this extra reservation.
    with reserve([(output, 32 * 2**20)]):
        output.mkdir(parents=True)
        try:
            with profiling(output):
                launch(output, log)
            audit(output, log, report)
            report["success"] = True
        except (Exception, KeyboardInterrupt) as exc:
            report["error"] = f"{type(exc).__name__} · {exc}"
            raise
        finally:
            write_json(evidence, log)
            write_json(output / "report.json", report)
            print(output / "report.json", flush=True)


if __name__ == "__main__":
    main()
