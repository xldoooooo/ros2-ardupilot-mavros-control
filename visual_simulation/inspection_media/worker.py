"""One-way SITL events to the virtual gimbal and production status projector.

The child does not import ROS or send commands. The only response after
returning the validated execution copy is the final media evidence.
"""

import time
import traceback
from collections import deque

import cv2

from ground_station_core.event_log import EventLog
from ground_station_core.models import FlightMode, VehicleSnapshot, VideoCaptureEvent
from ground_station_core.upstream.inspection import failure_summary
from ground_station_core.upstream.protocol import make_status
from ground_station_core.upstream.status_projector import UpstreamStatusProjector

from ..recording import write_json
from .gimbal import FPS
from .peer import LocalPeer
from .rig import RigStorage, capture_time
from .storage import RejectedTransfer, Storage

SOURCE = "visual-isolated-sitl"  # Ground controller in sitl.mission.


class Delivery:
    """A single execution ticket, a single recording, one capture per inspection stop."""

    def __init__(self, peer, media, scenario="normal"):
        self.peer, self.media = peer, media
        self.scenario, self.late = scenario, None
        self.rejected = None
        self.peer.disconnect_on_terminal = scenario == "reconnect"
        self.uuid = peer.execute["id"]
        self.ticket = self.landing = self.waypoints = None
        self.requested, self.pending = {}, []
        self.saving = None
        self.ready = deque()  # At most one immutable group per distinct route checkpoint.
        self.errors = []
        self.active = self.started = False
        self.projector = UpstreamStatusProjector(
            lambda: peer.client, peer.publish, EventLog(log_path=media.root / "projector.log"))
        # No simulation_media plugin: 09 and 08 must use verified processed files.
        self.projector.observe_vehicle(VehicleSnapshot(), "simulation", now=0)

    def bind(self, ticket):
        if self.ticket is not None:
            raise ValueError("上位机任务已绑定票据")
        self.ticket = ticket
        self.projector.begin_mission(ticket, "inspection", self.peer.route.point_indexes,
                                     waypoints=self.peer.route.waypoints, source_id=SOURCE,
                                     aircraft_id="sitl", command_id=self.uuid)

    def running(self, sequence):
        if sequence == self.ticket and not self.started:
            self.started = True
            self.projector.observe_vehicle(
                VehicleSnapshot(active_mode=FlightMode.WAYPOINT, active_command_sequence=sequence),
                "simulation", now=0,
            )

    def result(self, result):
        if result.command == "land":
            self.landing = result
        elif result.command == "waypoints" and result.ticket == self.ticket:
            self.waypoints = result
            self.projector.observe_result(result)

    def control(self, enabled):
        self.active = enabled

    def capture(self, request):
        """Only accept an onboard arrival event matching the 03 execution copy."""
        row = request["waypoint_index"]
        route = self.peer.route
        if (not self.active or request["source_id"] != SOURCE or request["kind"] != 2
                or request["mission_sequence"] != self.ticket or not 1 <= row <= len(route.waypoints)
                or not route.waypoints[row-1].is_inspection or request["photo_no"] != route.photo_nos[row-1]):
            raise ValueError(f"非本轮有效抓拍事件 {row}")
        if row in self.requested or any(item["sequence"] == request["sequence"] for item in self.requested.values()):
            raise ValueError(f"机载端重复发出抓拍事件 {row}")
        self.requested[row] = request
        self.pending.append(request)

    def advance(self, rows):
        """Simulate pre-roll without exposing or recording any image."""
        motion = self.media.sensor.factory.motion
        if motion:
            for row in rows:
                motion.advance(row)

    def frame(self, sample):
        """Use the next actual exposure after each received request, never a stale frame."""
        rig = isinstance(self.media, RigStorage)
        if rig:
            jpeg = self.media.frame(sample, self.pending[0] if self.pending else None)
            if jpeg is None:
                self._collect_photo(wait=False)
                return
            sample = jpeg[self.media.primary]
            # The per-camera handoff is ordered, so an assembled later group
            # proves there can be no more complete groups in the older window.
            while len(self.pending) > 1 and sample["sample_ns"] >= self.pending[1]["arrival_ns"]:
                expired = self.pending.pop(0)
                self.errors.append(f"检查点 {expired['waypoint_index']} 至下次拍摄前无完整同刻曝光")
            if any(capture_time(jpeg[n]) < self.pending[0]["arrival_ns"] for n in self.media.paired):
                self._collect_photo(wait=False)
                return
        else:
            jpeg = self.media.frame(sample)
        # A stalled photo fsync must not block subsequent recorder submissions.
        self._collect_photo(wait=not rig and bool(self.pending))
        if not self.pending:
            return
        request = self.pending[0]
        if sample["sample_ns"] < request["arrival_ns"]:
            return
        self.pending.pop(0)
        row = request["waypoint_index"]
        point = self.peer.route.point_indexes[row - 1]
        # Keep truth in the evaluation timeline only. The business path sees the
        # same exposure identity even if the target was completely occluded.
        identity = {key: sample[key] for key in ("frame", "t") if key in sample}
        metadata = dict(request, command_id=self.uuid, point_no=point, exposure=identity)
        last = not any(point.is_inspection for point in self.peer.route.waypoints[row:])
        late = last and self.scenario == "late_photo"
        self.ready.append((request, metadata, jpeg, late, last and self.scenario == "failed_photo"))
        self._start_photo()

    def _start_photo(self):
        if self.saving is None and self.ready:
            request, metadata, payload, late, corrupt = self.ready.popleft()
            job = self.media.photos.submit(self.media.photo, metadata, payload, defer=late, corrupt=corrupt)
            self.saving = job, request, late

    def _collect_photo(self, *, wait):
        """Publish a photo only after the original inbox and processing checks complete."""
        while self.saving is not None:
            job, request, late = self.saving
            if not wait and not job.done():
                return
            self.saving = None
            self._publish_photo(job, request, late)
            self._start_photo()

    def _publish_photo(self, job, request, late):
        """Keep one active inventory transaction and deliver 09s in request order."""
        row = request["waypoint_index"]
        try:
            record = job.result()
        except RejectedTransfer as exc:
            self.rejected = str(exc)
            return
        except Exception as exc:  # noqa: BLE001 - preserve 0D and keep recording after a photo failure.
            self.errors.append(f"照片处理失败 {exc}")
            return
        if late:
            self.late = record["id"]
        self.projector.observe_video_capture(VideoCaptureEvent(
            event_sequence=row, source_id=SOURCE, command_sequence=request["sequence"],
            success=True, kind=request["kind"], mission_sequence=self.ticket, waypoint_index=row,
            photo_no=request["photo_no"], path=record["original_path"], message="云台照片已入库",
        ))
        self.projector.observe_ground_media(tuple(self.media.inventory))

    def finish(self, state):
        """Separate flight completion, media availability and actual wire observations."""
        self._collect_photo(wait=True)
        dropped = state["dropped"]
        meta = {"command_id": self.uuid, "source_id": SOURCE, "mission_sequence": self.ticket}
        try:
            counts = state["channels"] if isinstance(self.media, RigStorage) else dropped
            self.media.finalize(meta, counts, corrupt=self.scenario == "failed_video")
        except RejectedTransfer as exc:
            self.rejected = str(exc)
        except Exception as exc:  # noqa: BLE001 - a failed relay must produce 0D.
            self.errors.append(f"录像处理失败 {exc}")
        points = self.peer.route
        expected = [str(index) for p, index in zip(points.waypoints, points.point_indexes) if p.is_inspection]
        due = expected[:-1] if self.late or (self.rejected and self.scenario == "failed_photo") else expected
        if self.peer.reports != due:
            self.errors.append(f"照片顺序或数量异常 {self.peer.reports}，预期 {expected}")
        success = all(r and r.final and r.success for r in (self.waypoints, self.landing))
        if not state["landed"] or not success:
            self.errors.append("缺少可靠航点完成或降落证据")
        if self.active or not self.started:
            self.errors.append("缺少机载录像停止或任务执行事件")
        write_json(self.media.root / "inventory.json", self.media.inventory)
        if state["error"] or self.errors or self.rejected:
            self.projector.cancel_inspection()
            reason = (failure_summary(state["error"], "waypoints") if state["error"]
                      else "巡检交付失败")
            self.peer.publish(make_status(self.peer.client, "0D", {"reason": reason},
                                          command_id=self.uuid, flight_type=1))
        else:
            self.projector.observe_ground_media(tuple(self.media.inventory))
            self.projector.begin_landing(self.landing.ticket, self.uuid)
            self.projector.observe_result(self.landing)
            if self.late:
                # The original was acknowledged at capture time. Complete its
                # processing after 08, while still bound to the original 03.
                try:
                    self.media.process_photo(self.late)
                    write_json(self.media.root / "inventory.json", self.media.inventory)
                    self.projector.observe_ground_media(tuple(self.media.inventory))
                except Exception as exc:  # noqa: BLE001 - 08 is immutable after delivery.
                    self.errors.append(f"迟到照片处理失败 {exc}")
                if self.peer.reports != expected:
                    self.errors.append("迟到照片未回报")
        if not self.peer.terminal:
            self.errors.append("未核实本轮业务终态送达")
        return {"terminal": self.peer.terminal, "error": state["error"] or "；".join(self.errors) or self.rejected or "",
                    "rejected_transfer_only": bool(self.rejected and not self.errors and not state["error"]),
                    "photos": len(self.peer.reports), "point_nos": self.peer.reports,
                    "frames": len(self.media.pts), "dropped": dropped, "command_id": self.uuid,
                    "ticket": self.ticket, "landed": state["landed"], "endpoint": self.peer.endpoint,
                    "scenario": self.scenario, "timings": self.media.timings,
                    **(self.media.summary() if isinstance(self.media, RigStorage) else {})}


def run(root, scene, events, responses, *, fps=FPS, backend="opencv", channel=None, cameras=None,
        rig_hash=None, credits=None):
    """Keep all blocking pipe, file and network operations off the physics loop."""
    cv2.setNumThreads(1)
    peer = media = None
    record = root.parent
    try:
        while True:
            action, data = events.get()
            if action == "close":
                break
            if action == "begin":
                root, scenario = data
                sensor = None
                if cameras is not None:
                    media = RigStorage(root, record, scene, cameras, rig_hash)
                elif backend == "egl":
                    from ..egl import SideCamera

                    sensor = SideCamera(scene)
                elif backend == "ue":
                    from ..ue.sensor import SideCamera

                    sensor = SideCamera(scene, channel)
                if cameras is None:
                    media = Storage(root, root.name + "-" + str(time.time_ns()), scene["world"], sensor, fps)
                if peer is None:
                    peer = LocalPeer(root, scene)
                else:
                    peer.begin(root, scene)
                delivery = Delivery(peer, media, scenario)
                responses.send({"route": peer.route, "endpoint": peer.endpoint})
                continue
            if action == "finish":
                summary = delivery.finish(data)
                media.close()
                # Release the thread-bound EGL context before creating the next one.
                sensor = delivery = media = None
                responses.send(summary)
                continue
            try:
                if action == "frame" and credits:
                    credits[data["camera_id"]].release()
                getattr(delivery, action)(data)
            except Exception as exc:  # noqa: BLE001 - preserve media failures without blocking the flight.
                if len(delivery.errors) < 10:
                    delivery.errors.append(f"{action} {exc}")
                    with (root / "error.log").open("a", encoding="utf8") as log:
                        traceback.print_exc(file=log)
    except Exception as exc:  # noqa: BLE001 - report child startup or protocol errors to the parent.
        with (root / "error.log").open("a", encoding="utf8") as log:
            traceback.print_exc(file=log)
        responses.send({"terminal": None, "error": f"隔离媒体进程失败 {exc}"})
    finally:
        if peer:
            peer.close()
        if media:
            media.close()
        responses.close()
