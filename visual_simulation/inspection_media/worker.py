"""One-way SITL events to the virtual gimbal and production status projector.

The child does not import ROS or send commands. The only response after
returning the validated execution copy is the final media evidence.
"""

import time
import traceback

import cv2

from ground_station_core.event_log import EventLog
from ground_station_core.models import FlightMode, VehicleSnapshot, VideoCaptureEvent
from ground_station_core.upstream.inspection import failure_summary
from ground_station_core.upstream.protocol import make_status
from ground_station_core.upstream.status_projector import UpstreamStatusProjector

from ..recording import write_json
from .peer import LocalPeer
from .storage import Storage

SOURCE = "visual-isolated-sitl"  # Ground controller in sitl.mission.


class Delivery:
    """A single execution ticket, a single recording, one capture per inspection stop."""

    def __init__(self, peer, media):
        self.peer, self.media = peer, media
        self.uuid = peer.execute["id"]
        self.ticket = self.landing = self.waypoints = None
        self.requested, self.pending = {}, []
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
        if row in self.requested:
            raise ValueError(f"机载端重复发出抓拍事件 {row}")
        self.requested[row] = request
        self.pending.append(request)

    def frame(self, sample):
        """Use the next actual exposure after each received request, never a stale frame."""
        jpeg = self.media.frame(sample)
        if not self.pending:
            return
        request = self.pending[0]
        if sample["sample_ns"] < request["arrival_ns"]:
            return
        self.pending.pop(0)
        row = request["waypoint_index"]
        point = self.peer.route.point_indexes[row - 1]
        metadata = dict(request, command_id=self.uuid, point_no=point, exposure=sample,
                        target_visible=point in sample["visible"])
        record = self.media.photo(metadata, jpeg)
        self.projector.observe_video_capture(VideoCaptureEvent(
            event_sequence=row, source_id=SOURCE, command_sequence=request["sequence"],
            success=True, kind=request["kind"], mission_sequence=self.ticket, waypoint_index=row,
            photo_no=request["photo_no"], path=record["original_path"], message="云台照片已入库",
        ))
        self.projector.observe_ground_media(tuple(self.media.inventory))
        if not metadata["target_visible"]:
            self.errors.append(f"巡检点 {point} 目标中心未入镜")

    def finish(self, state):
        """Separate flight completion, media availability and actual wire observations."""
        dropped = state["dropped"]
        meta = {"command_id": self.uuid, "source_id": SOURCE, "mission_sequence": self.ticket}
        try:
            self.media.finalize(meta, dropped)
        except Exception as exc:  # noqa: BLE001 - a failed relay must produce 0D.
            self.errors.append(f"录像处理失败 {exc}")
        points = self.peer.route
        expected = [str(index) for p, index in zip(points.waypoints, points.point_indexes) if p.is_inspection]
        if self.peer.reports != expected:
            self.errors.append(f"照片顺序或数量异常 {self.peer.reports}，预期 {expected}")
        success = all(r and r.final and r.success for r in (self.waypoints, self.landing))
        if not state["landed"] or not success:
            self.errors.append("缺少可靠航点完成或降落证据")
        if self.active or not self.started:
            self.errors.append("缺少机载录像停止或任务执行事件")
        write_json(self.media.root / "inventory.json", self.media.inventory)
        if state["error"] or self.errors:
            self.projector.cancel_inspection()
            reason = (failure_summary(state["error"], "waypoints") if state["error"]
                      else "巡检交付失败")
            self.peer.publish(make_status(self.peer.client, "0D", {"reason": reason},
                                          command_id=self.uuid, flight_type=1))
        else:
            self.projector.observe_ground_media(tuple(self.media.inventory))
            self.projector.begin_landing(self.landing.ticket, self.uuid)
            self.projector.observe_result(self.landing)
        if not self.peer.terminal:
            self.errors.append("未核实本轮业务终态送达")
        return {"terminal": self.peer.terminal, "error": state["error"] or "；".join(self.errors),
                    "photos": len(self.peer.reports), "point_nos": self.peer.reports,
                    "frames": len(self.media.pts), "dropped": dropped, "command_id": self.uuid,
                    "ticket": self.ticket, "landed": state["landed"], "endpoint": self.peer.endpoint,
                    "inventory": "media/inventory.json", "protocol": "media/wire.jsonl"}


def run(root, scene, events, responses):
    """Keep all blocking pipe, file and network operations off the physics loop."""
    cv2.setNumThreads(1)
    peer = media = None
    try:
        media = Storage(root, root.name + "-" + str(time.time_ns()), scene["world"])
        peer = LocalPeer(root, scene)
        delivery = Delivery(peer, media)
        responses.send({"route": peer.route, "endpoint": peer.endpoint})
        while True:
            action, data = events.get()
            if action == "finish":
                responses.send(delivery.finish(data))
                break
            try:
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
