"""Record ROS evidence and inject the requested isolated SITL test conditions.

Only a flight controller confirmation counts as fusion. CHECK_LINE replies
simulate route permission and never depend on ground truth.
"""

from __future__ import annotations

import json
import math
import time

from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

from correction_interfaces.msg import (
    CorrectionResult,
    CorrectionStatus,
    ExtnavCorrectionStatus,
)
from guided_interfaces.msg import CommandResult, ControlStatus, TrackingSample

from ..coordinates import leg_progress, rpy
from . import STATION_DRIVERS
from .feed import Feed


def _vec(p):
    return [p.x, p.y, p.z]


def _rpy(q):
    return rpy(q.x, q.y, q.z, q.w)


def _stamp(m):
    return m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec


class Observer(Node):
    """Keep status identity, frame observations and estimates on a shared axis."""

    def __init__(self, rec):
        super().__init__("visual_simulation")
        self.rec = rec
        self.feed = Feed(self, rec)
        self.points = rec.manifest["scene"]["waypoints"]
        self.extnav = self.tag = self.status = None
        self.last_detail = self.last_stage = self.last_leg = None
        self.leg_offset = 0
        self.waypoint = -1
        self.trigger = self.release = self.first_application = None
        self.detections = set()
        self.fused = set()
        self.search_phase = "idle"
        self.injected = False
        self.first_frame = set()
        self.ekf_rows = self.bridge_rows = 0
        for topic, stream in (
            ("/mavros/local_position/pose", "ekf"),
            ("/mavros/vision_pose/pose", "extnav"),
            ("/extnav/pose_fcu", "aux_pose"),
        ):
            self.create_subscription(PoseStamped, topic, self._position(stream), qos_profile_sensor_data)
        self.create_subscription(
            Odometry,
            "/odin1/odometry_highfreq_corrected",
            self._position("corrected"),
            qos_profile_sensor_data,
        )
        for topic, stream in (
            ("/extnav/velocity_fcu", "aux_velocity"),
            ("/mavros/local_position/velocity_local", "ekf_velocity"),
        ):
            self.create_subscription(TwistStamped, topic, self._velocity(stream), qos_profile_sensor_data)
        # Recorder only. Drain bounded observer stalls without changing any
        # control subscriber, blocking the publisher or filling gaps synthetically.
        diagnostic_qos = QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT)
        for cls, topic, callback, qos in (
            (ControlStatus, "/onboard_control/status", self._status, qos_profile_sensor_data),
            (TrackingSample, "/onboard_control/tracking_sample", self._tracking, diagnostic_qos),
            (CommandResult, "/onboard_control/command_result", self._command, 50),
            (ExtnavCorrectionStatus, "/extnav/correction_status", self._correction, 32),
        ):
            self.create_subscription(cls, topic, callback, qos)
        experiment = rec.manifest["experiment"]
        if rec.manifest.get("driver") in STATION_DRIVERS:
            from guided_interfaces.msg import ControlHeartbeat, VideoCapture

            self.station_capture = None
            # A best-effort monitor measures renewals independently of UI and status refreshes.
            self.create_subscription(ControlHeartbeat, "/onboard_control/heartbeat",
                                     self._heartbeat, qos_profile_sensor_data)
            # Match the onboard capture queue. The independent automatic driver has its own subscriber.
            capture_qos = QoSProfile(depth=256, reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(VideoCapture, "/video_service/capture", self._station_capture, capture_qos)
        if experiment["correction"] != "off":
            self.create_subscription(CorrectionStatus, "/correction_service/status", self._tag, 32)
            self.create_subscription(CorrectionResult, "/correction_service/result", self._result, 16)
            self.create_subscription(String, "/visual_simulation/observations", self._observation, 100)
        if experiment["tag_search"]:
            from correction_interfaces.msg import TagObservation

            self.create_subscription(TagObservation, "/correction_service/tag_observation",
                                     self._preview, qos_profile_sensor_data)
        if experiment["native_planner"]:
            from .lidar import Lidar

            self.lidar = Lidar(self, rec)
        elif experiment["strategy"] == "hover_on_obstacle":
            from guided_interfaces.msg import AvoidanceRequest, AvoidanceResult

            self.channel = self.create_publisher(AvoidanceResult, "/onboard_control/avoidance_result", 1)
            self.create_subscription(AvoidanceRequest, "/onboard_control/avoidance_request", self._channel, 1)
            self.create_timer(0.5, self._channel)

    def _heartbeat(self, msg):
        """Keep the publisher stamp and this recorder's arrival, not a presumed FCU receipt."""
        arrival = time.monotonic_ns()
        stamp = _stamp(msg)
        self.rec.append("control_heartbeat", self.rec.seconds(stamp), stamp_ns=stamp,
                        arrival_ns=time.time_ns(), arrival_mono_ns=arrival, sequence=msg.sequence,
                        source_id=msg.source_id, lease_generation=msg.lease_generation,
                        lease_duration_ms=msg.lease_duration_ms)

    def _station_capture(self, msg):
        """Pass only the original onboard trigger to the mission thread, never a media result."""
        send = self.station_capture  # The station can detach concurrently during shutdown.
        if send is not None:
            arrival_ns = time.time_ns()
            row = {key: getattr(msg, key) for key in (
                "kind", "waypoint_index", "source_id", "lease_generation", "mission_sequence", "photo_no", "sequence",
            )}
            send((_stamp(msg), arrival_ns, row))

    def _channel(self, request=None):
        """Simulate CHECK_LINE clear/blocked replies, without giving the controller truth."""
        from guided_interfaces.msg import AvoidanceResult

        msg = AvoidanceResult()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.bridge_session = msg.planner_session = "visual-sitl"
        msg.max_velocity_xy, msg.max_velocity_z = 1.0, 0.2
        msg.max_acceleration_xy, msg.max_acceleration_z = 0.35, 0.15
        msg.ready = True
        if request:
            if request.mode != request.CHECK_LINE:
                return
            for key in ("request_id", "controller_session", "task_revision", "waypoint_index", "mode"):
                setattr(msg, key, getattr(request, key))
            msg.status = msg.NO_PATH if self.injected else msg.REACH_END
            msg.detail = "模拟通道受阻" if self.injected else "模拟通道无障碍"
            self.rec.append("channel", self.rec.seconds(), start=_vec(request.start), goal=_vec(request.goal),
                            request_id=msg.request_id, clear=not self.injected, phase=self.search_phase)
        self.channel.publish(msg)

    def _preview(self, m):
        """Only log what the service sent. Do not derive visibility from ground truth."""
        now = time.time_ns()
        frame, source_t = self.feed.frames.get(_stamp(m), (None, None))
        self.rec.append("precheck", self.rec.seconds(now), frame=frame, source_t=source_t,
                        stamp_ns=_stamp(m), arrival_ns=now, token=m.token, tag_id=m.tag_id,
                        visible=m.visible, error=m.error, phase=self.search_phase)

    def _search_transition(self, m, t):
        """Schedule lost images and temporary occlusion from reported phases only."""
        phase = self.search_phase = m.tag_search_phase
        self.rec.event("search", m.tag_search_detail, t=t, waypoint=self.waypoint,
                       phase=phase, tag_id=m.tag_search_id, seen=m.tag_search_seen)
        fault = self.rec.manifest["experiment"]["fault"]
        if fault == "miss_enroute" and phase == "observe":
            self.feed.occluded = False
        elif fault == "lost_on_stop":
            if phase in ("braking", "recheck") and not self.injected:
                self.feed.occluded = self.injected = True
            elif phase in ("forward", "backward"):
                self.feed.occluded = False
        elif fault == "search_camera" and phase == "observe":
            self.feed.camera_stopped = True
        elif fault == "blocked" and phase in ("forward", "backward"):
            self.injected = True

    def _position(self, stream):
        def callback(m):
            receipt = time.time_ns()
            stamp = _stamp(m)
            pose = m.pose.pose if stream == "corrected" else m.pose
            if stamp <= 0 or stamp < self.rec.started_ns - 1_000_000_000:
                self.rec.append(
                    "unaligned", self.rec.seconds(receipt), kind=stream, stamp_ns=stamp, arrival_ns=receipt
                )
                return
            fields = {}
            if stream == "corrected":
                fields.update(velocity=_vec(m.twist.twist.linear), gyro=_vec(m.twist.twist.angular))
            self.rec.append(
                stream,
                self.rec.seconds(stamp),
                stamp_ns=stamp,
                arrival_ns=receipt,
                pose=_vec(pose.position) + _rpy(pose.orientation),
                **fields,
            )
            self.ekf_rows += int(stream == "ekf")
            self.bridge_rows += int(stream == "extnav")

        return callback

    def _velocity(self, stream):
        def callback(m):
            ns = _stamp(m)
            self.rec.append(
                stream,
                self.rec.seconds(ns),
                stamp_ns=ns,
                arrival_ns=time.time_ns(),
                velocity=_vec(m.twist.linear),
            )

        return callback

    def _tracking(self, msg):
        """Same-cycle controller state, reference and control, independent of status rate."""
        ns, arrival = _stamp(msg), time.time_ns()
        t = self.rec.seconds(ns)
        position = _vec(msg.reference_position)
        i = self.waypoint if msg.control_mode == ControlStatus.MODE_WAYPOINT else -1
        self.rec.append(
            "reference",
            t,
            stamp_ns=ns,
            arrival_ns=arrival,
            seq=msg.sequence,
            pose=position + [0.0, 0.0, msg.reference_yaw],
            velocity=_vec(msg.reference_velocity),
            acceleration=_vec(msg.reference_acceleration),
            waypoint=i,
            mode="waypoint" if i >= 0 else "hold",
            calibration=msg.calibration_active,
            progress=leg_progress(self.points, i, position),
        )
        roll, pitch, yaw = _rpy(msg.attitude_setpoint)
        self.rec.append(
            "control",
            t,
            stamp_ns=ns,
            arrival_ns=arrival,
            thrust=msg.thrust,
            roll=roll,
            pitch=pitch,
            yaw=yaw,
            dob=_vec(msg.disturbance),
            velocity=_vec(msg.velocity),
            position=_vec(msg.position),
            attitude=_rpy(msg.attitude),
            acceleration=_vec(msg.controller_acceleration),
            mapped_acceleration=_vec(msg.mapped_acceleration),
            along_track_braking=msg.along_track_braking,
            motion_guard=msg.motion_guard,
            motion_guard_state=msg.motion_guard_state,
            monotonic_s=msg.monotonic_s,
            dt_s=msg.dt_s,
            pose_age_s=msg.pose_age_s,
            velocity_age_s=msg.velocity_age_s,
            calibration=msg.calibration_active,
        )

    def _status(self, m):
        """Keep the current lease distinct from the original onboard command identity."""
        arrival_mono_ns = time.monotonic_ns()
        self.status = m
        t = self.rec.seconds(_stamp(m))
        if m.control_mode == m.MODE_WAYPOINT and m.waypoint_index > 0:
            self.waypoint = self.leg_offset + m.waypoint_index - 1
        if m.calibration_active and self.trigger is None:
            self.trigger = time.monotonic()
        if getattr(m, "tag_search_phase", "idle") != self.search_phase:
            self._search_transition(m, t)
        self.rec.append(
            "status",
            t,
            stamp_ns=_stamp(m),
            arrival_ns=time.time_ns(),
            arrival_mono_ns=arrival_mono_ns,
            armed=m.armed,
            on_ground=m.on_ground,
            mode=m.control_mode_label,
            control_mode=m.control_mode,
            waypoint_count=m.waypoint_count,
            waypoint_index=m.waypoint_index,
            autopilot=m.autopilot_mode,
            detail=m.status_message,
            waypoint=self.waypoint,
            lease_active=m.lease_active,
            lease_owner=m.lease_owner,
            lease_client_instance=m.lease_client_instance,
            lease_generation=m.lease_generation,
            lease_remaining_ms=m.lease_remaining_ms,
            active_command_source_id=m.active_command_source_id,
            active_command_lease_generation=m.active_command_lease_generation,
            active_command_sequence=m.active_command_sequence,
            failsafe=m.failsafe_reason,
            job=m.calibration_job_id,
            calibration=m.calibration_active,
            calibration_detail=m.calibration_detail,
            deadlines=m.deadline_miss_count,
            jitter_ms=m.max_jitter_ms,
            strategy=m.flight_strategy,
            locked=m.waypoint_configuration_locked,
            locked_generator=m.locked_reference_generator,
            locked_tracker=m.locked_tracking_controller,
            locked_motion_guard=m.locked_motion_guard,
            motion_guard_state=m.motion_guard_state,
            motion_guard_detail=m.motion_guard_detail,
            generator=m.active_reference_generator,
            tracker=m.active_tracking_controller,
            avoidance_state=m.avoidance_state,
            avoidance_wait_remaining_seconds=m.avoidance_wait_remaining_seconds,
            avoidance_detail=m.avoidance_detail,
            search_phase=self.search_phase,
            search_id=getattr(m, "tag_search_id", -1),
            seen=getattr(m, "tag_search_seen", False),
            offset_m=getattr(m, "tag_search_offset_m", 0.0),
            limit_m=getattr(m, "tag_search_limit_m", 0.0),
        )
        if m.calibration_detail and m.calibration_detail != self.last_detail:
            self.last_detail = m.calibration_detail
            stage = "calibration"
            if "等待本次修正" in m.calibration_detail:
                stage = "fusion_wait"
            elif "飞控已融合" in m.calibration_detail and not m.calibration_active:
                stage = "fused"
                self.fused.add(m.calibration_job_id)
            elif "失败" in m.calibration_detail:
                stage = "failed"
            elif "已停止" in m.calibration_detail:
                stage = "cancelled"
            self.rec.event(
                stage,
                m.calibration_detail,
                t=t,
                arrival_mono_ns=arrival_mono_ns,
                job=m.calibration_job_id,
                waypoint=self.waypoint,
                **self.job_context(),
            )

    def job_context(self):
        ext, status = self.extnav, self.tag
        return {
            "session": ext.odin_session_id if ext else None,
            "revision": ext.revision if ext else None,
            "window_revision": status.window_revision if status else None,
            "window": [k.tag_id for k in status.keyframes] if status else [],
            "tag_id": status.expected_tag_id if status and status.job_id else None,
        }

    def _command(self, msg):
        """Record the unmodified ROS ticket, including late receipts after an authority change."""
        t = self.rec.seconds(_stamp(msg))
        stage = "command"
        if msg.command == "waypoints" and not msg.final and msg.waypoint_index > 0:
            self.waypoint = self.leg_offset + msg.waypoint_index - 1
            if self.last_leg != self.waypoint:
                stage = "leg"
                self.last_leg = self.waypoint
        if msg.final and msg.status != msg.STATUS_SUCCEEDED:
            stage = "cancelled" if msg.status == msg.STATUS_CANCELLED else "failed"
        self.rec.event(
            stage,
            msg.message,
            t=t,
            command=msg.command,
            final=msg.final,
            status=msg.status,
            source_id=msg.source_id,
            lease_generation=msg.lease_generation,
            sequence=msg.sequence,
            waypoint=self.waypoint,
            job=self.tag.job_id if self.tag else "",
            **self.job_context(),
        )

    def _correction(self, m):
        """The final_sample_* fields refer to a different lifetime than active state."""
        last = self.extnav
        self.extnav = m
        ns = _stamp(m)
        fields = {
            "session": m.odin_session_id,
            "revision": m.revision,
            "valid": m.correction_valid,
            "final_available": m.final_sample_available,
            "final_valid": m.final_sample_correction_valid,
            "final_session": m.final_sample_odin_session_id,
            "final_revision": m.final_sample_revision,
            "final_mode": m.final_sample_reference_mode,
            "mode": m.horizontal_reference_mode,
            "offset": [m.lever_arm_x_m, m.lever_arm_y_m, m.lever_arm_z_m],
            "installation": [m.installation_roll_rad, m.installation_pitch_rad, m.installation_yaw_rad],
            "final_count": m.final_pose_messages,
            "raw_age_s": m.raw_age_s if math.isfinite(m.raw_age_s) else None,
            "transform": [m.correction_x_m, m.correction_y_m, math.radians(m.correction_yaw_deg)],
            "job": m.applied_job_id,
            "available": m.odin_available,
            "raw_messages": m.raw_messages,
            "stamp_ns": ns,
            "arrival_ns": time.time_ns(),
            "detail": m.last_event,
        }
        t = self.rec.seconds(ns)
        self.rec.append("correction", t, **fields)
        if last is None or last.odin_session_id != m.odin_session_id or last.revision != m.revision:
            stage = "active" if m.correction_valid else "session"
            if m.correction_valid and self.first_application is None:
                self.first_application = time.monotonic()
            self.rec.append("events", t, stage=stage, **fields)
        if (
            m.applied_job_id
            and m.applied_job_id not in self.first_frame
            and m.correction_valid
            and m.final_sample_available
            and m.final_sample_correction_valid
            and m.final_sample_revision == m.revision
            and m.final_sample_odin_session_id == m.odin_session_id
        ):
            self.first_frame.add(m.applied_job_id)
            self.rec.append("events", t, stage="final_sample", **dict(fields, detail="最终样本身份匹配"))

    def _tag(self, m):
        self.tag = m
        t = self.rec.seconds(_stamp(m))
        fields = {
            "job": m.job_id,
            "session": m.service_odin_session_id,
            "instance": m.service_instance_id,
            "revision": m.extnav_revision,
            "window_revision": m.window_revision,
            "window": [k.tag_id for k in m.keyframes],
            "tag_id": m.expected_tag_id,
            "window_session": m.window_odin_session_id,
            "operation": m.operation_text,
            "active": m.active,
            "accepted": m.samples_accepted,
            "rejected": m.samples_rejected,
            "camera_released": m.resources_released,
            "application": m.application_state_text,
            "state": m.state_text,
            "owner": m.automatic_owner,
            "window_state": m.window_state,
            "converged": m.converged,
            "stamp_ns": _stamp(m),
            "arrival_ns": time.time_ns(),
        }
        self.rec.append("service", t, **fields)
        new = (m.service_instance_id, m.job_id, m.state, m.window_revision, m.automatic_owner)
        if self.last_stage != new:
            self.last_stage = new
            self.rec.event(
                "start" if m.state == m.STATE_STARTING else "service",
                m.message or m.state_text,
                t=t,
                **fields,
            )

    def _result(self, m):
        t = self.rec.seconds(_stamp(m))
        fields = {
            "job": m.job_id,
            "session": m.odin_session_id,
            "revision": m.extnav_revision,
            "tag_id": m.expected_tag_id,
            "instance": m.service_instance_id,
            "operation": "FIRST" if m.operation == m.OPERATION_FIRST else "NEXT",
            "window_revision": m.window_revision,
            "window_saved": m.window_saved,
            "window_count": m.window_count,
            "camera_released": m.resources_released,
            "accepted": m.samples_accepted,
            "rejected": m.samples_rejected,
            "registration_rms_m": m.registration_rms_m,
            "match_ms": m.odom_match_error_ms,
            "transform": [m.correction_x_m, m.correction_y_m, math.radians(m.correction_yaw_deg)],
            "application": m.application_state_text,
            "applied": m.applied,
            "outcome": m.outcome,
            "confirmed_by_status": m.application_confirmed_by_status,
            "duration_s": m.duration_s,
            "stamp_ns": _stamp(m),
            "arrival_ns": time.time_ns(),
        }
        self.rec.event("application" if m.success else "failed", m.message, t=t, **fields)

    def _observation(self, message):
        packet = json.loads(message.data)
        t = self.rec.seconds(packet["output_ns"])
        if packet["stage"] == "camera":
            if packet["action"] == "release" and self.release is None:
                self.release = time.monotonic()
                if self.rec.manifest["experiment"]["fault"] == "delay_raw":
                    self.feed.delay_until = self.release + 0.25
                    self.rec.append(
                        "raw",
                        t,
                        valid=False,
                        stamp_ns=packet["output_ns"],
                        arrival_ns=time.time_ns(),
                        reason="delivery_paused",
                    )
                    self.rec.event("delay_raw", "释放期间延迟交付 raw 250 ms")
            self.rec.append("events", t, **packet)
            return
        frame, source_t = self.feed.frames.get(packet["stamp_ns"], (None, None))
        self.rec.append("results", t, frame=frame, source_t=source_t, arrival_ns=time.time_ns(), **packet)
        key = packet["job"], packet["reason"]
        if key not in self.detections:
            self.detections.add(key)
            self.rec.append("events", t, frame=frame, source_t=source_t, **packet)
