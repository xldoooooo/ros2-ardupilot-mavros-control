"""Supply a virtual camera lease to the production correction node.

This process receives only calibration, virtual images, raw odometry and protocol
messages. It never imports a scene, renderer, error generator or truth stream.
"""

import json
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String

from .isolation import workspace

sys.path.insert(0, str(workspace() / "correction_service"))
from correction_service.geometry import configured_tag_from_standard
from correction_service.node import CorrectionServiceNode
from correction_service.shared_camera import Reader


class VirtualCamera:
    """Implement only the hardware lifecycle. Image traffic uses the real ROS subscription."""

    def __init__(self, publish):
        self.publish = publish
        self.pid = os.getpid()
        self.opened = False

    def start(self):
        self.opened = True
        self.publish("camera", "申请虚拟相机", action="open")

    def ensure_running(self):
        if not self.opened:
            raise RuntimeError("虚拟相机已关闭")

    def apply_lens_controls(self):
        self.ensure_running()
        # No UVC device. The renderer owns photometric effects independently.
        return {"virtual": True}

    def stop(self):
        self.opened = False
        self.publish("camera", "释放虚拟相机", action="release")
        delay = float(os.environ.get("VISUAL_SIM_RELEASE_DELAY", "0"))
        if delay > 0:
            time.sleep(delay)


class _ObservedDetector:
    """Retain the actual batch from the production detector, never re-run detection."""

    def __init__(self, detector):
        self.detector = detector
        self.last = None

    def reset(self):
        self.last = None
        self.detector.reset()

    def detect_compressed(self, data, tags):
        self.last = self.detector.detect_compressed(data, tags)
        return self.last

    def detect(self, gray, tags):
        self.last = self.detector.detect(gray, tags)
        return self.last


class _SharedReader(Reader):
    """Record the formal job's lease without changing the shared read or selection."""

    def __init__(self, publish, profile, **options):
        super().__init__(profile, **options)
        self.publish = publish
        self.publish("camera", "申请共享虚拟相机", action="open")

    def close(self):
        super().close()
        if hasattr(self, "publish"):
            self.publish("camera", "释放共享虚拟相机", action="release")
            delay = float(os.environ.get("VISUAL_SIM_RELEASE_DELAY", "0"))
            if delay > 0:
                time.sleep(delay)


class CalibrationNode(CorrectionServiceNode):
    """Attach read-only evidence to the unmodified FIRST/NEXT transaction."""

    def __init__(self, directory):
        # Select the production shared reader for both precheck and formal capture.
        shared = os.environ.get("VISUAL_SIM_SHARED_CAMERA")
        if shared and os.path.realpath(shared) != os.path.realpath(directory):
            raise RuntimeError("共享下视与校准档案不属于同一会话")
        self.virtual_camera = not shared
        super().__init__(parameter_overrides=[Parameter("config_dir", value=directory)])
        if shared:
            from .shared import virtual_profile

            self.config = virtual_profile(self.config)
        if not self.config.detection.roi_enabled:
            raise ValueError("虚拟 MJPEG 输入需要原分辨率 JPEG 检测路径")
        self._detector = _ObservedDetector(self._detector)
        self.trace = self.create_publisher(String, "/visual_simulation/observations", 100)

    def camera_factory(self, *args, **kwargs):
        if not self.virtual_camera:
            return _SharedReader(self._emit, *args, **kwargs)
        return VirtualCamera(self._emit)

    def _emit(self, stage, detail, **data):
        job = self._job
        stamp = time.time_ns()
        payload = dict(
            stage=stage,
            detail=detail,
            output_ns=stamp,
            job=job.job_id,
            tag_id=job.expected_tag_id,
            session=job.odin_session_id,
            revision=job.base_revision,
            window_revision=job.base_window_revision,
            **data,
        )
        self.trace.publish(String(data=json.dumps(payload, ensure_ascii=False, allow_nan=False)))

    def _process_image(self, job, image, image_stamp_ns):
        """Observe the actual admission decision without changing returned estimates."""
        before = job.samples_accepted
        super()._process_image(job, image, image_stamp_ns)
        batch = self._detector.last
        accepted = job.samples_accepted > before
        quality = {
            "processing_ms": batch.processing_time_ms,
            "decode_ms": batch.decode_time_ms,
            "roi": batch.roi_used,
            "seen_ids": list(map(int, batch.marker_ids)),
        }
        if not self.virtual_camera:
            quality.update(sequence=image.sequence, mono_ns=image.mono_ns)
        estimate = {}
        if batch.detections:
            detection = batch.detections[0]
            quality["reprojection_px"] = float(detection.reprojection_error_px)
            estimate = self._overlay(detection)
        self._emit(
            "detection",
            job.message,
            stamp_ns=image_stamp_ns,
            valid=accepted,
            reason=None if accepted else job.message,
            quality=quality,
            estimate=estimate,
            kind="tag",
            accepted=job.samples_accepted,
            rejected=job.samples_rejected,
        )

    def _overlay(self, detection):
        """Project the measured solution in the configured Tag convention for display."""
        transform = detection.camera_from_tag_standard @ configured_tag_from_standard()
        h = self.config.tags[detection.tag_id].size_m * 0.5
        xyz = np.array(
            [[h, h, 0], [h, -h, 0], [-h, -h, 0], [-h, h, 0], [0, 0, 0], [h, 0, 0], [0, h, 0], [0, 0, h]]
        )
        calib = self.config.intrinsics
        uv = cv2.projectPoints(
            xyz, transform[:3, :3], transform[:3, 3], calib.camera_matrix, calib.distortion
        )[0].reshape(-1, 2)
        return {
            "id": int(detection.tag_id),
            "corners": detection.corners[[2, 3, 0, 1]].tolist(),
            "camera_from_tag": transform.tolist(),
            "reprojection": uv[:4].tolist(),
            "axes": uv[4:].tolist(),
        }


def main():
    """Run the same service worker threads and native odometry matcher as deployment."""
    from .isolation import check_network

    check_network()
    if not hasattr(CorrectionServiceNode, "camera_factory"):
        raise RuntimeError("校准服务缺少相机适配入口，请重新构建本地实验副本")
    # Leave the context valid until the original camera and odometry workers close.
    rclpy.init(args=[], signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = CalibrationNode(sys.argv[1])
    try:
        # With the ROS signal hooks disabled, wake periodically to handle SIGINT.
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
